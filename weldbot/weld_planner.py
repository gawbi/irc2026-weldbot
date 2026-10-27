"""용접 경로 계획 + 검증.

용접선(Seam) + 용접 조건(WeldParams) → 토치 팁 목표(위치/축) → IK → 관절 궤적.
검증 리포트(도달성, 실제 작업각/진행각, 관절 한계·속도, 충돌)를 함께 만든다.
에이전트(LLM)는 이 리포트를 읽고 조건을 고쳐 다시 계획한다(시뮬 우선 게이트).

각도 정의(현장 관례):
- work angle(작업각): 용접선에 수직인 단면에서 '기준판(a) 표면'과 토치가 이루는 각.
  맞대기 90°, T-필릿 45°, 겹치기 60~70°.
- travel angle(진행각): 진행 방향 쪽으로 기운 각. push(전진법)=팁이 진행 방향을 향함.
"""
from __future__ import annotations

import math
import time
import uuid
from dataclasses import dataclass, field, asdict

import mujoco
import numpy as np

from .kinematics import Kinematics
from .scene import Seam, ARM_JOINTS

DEFAULT_WORK_ANGLE = {"butt": 90.0, "fillet": 45.0, "lap": 65.0, "corner": 45.0}
VMAX_JOINT = 1.6          # rad/s, 실기 안전 상한(STS3215 최대 ~5 rad/s)
DT = 0.02                 # 50 Hz 궤적 샘플


@dataclass
class WeldParams:
    work_angle_deg: float | None = None     # None → 이음 종류별 기본값
    travel_angle_deg: float = 10.0
    technique: str = "push"                 # push | drag
    travel_speed_mm_s: float = 6.0
    standoff_mm: float = 12.0               # 노즐-모재 거리(모의 CTWD)
    weave: str = "none"                     # none | zigzag | triangle | circle | crescent
    weave_amp_mm: float = 2.5
    weave_freq_hz: float = 1.0
    stitch_len_mm: float = 0.0              # 0 → 연속 용접
    stitch_pitch_mm: float = 0.0
    arc_start_s: float = 0.3
    preflow_s: float = 0.4                  # 가스 프리플로우 겸 정착 대기(아크 OFF): 접근 직후 백래시·적분 루프 정착(E56)
    crater_fill_s: float = 0.5
    approach_mm: float = 35.0
    reverse: bool = False                   # 용접 방향 반전
    seam_ids: list | None = None
    sequence: str = "as_is"                 # as_is | nearest(공중 이동 최소, layout.order)
    segment_mode: str = "none"              # none | backstep | skip (TWI 변형 제어, layout.split)
    segments: int = 0                       # 용접선당 조각 수(2 이상일 때 분할)

    @staticmethod
    def from_dict(d: dict | None) -> "WeldParams":
        d = dict(d or {})
        known = {k: d[k] for k in WeldParams.__dataclass_fields__ if k in d}
        return WeldParams(**known)

    def clamp(self) -> list[str]:
        """현장 범위/로봇 능력 밖 값은 고치고 경고를 돌려준다."""
        notes = []

        def cl(name, lo, hi):
            v = getattr(self, name)
            if v is None:
                return
            nv = min(max(v, lo), hi)
            if nv != v:
                notes.append(f"{name}={v} → {nv} (허용 {lo}~{hi})")
                setattr(self, name, nv)
        cl("work_angle_deg", 20, 90)
        cl("travel_angle_deg", 0, 25)
        cl("travel_speed_mm_s", 1, 20)
        cl("standoff_mm", 5, 25)
        cl("weave_amp_mm", 0, 6)
        cl("weave_freq_hz", 0.2, 2.5)
        cl("approach_mm", 15, 80)
        cl("preflow_s", 0, 1.5)
        if self.weave not in ("none", "zigzag", "triangle", "circle", "crescent"):
            notes.append(f"weave={self.weave} 미지원 → none")
            self.weave = "none"
        if self.technique not in ("push", "drag"):
            self.technique = "push"
        if self.sequence not in ("as_is", "nearest"):
            notes.append(f"sequence={self.sequence} 미지원 → as_is"); self.sequence = "as_is"
        if self.segment_mode not in ("none", "backstep", "skip"):
            notes.append(f"segment_mode={self.segment_mode} 미지원 → none"); self.segment_mode = "none"
        self.segments = int(min(max(self.segments or 0, 0), 6))
        return notes


@dataclass
class Plan:
    id: str
    t: np.ndarray            # (N,)
    q: np.ndarray            # (N, 6)
    tip: np.ndarray          # (N, 3) 목표 팁 위치
    axis: np.ndarray         # (N, 3) 목표 토치 축
    arc: np.ndarray          # (N,) bool
    phase: list              # (N,) 문자열
    pos_err: np.ndarray
    ang_err: np.ndarray
    params: WeldParams
    seams: list
    report: dict = field(default_factory=dict)
    sim: dict = field(default_factory=dict)   # 시뮬 실행 결과(트래킹, 비드)
    created: float = field(default_factory=time.time)
    seam_idx: object = None   # (N,) int — 스텝별 용접선 번호(접근~후퇴), 그 외 −1. UI 용접선별 진행·신호등(Fronius WeldCube 방식)

    def summary(self):
        return {"plan_id": self.id, "duration_s": round(float(self.t[-1]), 2),
                "n": int(len(self.t)), "params": asdict(self.params), "report": self.report,
                "sim": {k: v for k, v in self.sim.items() if k != "bead"}}

    def to_json(self, stride: int = 1):
        s = slice(None, None, stride)
        return {**self.summary(),
                "t": np.round(self.t[s], 3).tolist(),
                "q": np.round(self.q[s], 4).tolist(),
                "tip": np.round(self.tip[s], 4).tolist(),
                "axis": np.round(self.axis[s], 4).tolist(),        # 토치 축(몸통→끝): UI 가 용접점 = 끝 + 축·standoff 를 그림
                "seam_idx": (np.asarray(self.seam_idx)[s].astype(int).tolist() if self.seam_idx is not None else None),
                "arc": self.arc[s].astype(int).tolist(),
                "phase": self.phase[::stride],
                "bead": self.sim.get("bead", [])}


# ----------------------------------------------------------------------
def _unit(v):
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


def _polyline_resample(pts, step):
    pts = np.asarray(pts, float)
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    L = s[-1]
    n = max(2, int(math.ceil(L / step)) + 1)
    ss = np.linspace(0, L, n)
    out = np.stack([np.interp(ss, s, pts[:, k]) for k in range(3)], axis=1)
    return ss, out, s


def torch_frame(seam: Seam, idx_f: float, t_dir, params: WeldParams, robot_xy=(0.0, 0.0)):
    """용접선 한 점에서 토치 '뒤쪽' 방향 u(팁→토치 몸체)와 진행 t, 횡방향 w."""
    i = int(min(max(round(idx_f), 0), len(seam.points) - 1))
    na, nb = seam.normals_at(i)
    na, nb = _unit(na), _unit(nb)
    t = _unit(t_dir)
    # 단면 평면으로 투영
    na = _unit(na - (na @ t) * t)
    nb = _unit(nb - (nb @ t) * t)
    jt = seam.joint_type
    theta = math.radians(params.work_angle_deg if params.work_angle_deg is not None
                         else DEFAULT_WORK_ANGLE.get(jt, 60.0))
    if np.linalg.norm(np.cross(na, nb)) < 1e-6:
        # 맞대기: 판 위 '열린 방향'이 정의되지 않음 → 로봇 쪽(도달성 좋은 쪽)을 택함
        p = np.asarray(seam.points[i], float)
        to_robot = np.array([robot_xy[0] - p[0], robot_xy[1] - p[1], 0.0])
        s_a = to_robot - (to_robot @ na) * na - (to_robot @ t) * t
        s_a = _unit(s_a) if np.linalg.norm(s_a) > 1e-6 else _unit(np.cross(t, na))
    else:
        # 필릿/겹치기: 판 a 위에서 판 b(벽)로부터 멀어지는 방향
        s_a = _unit(nb - (nb @ na) * na)
    u = math.cos(theta) * s_a + math.sin(theta) * na
    tau = math.radians(params.travel_angle_deg)
    sign = -1.0 if params.technique == "push" else 1.0
    u = _unit(math.cos(tau) * u + sign * math.sin(tau) * t)
    w = _unit(np.cross(t, u))   # 횡(위빙) 방향
    return u, t, w, na, s_a


def weave_offset(kind, phase, amp):
    """phase: 주기 단위 위상(0..1 반복). 반환 (횡, 진행) 오프셋[m]."""
    ph = phase % 1.0
    if kind == "zigzag":
        return amp * math.sin(2 * math.pi * ph), 0.0
    if kind == "triangle":
        tri = 4 * ph - 1 if ph < 0.5 else 3 - 4 * ph
        return amp * tri, 0.0
    if kind == "circle":
        return amp * math.sin(2 * math.pi * ph), 0.6 * amp * math.cos(2 * math.pi * ph)
    if kind == "crescent":
        lat = amp * math.sin(2 * math.pi * ph)
        return lat, -0.5 * amp * (1 - math.cos(4 * math.pi * ph)) * 0.5
    return 0.0, 0.0


def actual_angles(axis_actual, u_des, t, na, s_a):
    """실제 토치 축 → 실제 작업각/진행각(도)."""
    ub = -_unit(axis_actual)                      # 팁→몸체
    travel = math.degrees(math.asin(np.clip(-(ub @ t), -1, 1)))   # push 양수
    v = ub - (ub @ t) * t
    v = _unit(v)
    work = math.degrees(math.atan2(v @ na, v @ s_a))
    return work, travel


# ----------------------------------------------------------------------
class WeldPlanner:
    def __init__(self, model: mujoco.MjModel, home_q):
        self.m = model
        self.kin = Kinematics(model)
        self.home_q = np.asarray(home_q[:6], float)
        self._dcol = mujoco.MjData(model)
        self._robot_bodies = set(model.body(n).id for n in
                                 ["shoulder_link", "upper_arm_link", "lower_arm_link",
                                  "wrist_flex_link", "wrist_yaw_link", "gripper_link", "jaw_link", "torch"])

    # ---------------- 경로 생성 ----------------
    def seam_targets(self, seam: Seam, p: WeldParams):
        pts = np.asarray(seam.points, float)
        if p.reverse:
            pts = pts[::-1].copy()
        v = p.travel_speed_mm_s / 1000.0
        ss, P, s_knots = _polyline_resample(pts, v * DT)
        L = ss[-1]
        out = []
        knot_idx = np.interp(ss, s_knots, np.arange(len(pts)))
        amp = p.weave_amp_mm / 1000.0
        for k, s in enumerate(ss):
            # 진행 방향(중앙 차분)
            a = P[max(k - 1, 0)]
            b = P[min(k + 1, len(P) - 1)]
            t_dir = b - a
            i_orig = knot_idx[k] if not p.reverse else (len(pts) - 1 - knot_idx[k])
            seam_i = i_orig if not p.reverse else i_orig
            u, t, w, na, s_a = torch_frame(seam, seam_i, t_dir, p)
            arc = True
            if p.stitch_len_mm > 0 and p.stitch_pitch_mm > p.stitch_len_mm:
                arc = (s * 1000.0) % p.stitch_pitch_mm < p.stitch_len_mm
            lat, lon = (0.0, 0.0)
            if p.weave != "none" and arc:
                lat, lon = weave_offset(p.weave, s / v * p.weave_freq_hz, amp)
            point = P[k] + lat * w + lon * t
            tip = point + (p.standoff_mm / 1000.0) * u
            out.append(dict(tip=tip, axis=-u, arc=arc, seam_pt=P[k], u=u, t=t, na=na, s_a=s_a))
        return out, L

    def _joint_move(self, q0, q1, vmax=VMAX_JOINT * 0.8, tmin=0.6):
        dq = np.abs(np.asarray(q1) - np.asarray(q0))
        T = max(tmin, 1.875 * float(np.max(dq)) / vmax)   # 5차 다항식 피크속도 = 1.875·Δ/T
        n = max(2, int(math.ceil(T / DT)) + 1)
        s = np.linspace(0, 1, n)
        b = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
        return np.asarray(q0) + np.outer(b, np.asarray(q1) - np.asarray(q0))

    # ---------------- 충돌 회피 관절 이동(E60) ----------------
    def _seg_free(self, qa, qb, step=0.04):
        qa, qb = np.asarray(qa, float), np.asarray(qb, float)
        n = max(2, int(np.ceil(np.max(np.abs(qb - qa)) / step)) + 1)
        return not any(self.collisions(qa + t * (qb - qa)) for t in np.linspace(0, 1, n)[1:])

    def _lifted(self, q, dz):
        tip, ax, _ = self.kin.fk(q)
        r = self.kin.solve(tip + np.array([0, 0, dz]), ax, q, w_smooth=1.0, q_prev=q, maxiter=80)
        return r.q if r.pos_err < 3e-3 else None

    def safe_joint_path(self, q0, q1, iters=1500, seed=0):
        """충돌 없는 관절 경로 웨이포인트 [q0, …, q1]. 직선 → 경유 후보(들어 올린 자세·홈) → RRT-Connect.
        E60: 긴 용접봉의 홈↔접근 이동이 테이블을 긁거나, 몸 쪽 공작물에서 손목이 어깨와 닿는 실패를 줄인다."""
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        if self._seg_free(q0, q1):
            return [q0, q1]
        if self.collisions(q0) or self.collisions(q1):
            return [q0, q1]                                  # 끝점 자체가 충돌 → 검증 리포트가 잡는다
        vias = [self.home_q]
        for dz in (0.05, 0.10):
            for q in (q0, q1):
                v = self._lifted(q, dz)
                if v is not None:
                    vias.append(v)
        for v in vias:
            if self._seg_free(q0, v) and self._seg_free(v, q1):
                return [q0, v, q1]
        for a in vias:                                       # 두 경유점
            for b in vias:
                if a is not b and self._seg_free(q0, a) and self._seg_free(a, b) and self._seg_free(b, q1):
                    return [q0, a, b, q1]
        path = self._rrt_connect(q0, q1, iters, seed)
        return path if path is not None else [q0, q1]

    def _rrt_connect(self, q0, q1, iters, seed, step=0.15):
        rng = np.random.default_rng(seed)
        lo, hi = self.kin.slo, self.kin.shi
        A, PA, B, PB = [q0], [-1], [q1], [-1]

        def extend(T, P, q):
            i = int(np.argmin([np.linalg.norm(x - q) for x in T]))
            d = q - T[i]; dist = np.linalg.norm(d)
            qn = q if dist <= step else T[i] + d / dist * step
            if not self._seg_free(T[i], qn):
                return None, False
            T.append(qn); P.append(i)
            return len(T) - 1, dist <= step

        def trace(T, P, i):
            out = []
            while i >= 0:
                out.append(T[i]); i = P[i]
            return out
        swapped = False
        for _ in range(iters):
            qr = q1 if rng.random() < 0.1 else rng.uniform(lo, hi)
            ia, _ = extend(A, PA, qr)
            if ia is not None:
                while True:
                    ib, reached = extend(B, PB, A[ia])
                    if ib is None:
                        break
                    if reached:
                        pa, pb = trace(A, PA, ia)[::-1], trace(B, PB, ib)
                        path = pa + pb[1:]
                        if swapped:
                            path = path[::-1]
                        for _ in range(80):                  # 지름길 다듬기
                            if len(path) <= 2:
                                break
                            i, j = sorted(rng.choice(len(path), 2, replace=False))
                            if j - i > 1 and self._seg_free(path[i], path[j]):
                                path = path[:i + 1] + path[j:]
                        return path
            A, PA, B, PB = B, PB, A, PA
            swapped = not swapped
        return None

    def _cart_line(self, p0, p1, axis, speed):
        L = float(np.linalg.norm(np.asarray(p1) - np.asarray(p0)))
        n = max(2, int(math.ceil(L / speed / DT)) + 1)
        s = np.linspace(0, 1, n)
        b = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
        return [np.asarray(p0) + bb * (np.asarray(p1) - np.asarray(p0)) for bb in b], [axis] * n

    def plan(self, seams: list[Seam], params: WeldParams, q_start=None, seam_params: dict | None = None) -> Plan:
        """seam_params: {용접선 id: WeldParams} — 용접선마다 다른 토치 각도·진행 방향(E83 즉석 탐색). 없으면 params."""
        p = params
        notes = p.clamp()
        q_cur = np.asarray(self.home_q if q_start is None else q_start[:6], float)
        Q, TIP, AX, ARC, PH, PE, AE, SI = [], [], [], [], [], [], [], []
        angle_log = []
        seam_reports = []
        cur_si = [-1]

        def push(q, tip, ax, arc, ph, pe=0.0, ae=0.0):
            Q.append(np.asarray(q, float)); TIP.append(np.asarray(tip, float))
            AX.append(np.asarray(ax, float)); ARC.append(bool(arc)); PH.append(ph)
            PE.append(pe); AE.append(ae); SI.append(cur_si[0])

        def push_joint_move(q_to, ph):
            nonlocal q_cur
            si0, cur_si[0] = cur_si[0], -1                   # 관절 이동 구간은 어느 용접선에도 속하지 않음
            way = self.safe_joint_path(q_cur, q_to)
            for qa, qb in zip(way[:-1], way[1:]):
                for q in self._joint_move(qa, qb)[1:]:
                    tip, ax, _ = self.kin.fk(q)
                    push(q, tip, ax, False, ph)
            q_cur = np.asarray(q_to, float)
            cur_si[0] = si0

        def cart_free(p0, p1, ax, q0, speed):
            """직선 접근/후퇴 경로를 미리 풀어 충돌 여부만 본다(기록 안 함)."""
            tips, _ = self._cart_line(p0, p1, ax, speed)
            q = np.asarray(q0, float)
            for k, tp in enumerate(tips):
                q = self.kin.solve(tp, ax, q, w_smooth=20.0, q_prev=q, maxiter=60).q
                if k % 4 == 0 and self.collisions(q):
                    return False
            return True

        def offset_dir(u, tip, ax, q0, inward):
            """접근/후퇴 방향: 토치 축(u) → 막히면 수직 위 → u·위 혼합(E60: 몸 쪽 공작물에서 축 방향 후퇴 시 손목-어깨 충돌)."""
            L = p.approach_mm / 1000.0
            z = np.array([0, 0, 1.0])
            out = np.array([tip[0], tip[1], 0.0]); out = out / (np.linalg.norm(out) + 1e-9)     # 로봇에서 멀어지는 수평
            cands = [u, z, (u + z) / np.linalg.norm(u + z), (out + z) / np.linalg.norm(out + z)]
            for d in cands:
                far = tip + L * d
                ok = cart_free(far, tip, ax, q0, 0.02) if inward else cart_free(tip, far, ax, q0, 0.025)
                if ok:
                    return d
            return u

        standoff = p.standoff_mm / 1000.0

        def aimed(tp, ax, q0, w_smooth=20.0):
            """조준점 보정(E19): 토치 각도가 기구 한계로 타협되면 같은 팁 위치에서도 토치 축 연장선이
            용접선을 빗나간다(12 mm × sin26° ≈ 5 mm). 실제 달성 축 a 로 팁을 다시 잡아
            '토치 축이 용접점을 지나도록' 한다: tip = point − standoff·a."""
            axu = np.asarray(ax, float) / np.linalg.norm(ax)
            point = np.asarray(tp, float) + standoff * axu
            r = self.kin.solve(tp, ax, q0, w_smooth=w_smooth, q_prev=q0, maxiter=80)
            tp_used, a_used = np.asarray(tp, float), axu
            for _ in range(3):
                _, a, _ = self.kin.fk(r.q)
                if np.arccos(np.clip(a @ a_used, -1, 1)) < np.deg2rad(0.5):
                    break
                tp_used, a_used = point - standoff * a, a
                r = self.kin.solve(tp_used, ax, r.q, w_smooth=w_smooth, q_prev=q0, maxiter=80)
            return r, tp_used, a_used

        def track(tips, axes, arcs, ph, w_axis=1.0, extra=None, aim=False):
            nonlocal q_cur
            for k, (tp, ax, arc) in enumerate(zip(tips, axes, arcs)):
                if aim:
                    r, tp_u, ax_u = aimed(tp, ax, q_cur)
                else:
                    r = self.kin.solve(tp, ax, q_cur, w_axis=w_axis, w_smooth=20.0, q_prev=q_cur,
                                       maxiter=80)
                    tp_u, ax_u = tp, ax
                push(r.q, tp_u, ax_u, arc, ph, r.pos_err, r.ang_err)
                if extra is not None:
                    extra(k, r)
                q_cur = r.q

        sel = [s for s in seams if (p.seam_ids is None or s.id in p.seam_ids)]
        if not sel:
            raise ValueError("선택된 용접선이 없습니다")
        seq_info = None
        if p.sequence != "as_is" or (p.segment_mode != "none" and p.segments >= 2):
            from .layout import air_travel_mm, order, split
            tip0 = self.kin.fk(q_cur)[0]
            before = air_travel_mm(sel, tip0)
            sel = order(sel, tip0, p.sequence)
            sel = [piece for s0 in sel for piece in split(s0, int(p.segments), p.segment_mode)]
            seq_info = {"sequence": p.sequence, "segment_mode": p.segment_mode, "segments": int(p.segments),
                        "order": [s0.id for s0 in sel], "air_travel_mm": {"as_given": before, "planned": air_travel_mm(sel, tip0)}}

        p_all = p
        for si, seam in enumerate(sel):
            cur_si[0] = -1
            p = (seam_params or {}).get(seam.id, p_all)          # 용접선별 조건(없으면 공통)
            targets, L = self.seam_targets(seam, p)
            first = targets[0]
            app = first["tip"] + (p.approach_mm / 1000.0) * first["u"]
            # 시작점 자세를 먼저 다중 시드로 풀어 '좋은 가지(branch)'를 고른다
            r0 = self.kin.ik_multi(first["tip"], first["axis"])
            # 시작점도 조준점 보정 → 접근 직선·아크 시작 디웰이 보정된 팁을 향하게
            r0, tip0, ax0 = aimed(first["tip"], first["axis"], r0.q, w_smooth=0.0)
            first = {**first, "tip": tip0, "axis": ax0}
            app_dir = offset_dir(first["u"], first["tip"], first["axis"], r0.q, inward=True)
            app = first["tip"] + (p.approach_mm / 1000.0) * app_dir
            ra = self.kin.solve(app, first["axis"], r0.q, w_smooth=1.0, q_prev=r0.q)
            push_joint_move(ra.q, "move")
            cur_si[0] = si
            tips, axes = self._cart_line(app, first["tip"], first["axis"], 0.02)
            track(tips, axes, [False] * len(tips), "approach")
            # 아크 시작 디웰
            # 가스 프리플로우(아크 OFF): 실제 용접기처럼 보호가스를 먼저 흘리는 시간 — 그동안 접근 이동을 마친
            # 관절이 유격 반대편으로 넘어가 정착(E56: 이 대기 없이 아크 시작 순간 증착 오차 2.6 mm @백래시 1°)
            for _ in range(int(max(p.preflow_s, 0.0) / DT)):
                push(q_cur, first["tip"], first["axis"], False, "preflow", PE[-1], AE[-1])
            n_dw = max(1, int(p.arc_start_s / DT))
            for _ in range(n_dw):
                push(q_cur, first["tip"], first["axis"], True, "arc_start", PE[-1], AE[-1])
            # 본 용접
            start = len(Q)

            def log(k, r):
                tg = targets[k]
                _, a_act, _ = self.kin.fk(r.q)
                wa, ta = actual_angles(a_act, tg["u"], tg["t"], tg["na"], tg["s_a"])
                angle_log.append((wa, ta))
            track([tg["tip"] for tg in targets], [tg["axis"] for tg in targets],
                  [tg["arc"] for tg in targets], "weld", extra=log, aim=True)
            end = len(Q)
            last = {**targets[-1], "tip": TIP[-1], "axis": AX[-1]}
            n_cf = max(1, int(p.crater_fill_s / DT))
            for _ in range(n_cf):
                push(q_cur, last["tip"], last["axis"], True, "crater", PE[-1], AE[-1])
            ret_dir = offset_dir(last["u"], last["tip"], last["axis"], q_cur, inward=False)
            ret = last["tip"] + (p.approach_mm / 1000.0) * ret_dir
            tips, axes = self._cart_line(last["tip"], ret, last["axis"], 0.025)
            track(tips, axes, [False] * len(tips), "retract")
            pe = np.array(PE[start:end])
            wa = np.array([a[0] for a in angle_log[-(end - start):]])
            ta = np.array([a[1] for a in angle_log[-(end - start):]])
            wa_des = p.work_angle_deg if p.work_angle_deg is not None else \
                DEFAULT_WORK_ANGLE.get(seam.joint_type, 60)
            ta_des = p.travel_angle_deg * (1 if p.technique == "push" else -1)
            seam_reports.append({
                "seam_id": seam.id, "joint_type": seam.joint_type,
                **({"params": {"work_angle_deg": p.work_angle_deg, "travel_angle_deg": p.travel_angle_deg,
                               "technique": p.technique, "reverse": p.reverse}} if seam_params and seam.id in seam_params else {}),
                "length_mm": round(L * 1000, 1),
                "weld_time_s": round((end - start) * DT, 1),
                "max_pos_err_mm": round(float(pe.max()) * 1000, 2),
                "work_angle_deg": {"target": wa_des, "mean": round(float(wa.mean()), 1),
                                   "min": round(float(wa.min()), 1), "max": round(float(wa.max()), 1)},
                "travel_angle_deg": {"target": ta_des, "mean": round(float(ta.mean()), 1),
                                     "min": round(float(ta.min()), 1), "max": round(float(ta.max()), 1)},
            })
        p = p_all
        cur_si[0] = -1
        push_joint_move(self.home_q, "home")
        Q, TIP, AX, ARC, PH, PE, AE, SI = self._retime(Q, TIP, AX, ARC, PH, PE, AE, SI)

        plan = Plan(id=uuid.uuid4().hex[:8], t=np.arange(len(Q)) * DT, q=np.array(Q),
                    tip=np.array(TIP), axis=np.array(AX), arc=np.array(ARC), phase=PH,
                    pos_err=np.array(PE), ang_err=np.array(AE), params=p, seams=sel, seam_idx=np.array(SI, int))
        plan.report = self.validate(plan, seam_reports, notes)
        if seq_info:
            plan.report["sequence"] = seq_info
        return plan

    def _retime(self, Q, TIP, AX, ARC, PH, PE, AE, SI=None, vlim=VMAX_JOINT * 0.9):
        """용접 외 구간(move/approach/retract/home)에서 관절 속도 한계를 넘는 스텝 사이에
        보간 샘플을 끼워 넣어 감속한다. 용접 구간 속도는 공정 조건이라 건드리지 않는다."""
        SI = SI if SI is not None else [-1] * len(Q)
        out = [[Q[0]], [TIP[0]], [AX[0]], [ARC[0]], [PH[0]], [PE[0]], [AE[0]], [SI[0]]]
        for i in range(1, len(Q)):
            dq = Q[i] - Q[i - 1]
            n = int(math.ceil(np.max(np.abs(dq)) / (vlim * DT)))
            if n > 1 and PH[i] not in ("weld", "arc_start", "crater"):
                for k in range(1, n):
                    qk = Q[i - 1] + dq * k / n
                    tip, ax, _ = self.kin.fk(qk)
                    for lst, v in zip(out, (qk, tip, ax, False, PH[i], PE[i], AE[i], SI[i])):
                        lst.append(v)
            for lst, v in zip(out, (Q[i], TIP[i], AX[i], ARC[i], PH[i], PE[i], AE[i], SI[i])):
                lst.append(v)
        return out

    # ---------------- 검증 ----------------
    def collisions(self, q) -> list[str]:
        d = self._dcol
        m = self.m
        d.qpos[:] = 0
        d.qpos[self.kin.qadr] = q
        mujoco.mj_forward(m, d)
        hits = []
        for i in range(d.ncon):
            c = d.contact[i]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            r1, r2 = b1 in self._robot_bodies, b2 in self._robot_bodies
            if (r1 or r2) and c.dist < -0.001:
                n1 = m.geom(c.geom1).name or m.body(b1).name
                n2 = m.geom(c.geom2).name or m.body(b2).name
                hits.append(f"{n1}<->{n2}")
        return hits

    def validate(self, plan: Plan, seam_reports, notes) -> dict:
        q = plan.q
        dq = np.diff(q, axis=0) / DT
        vmax = np.abs(dq).max(axis=0) if len(dq) else np.zeros(6)
        lo, hi = self.kin.lo, self.kin.hi
        margin = np.minimum(q.min(axis=0) - lo, hi - q.max(axis=0))
        col = []
        for k in range(0, len(q), 5):
            h = self.collisions(q[k])
            if h:
                col.append({"t": round(float(plan.t[k]), 2), "phase": plan.phase[k], "pairs": h[:3]})
        weld = np.array([ph in ("weld",) for ph in plan.phase])
        max_pe = float(plan.pos_err[weld].max()) * 1000 if weld.any() else 0.0
        issues, warnings = [], list(notes)
        if max_pe > 1.5:
            issues.append(f"도달 불가 구간: 최대 위치오차 {max_pe:.1f}mm (>1.5mm)")
        for j, v in enumerate(vmax):
            if v > VMAX_JOINT * 1.05:
                issues.append(f"{ARM_JOINTS[j]} 속도 {v:.2f} rad/s > 한계 {VMAX_JOINT}")
        if col:
            issues.append(f"충돌 {len(col)}건 (예: {col[0]['pairs'][0]} @ {col[0]['phase']})")
        for sr in seam_reports:
            dw = abs(sr["work_angle_deg"]["mean"] - sr["work_angle_deg"]["target"])
            dt_ = abs(sr["travel_angle_deg"]["mean"] - sr["travel_angle_deg"]["target"])
            if dw > 12:
                warnings.append(f"{sr['seam_id']}: 작업각 편차 {dw:.0f}° (목표 {sr['work_angle_deg']['target']}°, "
                                f"실제 평균 {sr['work_angle_deg']['mean']}°) - 로봇 손목 가동범위 한계")
            if dt_ > 10:
                warnings.append(f"{sr['seam_id']}: 진행각 편차 {dt_:.0f}°")
        score = 100.0
        score -= min(40, max(0, max_pe - 0.5) * 10)
        for sr in seam_reports:
            score -= min(25, abs(sr["work_angle_deg"]["mean"] - sr["work_angle_deg"]["target"]) * 0.8)
            score -= min(15, abs(sr["travel_angle_deg"]["mean"] - sr["travel_angle_deg"]["target"]) * 0.8)
        score -= 30 if col else 0
        return {
            "ok": not issues,
            "quality_score": round(max(0.0, score), 1),
            "issues": issues, "warnings": warnings,
            "seams": seam_reports,
            "joint_vel_max_rad_s": np.round(vmax, 2).tolist(),
            "joint_limit_margin_deg": np.round(np.rad2deg(margin), 1).tolist(),
            "collisions": col[:5],
            "duration_s": round(float(plan.t[-1]), 1),
        }


def plan_with_fallback(planner: "WeldPlanner", seams, params: "WeldParams", q_start=None) -> "Plan":
    """계획이 도달 불가·충돌로 실패하면 용접 방향을 뒤집어(반대 끝에서 시작) 다시 시도하고 나은 쪽을 쓴다(E60d).
    E60c 의 '도달 불가' 표본 24건 중 일반 길이 공구 6건이 모두 이것으로 해결(나머지는 긴 봉의 기하 한계).
    기법(push/drag)은 진행 방향 기준이라 방향을 뒤집어도 의미가 유지된다."""
    from dataclasses import replace
    plan = planner.plan(seams, params, q_start=q_start)
    if plan.report.get("ok"):
        return plan
    iss = " ".join(plan.report.get("issues", []))
    if "도달" not in iss and "충돌" not in iss:
        return plan
    alt = planner.plan(seams, replace(params, reverse=not params.reverse), q_start=q_start)
    if alt.report.get("ok") or alt.report.get("quality_score", 0) > plan.report.get("quality_score", 0):
        alt.report.setdefault("notes", [])
        alt.report["auto_reversed"] = True
        alt.report["warnings"] = list(alt.report.get("warnings", [])) + [
            "원래 방향은 " + (plan.report.get("issues") or ["실패"])[0] + " → 용접 방향을 뒤집어 계획(자동)"]
        return alt
    return plan
