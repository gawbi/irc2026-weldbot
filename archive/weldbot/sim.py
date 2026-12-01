"""MuJoCo 물리 시뮬레이션 실행기 (디지털 트윈의 '시뮬' 쪽).

실기와 같은 조건을 흉내 낸다:
- 50 Hz 명령(실기 버스 주기), 500 Hz 물리
- STS3215 위치 분해능 4096 tick/rev 로 명령 양자화
- 명령 지연(latency) 1~2 스텝
- 서보 강성 유한 → 중력 처짐(sag) 발생. 정적 중력 보상(feed-forward) 옵션.
- (선택) 기어 백래시: 서보 스프링 토크에 폭 b 의 데드존(유격 안에서는 복원 토크 0, E56).
실행하면 실제 토치 팁 궤적과 '비드 증착'(아크 ON 구간)을 기록해 품질을 평가한다.
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

from .scene import ALL_JOINTS, ARM_JOINTS, SERVO
from .weld_planner import DT, Plan

TICK = 2 * math.pi / 4096


class SimRobot:
    def __init__(self, model: mujoco.MjModel, home_q, servo: dict | None = None):
        self.m = model
        self.d = mujoco.MjData(model)
        self.servo = {**SERVO, **(servo or {})}
        self.qadr = np.array([model.jnt_qposadr[model.joint(j).id] for j in ALL_JOINTS])
        self.act = np.array([model.actuator(f"act_{j}").id for j in ALL_JOINTS])
        self.site = model.site("torch_tip").id
        self.substeps = int(round(DT / model.opt.timestep))
        self.backlash = np.zeros(6)          # 관절별 유격 폭(rad). 0 이면 이상적 기어
        self.reset(home_q)

    def reset(self, q):
        mujoco.mj_resetData(self.m, self.d)
        q = np.asarray(q, float)
        self.d.qpos[self.qadr[: len(q)]] = q
        self.d.ctrl[self.act[: len(q)]] = q
        mujoco.mj_forward(self.m, self.d)

    @property
    def q(self):
        return self.d.qpos[self.qadr].copy()

    def tip(self):
        R = self.d.site_xmat[self.site].reshape(3, 3)
        return self.d.site_xpos[self.site].copy(), R[:, 0].copy()

    def gravity_offset(self, q_arm):
        """정적 중력 토크/서보 강성 → 처짐 보상 각(rad). 위치 서보: τ = kp·(q_cmd - q)."""
        d = getattr(self, "_dg", None)
        if d is None:
            d = self._dg = mujoco.MjData(self.m)      # 재사용(매 스텝 할당 방지)
        d.qpos[self.qadr[:6]] = q_arm
        mujoco.mj_forward(self.m, d)
        dofs = [self.m.jnt_dofadr[self.m.joint(j).id] for j in ARM_JOINTS]
        tau_g = d.qfrc_bias[dofs]           # 정지 상태 → 중력 항
        return tau_g / self.servo["kp"]

    def step_cmd(self, q_cmd, gripper=0.0):
        self.d.ctrl[self.act[6]] = gripper
        if not np.any(self.backlash > 0):
            self.d.ctrl[self.act[:6]] = q_cmd
            for _ in range(self.substeps):
                mujoco.mj_step(self.m, self.d)
            return
        # 백래시: 모터 측 위치 = 명령(이상 추종), 출력 링크와의 차이가 ±b/2 안이면 스프링 토크 0.
        # 위치 액추에이터 τ = kp·(ctrl − q) 이므로 ctrl = q + dz(m − q) 로 데드존을 구현(감쇠 kv 는 유지).
        m = np.asarray(q_cmd, float)
        h = self.backlash / 2
        qa = self.qadr[:6]
        for _ in range(self.substeps):
            e = m - self.d.qpos[qa]
            self.d.ctrl[self.act[:6]] = self.d.qpos[qa] + np.sign(e) * np.maximum(np.abs(e) - h, 0.0)
            mujoco.mj_step(self.m, self.d)

    # ------------------------------------------------------------------
    def run_plan(self, plan: Plan, *, quantize=True, latency_steps=1, gravity_comp=True,
                 noise_rad=0.0, rng=None, on_step=None, seam_pts=None, outer_ki=3.0,
                 meas_latency_steps=1, lead_steps=6, backlash_comp=None):
        """계획을 물리 시뮬로 실행. 실제 팁 궤적·추종오차·비드 기록."""
        rng = rng or np.random.default_rng(0)
        self.reset(list(plan.q[0]) + [0.0])
        queue = [plan.q[0]] * (latency_steps + 1)
        tips, errs, bead, dep_err = [], [], [], []
        standoff = plan.params.standoff_mm / 1000.0
        integ = np.zeros(6)
        meas = [self.q[:6]] * (meas_latency_steps + 1)
        for k in range(len(plan.t)):
            # lead_steps: 명령 선행(feed-forward) — 지연+서보 동특성 지연을 미리 보상
            q_cmd = plan.q[min(k + lead_steps, len(plan.q) - 1)].copy()
            if gravity_comp:
                q_cmd = q_cmd + self.gravity_offset(plan.q[min(k + lead_steps, len(plan.q) - 1)])
            if backlash_comp is not None:
                # 백래시 역보상: 유격의 어느 쪽에 기어가 물리는지는 '필요 토크'의 부호가 정한다.
                # 필요 토크 ≈ 중력 + 마찰(운동 방향) → 그 방향으로 b/2 앞서 명령(tanh 로 반전부 완만화).
                # 중력이 큰 관절(어깨·팔꿈치·손목 굽힘)은 늘 한쪽으로 물려 있어 속도 기준 보상은 오히려 해롭다.
                i = min(k + lead_steps, len(plan.q) - 1)
                dq = (plan.q[min(i + 1, len(plan.q) - 1)] - plan.q[max(i - 1, 0)]) / (2 * DT)
                tau = (self.gravity_offset(plan.q[i]) * self.servo["kp"]
                       + self.servo["frictionloss"] * np.tanh(dq / 0.01) + self.servo["damping"] * dq)
                q_cmd = q_cmd + np.asarray(backlash_comp) / 2 * np.tanh(tau / 0.005)
            if outer_ki > 0:
                # 엔코더(Present_Position) 기반 외부 적분 루프: 정적 처짐·강성 불일치 제거
                q_meas = meas[0]
                if quantize:
                    q_meas = np.round(q_meas / TICK) * TICK
                integ += outer_ki * (plan.q[max(k - latency_steps - meas_latency_steps, 0)] - q_meas) * DT
                integ = np.clip(integ, -0.15, 0.15)
                q_cmd = q_cmd + integ
            if quantize:
                q_cmd = np.round(q_cmd / TICK) * TICK
            queue.append(q_cmd)
            applied = queue.pop(0)
            if noise_rad > 0:
                applied = applied + rng.normal(0, noise_rad, size=6)
            self.step_cmd(applied)
            meas.append(self.q[:6]); meas.pop(0)
            p, a = self.tip()
            tips.append(p)
            errs.append(np.linalg.norm(p - plan.tip[k]))
            if plan.arc[k]:
                dep = p + standoff * a          # 토치 축 연장선이 모재에 닿는 점
                bead.append(dep)
                # 계획된 증착점 대비 오차(위빙 진폭 같은 '의도한' 움직임은 오차가 아님)
                ax_des = plan.axis[k] / max(np.linalg.norm(plan.axis[k]), 1e-9)
                dep_err.append(np.linalg.norm(dep - (plan.tip[k] + standoff * ax_des)))
            if on_step is not None:
                on_step(k, self.q)
        tips = np.array(tips)
        errs = np.array(errs)
        weld = np.array([ph == "weld" for ph in plan.phase])
        res = {
            "track_err_mm": {"weld_mean": round(float(errs[weld].mean()) * 1000, 2) if weld.any() else 0,
                             "weld_max": round(float(errs[weld].max()) * 1000, 2) if weld.any() else 0,
                             "all_max": round(float(errs.max()) * 1000, 2)},
            "gravity_comp": gravity_comp, "quantize": quantize, "latency_steps": latency_steps,
            "outer_ki": outer_ki,
        }
        if dep_err:
            de = np.array(dep_err) * 1000
            res["deposit_err_mm"] = {"mean": round(float(de.mean()), 2),
                                     "p95": round(float(np.percentile(de, 95)), 2),
                                     "max": round(float(de.max()), 2)}
        if bead and seam_pts is not None:
            res["bead_dev_mm"] = bead_deviation(np.array(bead), seam_pts)
        # 비드 시각화용 다운샘플
        res["bead"] = np.round(np.array(bead)[::3], 4).tolist() if bead else []
        res["tip_actual"] = np.round(tips[::5], 4).tolist()
        return res


def bead_deviation(bead, seam_pts):
    """증착점들의 용접선(폴리라인)까지 거리 통계(mm). seam_pts 가 폴리라인 목록이면 가장 가까운 용접선 기준(여러 판 배치)."""
    if isinstance(seam_pts, (list, tuple)) and len(seam_pts) and np.ndim(seam_pts[0]) == 2:
        polys = [np.asarray(sp, float) for sp in seam_pts]
    else:
        polys = [np.asarray(seam_pts, float)]
    pairs = [(a, b) for seam in polys for a, b in zip(seam[:-1], seam[1:])]
    dmin = np.full(len(bead), np.inf)
    for a, b in pairs:
        ab = b - a
        L2 = max(ab @ ab, 1e-12)
        t = np.clip(((bead - a) @ ab) / L2, 0, 1)
        proj = a + t[:, None] * ab
        dmin = np.minimum(dmin, np.linalg.norm(bead - proj, axis=1))
    return {"mean": round(float(dmin.mean()) * 1000, 2), "p95": round(float(np.percentile(dmin, 95)) * 1000, 2),
            "max": round(float(dmin.max()) * 1000, 2)}
