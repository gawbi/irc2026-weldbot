"""회전 포지셔너(턴테이블) 원주 용접 시제품 (E58).

로봇 팔만으로는 원형 보스 둘레 중 로봇 쪽 반원만 용접할 수 있다(뒤쪽은 토치가 로봇을 향해야 해서 불가, E2).
실제 용접 셀처럼 공작물을 돌리면: 토치는 로봇 쪽의 한 점(가장 편한 자세)에 고정하고, 턴테이블이 공작물을
진행 속도 v 로 돌려 용접선이 토치 아래를 지나가게 한다 → 360° + 겹침 용접. 팔은 거의 움직이지 않는다.
"""
from __future__ import annotations

import math

import numpy as np

from .scene import HOME_Q, Seam
from .weld_planner import DT, Plan, WeldParams, WeldPlanner, torch_frame, weave_offset

PLATE_T = 0.004


def full_circle_seam(cx, cy, r=0.022, n=72):
    pts, na, nb = [], [], []
    for k in range(n + 1):
        a = 2 * math.pi * k / n
        pts.append([cx + r * math.cos(a), cy + r * math.sin(a), PLATE_T])
        na.append([0, 0, 1]); nb.append([math.cos(a), math.sin(a), 0])
    return Seam("C360", "fillet", pts, na, nb, closed=True, note="원형 보스 둘레 전체(포지셔너)")


def plan_positioner(model, center, params: WeldParams, r=0.022, overlap_deg=15.0, q_start=None):
    """토치 고정점 = 보스의 로봇 쪽 점(각 π). 턴테이블 각속도 ω = v/r (반시계) → 재료는 고정점에서 −y 로 지나가므로
    재료 기준 토치 진행 방향은 +y. 반환: Plan(+ .theta: 턴테이블 목표각 배열)."""
    p = params
    p.clamp()
    pl = WeldPlanner(model, HOME_Q)
    kin = pl.kin
    cx, cy = center
    P = np.array([cx - r, cy, PLATE_T])
    seg = Seam("P", "fillet", [list(P - [0, 0.003, 0]), list(P + [0, 0.003, 0])], [0, 0, 1], [-1, 0, 0])
    u, t, w, na, s_a = torch_frame(seg, 0, np.array([0.0, 1.0, 0.0]), p)
    so = p.standoff_mm / 1000
    Q, TIP, AX, ARC, PH, PE, AE, TH = [], [], [], [], [], [], [], []

    def push(q, tip, ax, arc, ph, pe=0.0, ae=0.0, th=0.0):
        Q.append(np.asarray(q, float)); TIP.append(np.asarray(tip, float)); AX.append(np.asarray(ax, float))
        ARC.append(arc); PH.append(ph); PE.append(pe); AE.append(ae); TH.append(th)

    def aimed(tip, q0, w_smooth=20.0):
        """조준점 보정(E19): 달성한 실제 축으로 팁을 다시 잡아 토치 축이 용접점을 지나게."""
        r_ = kin.solve(tip, -u, q0, w_smooth=w_smooth, q_prev=q0, maxiter=80)
        pt = np.asarray(tip) - so * u
        for _ in range(3):
            _, a, _ = kin.fk(r_.q)
            r_ = kin.solve(pt - so * a, -u, r_.q, w_smooth=w_smooth, q_prev=q0, maxiter=80)
        return r_

    q_cur = np.asarray(HOME_Q[:6] if q_start is None else q_start[:6], float)
    tip0 = P + so * u
    r0 = kin.ik_multi(tip0, -u)
    r0 = aimed(tip0, r0.q, w_smooth=0.0)
    app = tip0 + p.approach_mm / 1000 * u
    ra = kin.solve(app, -u, r0.q, w_smooth=1.0, q_prev=r0.q)
    for q in pl._joint_move(q_cur, ra.q)[1:]:
        tp, ax, _ = kin.fk(q); push(q, tp, ax, False, "move")
    q_cur = ra.q
    tips, axes = pl._cart_line(app, tip0, -u, 0.02)
    for tp in tips:
        rr = kin.solve(tp, -u, q_cur, w_smooth=20.0, q_prev=q_cur, maxiter=80)
        push(rr.q, tp, -u, False, "approach", rr.pos_err, rr.ang_err); q_cur = rr.q
    for _ in range(int(max(p.preflow_s, 0) / DT)):
        push(q_cur, tip0, -u, False, "preflow")
    for _ in range(max(1, int(p.arc_start_s / DT))):
        push(q_cur, tip0, -u, True, "arc_start")
    # 본 용접: 턴테이블 회전, 토치는 고정점(+위빙)
    v = p.travel_speed_mm_s / 1000
    omega = v / r
    total = 2 * math.pi + math.radians(overlap_deg)
    n = int(math.ceil(total / omega / DT))
    amp = p.weave_amp_mm / 1000
    th = 0.0
    for k in range(n):
        th = min(total, (k + 1) * omega * DT)
        lat, lon = (0.0, 0.0)
        if p.weave != "none":
            lat, lon = weave_offset(p.weave, (k * DT) * p.weave_freq_hz, amp)
        tp = tip0 + lat * w + lon * t
        if lat or lon:
            rr = kin.solve(tp, -u, q_cur, w_smooth=20.0, q_prev=q_cur, maxiter=60)
            q_cur = rr.q; pe, ae = rr.pos_err, rr.ang_err
        else:
            pe, ae = PE[-1], AE[-1]
        push(q_cur, tp, -u, True, "weld", pe, ae, th)
    for _ in range(max(1, int(p.crater_fill_s / DT))):
        push(q_cur, tip0, -u, True, "crater", PE[-1], AE[-1], th)
    tips, axes = pl._cart_line(tip0, app, -u, 0.03)
    for tp in tips:
        rr = kin.solve(tp, -u, q_cur, w_smooth=20.0, q_prev=q_cur, maxiter=80)
        push(rr.q, tp, -u, False, "retract", rr.pos_err, rr.ang_err, th); q_cur = rr.q
    for q in pl._joint_move(q_cur, np.array(HOME_Q[:6]))[1:]:
        tp, ax, _ = kin.fk(q); push(q, tp, ax, False, "home", th=th)
    N = len(Q)
    plan = Plan(id="pos360", t=np.arange(N) * DT, q=np.array(Q), tip=np.array(TIP), axis=np.array(AX),
                arc=np.array(ARC), phase=PH, pos_err=np.array(PE), ang_err=np.array(AE), params=p,
                seams=[full_circle_seam(cx, cy, r)])
    plan.theta = np.array(TH)
    hits = [h for k in range(0, N, 10) for h in pl.collisions(plan.q[k])]
    _, a0, _ = kin.fk(r0.q)
    plan.report = {"ok": bool(max(PE) < 1.5e-3 and not hits), "pos_err_max_mm": round(max(PE) * 1000, 3),
                   "collisions": len(hits), "duration_s": round(N * DT, 1),
                   "weld_s": round(n * DT, 1), "turn_deg": round(math.degrees(total), 1),
                   "torch_axis_err_deg": round(math.degrees(math.acos(np.clip(a0 @ -u, -1, 1))), 2),
                   "arm_joint_range_weld_deg": np.round(np.degrees(np.ptp(np.array(Q)[[i for i, ph in enumerate(PH) if ph == "weld"]], axis=0)), 2).tolist()}
    return plan
