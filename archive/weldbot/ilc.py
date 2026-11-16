"""반복 학습 제어(ILC, Iterative Learning Control) — 같은 용접 경로를 반복할수록 오차가 줄어드는 '자체 개선'.

원리(Arimoto 형 P-ILC): 반복 j 에서 측정한 토치 끝 오차 e_j(k) = 실제 − 목표 를 다음 반복의 '명령 경로'에서 빼 준다.
    명령_{j+1}(k) = 명령_j(k) − L · Q[e_j](k)        (L 학습 이득, Q 저역 필터 — 잡음·고주파 증폭 방지)
→ 기어 백래시·중력 처짐·서보 지연처럼 '매번 같은 자리에서 같은 방향으로' 생기는 계통 오차가 상쇄된다(무작위 잡음은 못 지움).
명령 경로(Cartesian)를 고친 뒤 IK 로 관절 명령을 다시 푼다(토치 축은 그대로).

참고: 델타 로봇 ILC(arXiv 2411.07862), 용접 로봇의 패스 간 보정 — Novarc NovAI Autonomy
(https://www.novarctech.com/products/novai/novai-autonomy/). 실기에서는 오차 측정이 필요하다:
손목 카메라로 LED 토치 점(또는 비드)을 따라 측정하거나, 첫 패스 후 비드 스캔으로 측정(E73 은 시뮬 측정).
"""
from __future__ import annotations

import copy

import numpy as np


def _smooth(e, w=9):
    """이동 평균 저역 필터(Q 필터). 양 끝은 반사 패딩."""
    if w <= 1 or len(e) < w:
        return e
    k = np.ones(w) / w
    pad = w // 2
    ep = np.pad(e, ((pad, pad), (0, 0)), mode="reflect")
    return np.stack([np.convolve(ep[:, i], k, mode="valid") for i in range(e.shape[1])], 1)


def measure(model, plan, home_q, backlash=None, **run_kw):
    """시뮬로 한 패스 실행 → 스텝별 실제 토치 끝(N,3)과 결과. (실기: 카메라 측정으로 대체)"""
    from .sim import SimRobot
    sim = SimRobot(model, home_q)
    if backlash is not None:
        sim.backlash = np.asarray(backlash, float)
    tips = np.zeros((len(plan.q), 3))

    def on_step(k, q):
        tips[k] = sim.tip()[0]
    res = sim.run_plan(plan, on_step=on_step, **run_kw)
    return tips, res


def refine(planner, plan, cmd_tip, err, gain=0.7, smooth=9, mask=None):
    """한 번의 ILC 갱신: 아크 구간 명령 경로에서 저역 필터한 오차를 빼고 관절 명령을 다시 푼다. → (새 계획, 새 명령 경로)"""
    mask = plan.arc if mask is None else mask
    idx = np.where(mask)[0]
    new_cmd = cmd_tip.copy()
    if len(idx) == 0:
        return plan, new_cmd
    # 연속 구간(용접선별·단속 용접 조각)마다 따로 필터
    cuts = np.where(np.diff(idx) > 1)[0] + 1
    for seg in np.split(idx, cuts):
        new_cmd[seg] = cmd_tip[seg] - gain * _smooth(err[seg], smooth)
    p2 = copy.copy(plan)
    q = plan.q.copy()
    q_prev = q[idx[0] - 1] if idx[0] > 0 else q[idx[0]]
    for k in idx:
        if k - 1 not in set(idx):                       # 구간 시작: 원래 계획 자세에서 출발
            q_prev = q[k - 1] if k > 0 else q[k]
        r = planner.kin.solve(new_cmd[k], plan.axis[k], q_prev, w_smooth=20.0, q_prev=q_prev, maxiter=60)
        q[k] = r.q; q_prev = r.q
    p2.q = q
    p2.id = plan.id + "i"
    return p2, new_cmd


def _seam_mask(plan):
    """보정 적용 구간 = 용접선별 접근~후퇴 전체(아크 구간만 고치면 아크 시작에서 명령이 계단처럼 튀어 과도 오차가 커짐, E73)."""
    if plan.seam_idx is not None:
        return np.asarray(plan.seam_idx) >= 0
    return np.asarray(plan.arc, bool)


def learn(planner, model, plan, home_q, iters=5, gain=0.7, smooth=9, backlash=None, log=None, patience=2):
    """iters 회 반복 학습. 반환: (가장 좋은 계획, 반복별 통계). 통계 = 아크 구간 토치 끝 오차 평균·최대(mm).
    안전장치: 점수(평균 + 0.25×최대)가 가장 좋았던 패스의 명령을 돌려주고, patience 회 연속 나빠지면 학습을 멈춘다 —
    이미 잡음 바닥이면(백래시 전환 시점이 명령에 따라 달라지는 비반복 성분) 학습이 오히려 최대 오차를 키울 수 있음(E73 필릿)."""
    cmd = plan.tip.copy()
    cur = plan
    hist, best, worse = [], None, 0
    mask = _seam_mask(plan)
    for j in range(iters + 1):
        tips, res = measure(model, cur, home_q, backlash=backlash)
        e = tips - plan.tip                              # 목표(원래 계획 팁) 대비
        en = np.linalg.norm(e[plan.arc], axis=1) * 1000
        st = {"pass": j, "tip_err_mean_mm": round(float(en.mean()), 3), "tip_err_max_mm": round(float(en.max()), 3),
              "deposit_mean_mm": res.get("deposit_err_mm", {}).get("mean")}
        score = st["tip_err_mean_mm"] + 0.25 * st["tip_err_max_mm"]
        if best is None or score < best[0] - 1e-6:
            best, worse = (score, cur, j), 0
        else:
            worse += 1
        hist.append(st)
        if log:
            log(st)
        if j == iters or worse >= patience:
            break
        cur, cmd = refine(planner, cur, cmd, e, gain=gain, smooth=smooth, mask=mask)
    for h in hist:
        h["best"] = h["pass"] == best[2]
    return best[1], hist
