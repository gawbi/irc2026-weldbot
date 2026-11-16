"""E83: 용접선마다 '그때그때' 가능한 토치 조건을 찾아 계획 — 안 되면 이유와 함께 '진행할 수 없음'.

미리 만든 지도 대신, 요청이 올 때 현재 공작물·자세에서 계산한다(사용자 10-26).
  1. 후보 조건을 표준(WPS: 필릿 작업각 45°, 진행각 10° push)에 가까운 순서로: 작업각 45→15°, 진행각 10/20/30°, push/drag,
     용접 방향 정·역.
  2. 후보마다 빠른 확인: 용접선 위 몇 점에서 연속 IK(관절 한계 안, 위치 < 0.5 mm, 토치 축 < 3°) + 충돌(팔·토치 ↔ 환경) — IK 3 ms.
  3. 처음 통과한 조건을 그 용접선에 쓰고, 통과 후보가 없으면 '진행 불가' + 이유(관절 가동범위 한계: 어느 관절이 한계에,
     충돌: 무엇과 무엇).
  4. 가능한 용접선만 용접선별 조건으로 한 계획에 넣고(WeldPlanner.plan seam_params) 검증 — 최종 계획에서 충돌이 난 용접선도
     빼고 다시 계획(충돌이 있으면 그 항목은 진행하지 않음).
E82 전수 조사: 블록 옆면 밑동은 표준 45° 로는 대부분 안 되고 작업각 15~30°·진행각 20~30° 에서만 되는 배치가 있음,
일부 배치는 어깨 하한·손목 상한으로 해 자체가 없음.
"""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

JOINT_KO = ["어깨 회전", "어깨 들기", "팔꿈치", "손목 굽힘", "손목 요", "손목 롤"]


def candidates(base, joint_type):
    std_w = base.work_angle_deg if base.work_angle_deg is not None else {"fillet": 45.0, "butt": 90.0, "lap": 65.0}.get(joint_type, 60.0)
    # 작업각은 계획기 규약(torch_frame: 판 a(수평) 쪽에서 잰 각) — 클수록 토치가 선다. E82(수직 기준 15~30° 에서만 해) =
    # 이 규약으로 60~75°. 표준에서 가까운 순서로 양쪽(눕히기·세우기)을 번갈아 시험.
    works = sorted({std_w, *[std_w + d for d in (5, 10, 15, 20, 25, 30, -5, -10)]} & set(np.arange(20, 86, 5).tolist() + [std_w]),
                   key=lambda w: abs(w - std_w)) if joint_type != "butt" else [std_w, 80, 70]
    out = []
    for w in works:
        for tr in sorted({base.travel_angle_deg, 20.0, 30.0}):
            for tech in (base.technique, "drag" if base.technique == "push" else "push"):
                for rev in (base.reverse, not base.reverse):
                    cost = abs(w - std_w) + 0.5 * abs(tr - base.travel_angle_deg) + (8 if tech != base.technique else 0) + (1 if rev != base.reverse else 0)
                    out.append((cost, replace(base, work_angle_deg=float(w), travel_angle_deg=float(tr), technique=tech, reverse=rev)))
    out.sort(key=lambda c: c[0])
    return [c[1] for c in out]


STRICT = dict(w_axis=200.0, pos_mm=0.5, ang_deg=3.0)      # 1단계: 토치 각을 정확히(블록처럼 맞출 수 있는 경우)
SOFT = dict(w_axis=1.0, pos_mm=1.5, ang_deg=20.0)          # 2단계: 계획기 합격 기준(위치 1.5 mm, 각도는 경고) — 1단계 실패 시만


def quick_check(planner, seam, params, n_pts=6, tol=STRICT):
    """→ (ok, info). 용접선 위 n_pts 점을 순서대로 연속 IK(첫 점은 다중 시드) + 충돌."""
    kin = planner.kin
    W, PMAX, AMAX = tol["w_axis"], tol["pos_mm"] / 1000, tol["ang_deg"]
    ang_max = 0.0
    targets, _ = planner.seam_targets(seam, params)
    idx = np.linspace(0, len(targets) - 1, n_pts).round().astype(int)
    q = None
    for k, i in enumerate(idx):
        tg = targets[i]
        if q is None:
            r = kin.ik_multi(tg["tip"], tg["axis"], w_axis=W, maxiter=150)
        else:
            r = kin.solve(tg["tip"], tg["axis"], q.copy(), w_axis=W, q_prev=q.copy(), w_smooth=1.0, maxiter=150)
            if not (r.pos_err < PMAX and math.degrees(r.ang_err) < AMAX):        # 가지가 바뀌어야 하면 다중 시드
                r2 = kin.ik_multi(tg["tip"], tg["axis"], w_axis=W, maxiter=150)
                if r2.pos_err * 1000 + r2.ang_err < r.pos_err * 1000 + r.ang_err:
                    r = r2
        if not (r.pos_err < PMAX and math.degrees(r.ang_err) < AMAX):
            lim = [JOINT_KO[j] + (" 하한" if r.q[j] <= kin.lo[j] + 0.08 else " 상한") for j in range(6)
                   if r.q[j] <= kin.lo[j] + 0.08 or r.q[j] >= kin.hi[j] - 0.08]
            return False, {"kind": "reach", "at": round(k / (n_pts - 1), 2), "pos_mm": round(r.pos_err * 1000, 1),
                           "ang_deg": round(math.degrees(r.ang_err), 1), "limits": lim}
        hits = planner.collisions(r.q)
        if hits:
            return False, {"kind": "collision", "at": round(k / (n_pts - 1), 2), "pairs": sorted(set(hits))[:3]}
        q = r.q; ang_max = max(ang_max, math.degrees(r.ang_err))
    return True, {"ang_dev_max": round(ang_max, 1)}


def search(planner, seam, base, max_tries=None):
    """→ (params | None, info). 1단계(엄격) 전 후보 → 없으면 2단계(계획기 기준) 전 후보. 어느 단계든 충돌은 불합격."""
    tried, fails, reasons = 0, {}, {"reach": 0, "collision": 0}
    cands = candidates(base, seam.joint_type)
    for stage, tol in (("strict", STRICT), ("soft", SOFT)):
        for cand in cands:
            tried += 1
            ok, info = quick_check(planner, seam, cand, tol=tol)
            if ok:
                return cand, {"tried": tried, "stage": stage, **info}
            if stage == "strict":                           # 이유 집계는 1단계 기준(정확히 맞출 수 있는지)
                reasons[info["kind"]] += 1
                fails.setdefault(info["kind"], info)
            elif info["kind"] == "collision":
                fails.setdefault("collision_soft", info); reasons["soft_collision"] = reasons.get("soft_collision", 0) + 1
            if max_tries and tried >= max_tries:
                break
    if "collision" not in fails and "collision_soft" in fails:
        fails["collision"] = fails["collision_soft"]
    return None, {"tried": tried, "reasons": reasons, "reach_fail": fails.get("reach"), "collision_fail": fails.get("collision")}


def why_text(info) -> str:
    r, f, c = info.get("reasons", {}), info.get("reach_fail") or {}, info.get("collision_fail") or {}
    if r.get("collision", 0) and not r.get("reach", 0):
        return f"충돌로 진행할 수 없음 — 토치 조건 {info['tried']}가지 모두 충돌(예: {', '.join(c.get('pairs', []))})"
    lim = ", ".join(f.get("limits") or []) or "관절 한계 근처"
    tail = f" · 닿는 조건 {r['collision']}가지는 충돌(예: {', '.join(c.get('pairs', [])[:1])})" if r.get("collision") else ""
    if r.get("soft_collision"):
        tail += f" · 각도 오차를 허용한 조건 {r['soft_collision']}가지도 충돌(예: {', '.join(c.get('pairs', [])[:1])})"
    return (f"진행할 수 없음 — 관절 가동범위 한계({lim}): 토치 조건 {info['tried']}가지 중 {r.get('reach', 0)}가지는 용접선 일부"
            f"(진행 {f.get('at', '?')})에 닿지 못함(가장 표준에 가까운 조건: 위치 {f.get('pos_mm', '?')} mm·토치 각 {f.get('ang_deg', '?')}° 부족){tail}")


def plan_seams(planner, seams, base, q_start=None, labels=None):
    """용접선마다 즉석 탐색 → 가능한 것만 용접선별 조건으로 한 계획. → (plan | None, items)
    items: [{id, label, status: ok|skipped, params?, deviation?, reason?}]"""
    labels = labels or {}
    items, ok_seams, sp = [], [], {}
    for sm in seams:
        cand, info = search(planner, sm, base)
        it = {"id": sm.id, "label": labels.get(sm.id, sm.id), "points": [list(map(float, q)) for q in sm.points]}   # UI: 불가 면 표시
        if cand is None:
            it.update(status="skipped", reason=why_text(info), tried=info["tried"])
        else:
            it.update(status="ok", tried=info["tried"], params={"work_angle_deg": cand.work_angle_deg, "travel_angle_deg": cand.travel_angle_deg,
                                                                "technique": cand.technique, "reverse": cand.reverse})
            std = base.work_angle_deg if base.work_angle_deg is not None else {"fillet": 45.0, "butt": 90.0, "lap": 65.0}.get(sm.joint_type, 60.0)
            if abs(cand.work_angle_deg - std) > 1 or abs(cand.travel_angle_deg - base.travel_angle_deg) > 1 or cand.technique != base.technique:
                it["deviation"] = (f"표준(작업각 {std:.0f}°·진행각 {base.travel_angle_deg:.0f}° {base.technique})으로는 닿지 않아 "
                                   f"작업각 {cand.work_angle_deg:.0f}°·진행각 {cand.travel_angle_deg:.0f}° {cand.technique}로 계획")
            if info.get("stage") == "soft":
                it["deviation"] = (it.get("deviation", "") + " — " if it.get("deviation") else "") + \
                    f"토치 각을 정확히 맞출 수 없어 최대 {info.get('ang_dev_max')}° 벗어난 채 계획(로봇 손목 한계)"
            ok_seams.append(sm); sp[sm.id] = cand
        items.append(it)
    plan = None
    while ok_seams:
        plan = planner.plan(ok_seams, base, q_start=q_start, seam_params=sp)
        bad = _colliding_seams(plan)
        if not bad:
            break
        for sid in bad:                                   # 최종 계획에서 충돌한 용접선은 빼고 다시(충돌이면 진행 안 함)
            for it in items:
                if it["id"] == sid and it["status"] == "ok":
                    it.update(status="skipped", reason="충돌로 진행할 수 없음 — 전체 경로(접근·이동 포함) 검증에서 충돌")
        ok_seams = [s for s in ok_seams if s.id not in bad]
        plan = None
    return plan, items


def _colliding_seams(plan):
    """최종 계획에서 충돌·도달 실패가 난 용접선 id. 충돌 시각 → seam_idx(이동 구간이면 가장 가까운 용접선)."""
    rep = plan.report
    ids = set()
    for sr, sm in zip(rep.get("seams", []), plan.seams):
        if sr.get("max_pos_err_mm", 0) > 1.5:
            ids.add(sm.id)
    if rep.get("collisions"):
        si = np.asarray(plan.seam_idx)
        for c in rep["collisions"]:
            k = int(np.argmin(np.abs(plan.t - c["t"])))
            j = si[k]
            if j < 0:
                near = np.where(si >= 0)[0]
                if len(near):
                    j = si[near[np.argmin(np.abs(near - k))]]
            if 0 <= j < len(plan.seams):
                ids.add(plan.seams[j].id)
        if not ids:
            ids.add(plan.seams[-1].id)
    return sorted(ids)
