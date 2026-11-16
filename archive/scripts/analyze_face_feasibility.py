"""E82: 블록 좌·우 면 밑동 필릿 — 정말 해가 없는가, 계획기가 못 찾은 것인가?

용접선 위 점마다 토치 축 후보(작업각 15~80° × 진행각 -30~+30°, 면 바깥쪽에서 이음을 향함) × IK 출발점(홈 + 무작위 20)을
전수로 풀어 분류한다:
  reach  : 관절 한계 안에서 토치 끝 위치 오차 < 0.5 mm · 축 오차 < 3° (충돌 무시)
  free   : reach 이면서 팔·토치·손목 카메라가 블록·타공판·받침과 충돌 없음(침투 > 0.5 mm)
점마다 reach 0 → 가동범위 한계, reach>0·free 0 → 기하(충돌) 한계, free>0 → 해 존재.
연속 경로 확인: 점마다 free 해 중 이웃 점과 관절 변화가 작은 사슬이 용접선 전체를 잇는지(관절 최대 변화 < 0.35 rad).

  .venv/bin/python scripts/analyze_face_feasibility.py --pose 0.25 0 0 --face left
"""
import argparse
import json
import math
import os
import sys
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401
import numpy as np

STANDOFF = 0.012
WORK = list(range(15, 81, 5))
TRAVEL = list(range(-30, 31, 10))
ROBOT = ("shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_flex_link", "wrist_yaw_link", "gripper_link", "jaw_link", "torch")


def setup(pose, face):
    from weldbot.block_free import face_seams
    from weldbot.scene import build_model, make_workpiece
    wp = make_workpiece("block_pac", *pose)
    m = build_model(wp, save=False)
    sm = face_seams("block_pac", *pose, [face])[0]
    return m, sm


def collides(m, d, robot_ids):
    for i in range(d.ncon):
        c = d.contact[i]
        if c.dist > -0.0005:
            continue
        b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        r1, r2 = b1 in robot_ids, b2 in robot_ids
        if r1 != r2:                                       # 로봇 ↔ 환경(블록·타공판·받침·테이블)
            return True, (m.geom(c.geom1).name or m.body(b1).name, m.geom(c.geom2).name or m.body(b2).name)
    return False, None


def point_job(job):
    pose, face, k, n_pts, seed = job
    import mujoco
    from weldbot.kinematics import Kinematics
    from weldbot.scene import HOME_Q
    m, sm = setup(pose, face)
    d = mujoco.MjData(m)
    kin = Kinematics(m)
    robot_ids = {m.body(b).id for b in ROBOT}
    P0, P1 = np.array(sm.points[0]), np.array(sm.points[-1])
    u = (P1 - P0) / np.linalg.norm(P1 - P0)
    n = np.array(sm.nb, float)                            # 블록 옆면 바깥 법선(수평)
    s = (k + 0.5) / n_pts
    p = P0 + s * (P1 - P0)
    rng = np.random.default_rng(seed + k)
    seeds = [np.array(HOME_Q[:6], float)] + [rng.uniform(kin.lo, kin.hi) for _ in range(20)]
    out = {"k": k, "s": round(s, 2), "reach": 0, "free": 0, "free_axes": [], "sols": [], "best_reach": None, "collide_pairs": {}}
    for w in WORK:
        for tr in TRAVEL:
            # 토치 축(끝 방향): 위에서 바깥 법선 쪽으로 w 만큼 기울인 방향의 반대(이음을 향함) + 진행 방향 tr
            a = -(math.cos(math.radians(w)) * np.array([0, 0, 1.0]) + math.sin(math.radians(w)) * n)
            a = a * math.cos(math.radians(tr)) + u * math.sin(math.radians(tr)); a /= np.linalg.norm(a)
            tgt = p - a * STANDOFF
            best = None
            for q0 in seeds:
                r = kin.solve(tgt, a, q0.copy(), w_axis=200.0, maxiter=150)
                if r.pos_err < 5e-4 and math.degrees(r.ang_err) < 3.0:
                    d.qpos[:6] = r.q; d.qpos[6] = 0.0; mujoco.mj_forward(m, d)
                    col, pair = collides(m, d, robot_ids)
                    best = best or ("reach", r.q)
                    if not col:
                        best = ("free", r.q); break
                    key = "↔".join(sorted(pair)); out["collide_pairs"][key] = out["collide_pairs"].get(key, 0) + 1
                elif out["best_reach"] is None or r.pos_err < out["best_reach"][0]:
                    out["best_reach"] = (float(r.pos_err), float(math.degrees(r.ang_err)), np.round(r.q, 3).tolist())
            if best:
                out["reach"] += 1
                if best[0] == "free":
                    out["free"] += 1; out["free_axes"].append([w, tr]); out["sols"].append(np.round(best[1], 4).tolist())
    if out["best_reach"]:
        q = np.array(out["best_reach"][2]); lim = [(i, round(float(q[i]), 2)) for i in range(6) if q[i] <= kin.lo[i] + 0.06 or q[i] >= kin.hi[i] - 0.06]
        out["best_reach"] = {"pos_mm": round(out["best_reach"][0] * 1000, 1), "ang_deg": round(out["best_reach"][1], 1), "at_limit": lim}
    return out


def chain(points):
    """점마다 free 해 집합에서, 이웃 점 사이 관절 최대 변화 < 0.35 rad 로 처음부터 끝까지 잇는 사슬이 있는가(동적 계획)."""
    if any(not p["sols"] for p in points):
        return False
    reach = [np.ones(len(points[0]["sols"]), bool)]
    for i in range(1, len(points)):
        A, B = np.array(points[i - 1]["sols"]), np.array(points[i]["sols"])
        ok = np.zeros(len(B), bool)
        for j, b in enumerate(B):
            ok[j] = np.any(reach[-1] & (np.max(np.abs(A - b), axis=1) < 0.35))
        reach.append(ok)
    return bool(reach[-1].any())


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--pose", type=float, nargs=3, default=[0.25, 0.0, 0.0])
    ap.add_argument("--face", default="left")
    ap.add_argument("--pts", type=int, default=6)
    ap.add_argument("--workers", type=int, default=6)
    a = ap.parse_args()
    with Pool(a.workers) as pool:
        pts = pool.map(point_job, [(tuple(a.pose), a.face, k, a.pts, 820) for k in range(a.pts)])
    ok_chain = chain(pts)
    summ = {"pose": a.pose, "face": a.face, "axes_tried": len(WORK) * len(TRAVEL),
            "points": [{k: p[k] for k in ("s", "reach", "free", "best_reach", "collide_pairs")} for p in pts], "continuous_free_path": ok_chain}
    for p in pts:
        print(f"  s={p['s']:.2f} 도달 {p['reach']:3d}/{summ['axes_tried']}  충돌없음 {p['free']:3d}  "
              f"충돌없는 각도(작업,진행) {p['free_axes'][:6]}{'…' if len(p['free_axes']) > 6 else ''}  "
              f"{'' if p['reach'] else '최선 ' + json.dumps(p['best_reach'], ensure_ascii=False)}  충돌쌍 {dict(sorted(p['collide_pairs'].items(), key=lambda kv: -kv[1])[:2])}")
    print("연속 경로(충돌 없음) 존재:", ok_chain)
    os.makedirs("experiments", exist_ok=True)
    json.dump({**summ, "raw": pts}, open(f"experiments/E82_face_{a.face}_{'_'.join(str(v) for v in a.pose)}.json", "w"), indent=1, ensure_ascii=False)
