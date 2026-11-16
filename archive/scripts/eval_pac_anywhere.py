"""E81: PAC 타공판에 블록 1개를 '어디에 꽂아도' — ① 도달·시뮬 검증 지도 ② 상단 카메라 위치 찾기(여러 조명).

① --reach : 핀으로 꽂을 수 있는 모든 배치(199 = 위치 × 방향 2) × 밑동 면(front 기본)에 대해 서버와 같은 검증
            (plan_with_fallback → SimRobot.run_plan(실측 백래시) → sim_verified = 계획 OK + 추종 최대 < 3 mm + 증착 평균 < 1.5 mm).
② --locate N : 무작위 배치 N 개 × 무작위 조명(유리하게 고르지 않음: domain_rand.randomize 세기 1 + 조명 방향 고도 25~90°·방위 전체
            + 그림자 유무 무작위 + 영상 잡음 σ 2 DN) + 상단 카메라 장착 오차(±5 mm, ±1°) → 서버와 같이 ArUco 재보정 →
            pac_board.locate_block(구멍 격자 후보 199 개의 투영 윤곽 IoU) → 정답 배치를 맞혔는가.

  .venv/bin/python scripts/eval_pac_anywhere.py --reach --face front
  .venv/bin/python scripts/eval_pac_anywhere.py --locate 200
"""
import argparse
import json
import os
import sys
import time
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401
import numpy as np

SCAN_Q = [1.5, 0.0, 0.8, -1.0, 0.0, 0.0, 0.0]            # server.SCAN_Q (팔을 옆으로 비킨 촬영 자세)


def reach_one(job):
    cell, face = job
    from weldbot import pac_board as P
    from weldbot.backlash import load_backlash
    from weldbot.scene import HOME_Q, build_model
    from weldbot.sim import SimRobot
    from weldbot.weld_planner import WeldParams, WeldPlanner, plan_with_fallback
    wp = P.block_workpiece(tuple(cell), face=face)
    m = build_model(wp, save=False)
    t0 = time.time()
    plan = plan_with_fallback(WeldPlanner(m, HOME_Q), wp.seams, WeldParams())
    out = dict(cell=list(cell), face=face, ok=bool(plan.report["ok"]), center=wp.boxes[0].center[:2],
               issues=[str(x)[:80] for x in (plan.report.get("issues") or [])[:2]])
    if plan.report["ok"]:
        sim = SimRobot(build_model(wp, save=False), HOME_Q); sim.backlash = load_backlash()
        res = sim.run_plan(plan, seam_pts=wp.seams[0].points)
        dep = res.get("deposit_err_mm", {}).get("mean")
        out.update(track_max=res["track_err_mm"]["weld_max"], dep_mean=dep,
                   verified=bool(res["track_err_mm"]["weld_max"] < 3.0 and dep is not None and dep < 1.5))
    else:
        out["verified"] = False
    out["s"] = round(time.time() - t0, 1)
    return out


def light_randomize(m, rng):
    """조명 방향·그림자 무작위(domain_rand 는 세기·위치만 바꿈)."""
    for i in range(m.nlight):
        el, az = np.radians(rng.uniform(25, 90)), rng.uniform(0, 2 * np.pi)
        m.light_dir[i] = -np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
        m.light_castshadow[i] = int(rng.random() < 0.5)
    return dict(dirs=np.round(m.light_dir, 2).tolist(), shadows=m.light_castshadow.tolist())


def locate_one(seed):
    import mujoco
    from weldbot import pac_board as P
    from weldbot.camcal import refine_extrinsics
    from weldbot.domain_rand import randomize
    from weldbot.render import CamRenderer, camera_matrices
    from weldbot.scene import build_model
    rng = np.random.default_rng(seed)
    cands = P.block_candidates()
    cell = cands[rng.integers(len(cands))]
    wp = P.block_workpiece(cell)
    m = build_model(wp, save=False, markers=True)
    d = mujoco.MjData(m); d.qpos[:7] = SCAN_Q; mujoco.mj_forward(m, d)
    K, R, t = camera_matrices(m, d, "top_cam", 640, 480)       # 명목 장착값(보정 파일 값에 해당)
    info = {"randomize": randomize(m, wp, rng, 1.0), "light": light_randomize(m, rng)}
    cid = m.camera("top_cam").id                                  # 실제 장착은 명목과 다름
    m.cam_pos[cid] += rng.uniform(-0.005, 0.005, 3)
    from weldbot.domain_rand import _qmul, _rot
    m.cam_quat[cid] = _qmul(m.cam_quat[cid], _rot(rng.normal(size=3), np.radians(rng.uniform(-1, 1))))
    mujoco.mj_forward(m, d)
    cam = CamRenderer(m, 640, 480)
    img = cam.render(d, "top_cam"); cam.close()
    img = np.clip(img.astype(np.float32) + rng.normal(0, 2.0, img.shape), 0, 255).astype(np.uint8)
    R2, t2, cal = refine_extrinsics(img, K, R, t)
    r = P.locate_block(img, K, R2, t2)
    out = dict(seed=seed, cell=list(cell), markers=cal.get("markers"), extr_ok=bool(cal.get("ok")),
               **{("det_cell" if k == "cell" else k): (list(v) if isinstance(v, tuple) else v) for k, v in r.items()})
    out["correct"] = bool(r.get("ok") and tuple(r["cell"]) == tuple(cell))
    if r.get("ok") and not out["correct"]:                        # 틀렸으면 얼마나(블록 가운데 거리 mm)
        c_true = P._cell_corners_irc(tuple(cell), P.BLOCK_H).mean(0); c_det = P._cell_corners_irc(tuple(r["cell"]), P.BLOCK_H).mean(0)
        out["off_mm"] = round(float(np.linalg.norm(c_true[:2] - c_det[:2]) * 1000), 1)
    out["shadows"] = info["light"]["shadows"]
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--reach", action="store_true")
    ap.add_argument("--face", default="front")
    ap.add_argument("--locate", type=int, default=0)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--seed", type=int, default=81000)
    a = ap.parse_args()
    os.makedirs("experiments", exist_ok=True)
    if a.reach:
        from weldbot.pac_board import block_candidates
        jobs = [(c, a.face) for c in block_candidates()]
        with Pool(a.workers) as pool:
            rows = pool.map(reach_one, jobs, chunksize=1)
        v = [r for r in rows if r["verified"]]
        print(f"REACH face={a.face}: 계획 OK {sum(r['ok'] for r in rows)}/{len(rows)}, sim_verified {len(v)}/{len(rows)}")
        json.dump(rows, open(f"experiments/E81_reach_{a.face}.json", "w"), indent=1, ensure_ascii=False)
    if a.locate:
        with Pool(a.workers) as pool:
            rows = pool.map(locate_one, [a.seed + i for i in range(a.locate)], chunksize=1)
        ok = sum(r["correct"] for r in rows)
        wrong = [r for r in rows if r.get("ok") and not r["correct"]]
        print(f"LOCATE: 정답 배치 {ok}/{len(rows)}, 실패(못 찾음) {sum(not r.get('ok') for r in rows)}, 다른 배치 {len(wrong)}"
              f" (거리 {[r.get('off_mm') for r in wrong][:10]}), 마커 재보정 성공 {sum(r['extr_ok'] for r in rows)}/{len(rows)}")
        json.dump(rows, open("experiments/E81_locate.json", "w"), indent=1, ensure_ascii=False)
