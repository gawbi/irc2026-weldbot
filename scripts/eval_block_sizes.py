"""E83: 블록이 바뀌어도 되는가 — 크기별로 (상단 카메라 인식 → 면마다 그때그때 조건 탐색 계획 → 물리 시뮬 검증).

시행마다: 블록 크기(길이·폭·높이) 고정, 타공판 위 무작위 위치·yaw, E81 과 같은 무작위 조명(domain_rand 세기 1 + 조명 방향·그림자)
· 상단 장착 오차(±5 mm·±1°, ArUco 재보정) · 잡음. 높이는 지정값, 길이·폭은 영상에서 잼.
계획: 스캔 자세·크기로 face_seams(front·left·right) → seam_search.plan_seams(면마다 조건 탐색, 불가 면은 이유와 함께 제외)
→ SimRobot(실측 백래시)로 실행 → 비드 vs 참 용접선(같은 면).

  .venv/bin/python scripts/eval_block_sizes.py --n 16
"""
import argparse
import json
import math
import os
import sys
import time
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401
import numpy as np

SCAN_Q = [1.5, 0.0, 0.8, -1.0, 0.0, 0.0, 0.0]
SIZES = [(30, 30, 15), (40, 40, 20), (68, 50, 25), (100, 50, 30), (60, 40, 45)]
FACES = ["front", "left", "right"]


def trial(job):
    size, seed = job
    import mujoco
    from weldbot import pac_board as PB
    from weldbot.backlash import load_backlash
    from weldbot.block_free import face_seams, scan_block, seam_error_mm
    from weldbot.camcal import refine_extrinsics
    from weldbot.domain_rand import _qmul, _rot, randomize
    from weldbot.render import CamRenderer, camera_matrices
    from weldbot.scene import HOME_Q, build_model, make_workpiece
    from weldbot.seam_search import plan_seams
    from weldbot.sim import SimRobot, bead_deviation
    from weldbot.weld_planner import WeldParams, WeldPlanner
    rng = np.random.default_rng(seed)
    L, W, H = size
    half = max(L, W) / 2000
    tx = PB.jig_t()[0]
    x = float(rng.uniform(tx - 0.135 + half, tx + 0.125 - half)); y = float(rng.uniform(-0.13 + half, 0.13 - half))
    yaw = float(rng.uniform(-90, 90))
    wp_t = make_workpiece("block_pac", x, y, yaw, block_mm=list(size))
    out = dict(size=list(size), seed=seed, truth=[round(x, 4), round(y, 4), round(yaw, 1)])
    t0 = time.time()
    mt = build_model(wp_t, save=False, markers=True)
    randomize(mt, wp_t, rng, 1.0)
    for i in range(mt.nlight):
        el, az = math.radians(rng.uniform(25, 90)), rng.uniform(0, 2 * math.pi)
        mt.light_dir[i] = -np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
        mt.light_castshadow[i] = int(rng.random() < 0.5)
    mn = build_model(make_workpiece("block_pac", 0.25, 0.0, 0.0), save=False, markers=True)
    dn = mujoco.MjData(mn); dn.qpos[:7] = SCAN_Q; mujoco.mj_forward(mn, dn)
    K, R, t = camera_matrices(mn, dn, "top_cam", 640, 480)
    ct = mt.camera("top_cam").id
    mt.cam_pos[ct] += rng.uniform(-0.005, 0.005, 3)
    mt.cam_quat[ct] = _qmul(mt.cam_quat[ct], _rot(rng.normal(size=3), math.radians(rng.uniform(-1, 1))))
    dt_ = mujoco.MjData(mt); dt_.qpos[:7] = SCAN_Q; mujoco.mj_forward(mt, dt_)
    cam = CamRenderer(mt, 640, 480); img = cam.render(dt_, "top_cam"); cam.close()
    img = np.clip(img.astype(np.float32) + rng.normal(0, 2.0, img.shape), 0, 255).astype(np.uint8)
    R2, t2, cal = refine_extrinsics(img, K, R, t)
    seams, info = scan_block(img, K, R2, t2, "block_pac", list(size))
    if not seams:
        out.update(stage="scan_fail", err=info.get("error")); return out
    pose = info["pose"]
    meas = pose["block_mm"]
    out["scan"] = dict(seam_mm=round(seam_error_mm(seams[0], wp_t), 2), size_err_mm=[round(abs(meas[0] - max(L, W)), 1), round(abs(meas[1] - min(L, W)), 1)])
    # 계획: 스캔 자세·잰 크기(짧은 변이 W 가 되도록 yaw 는 coarse 가 긴 변 기준)
    est = face_seams("block_pac", pose["x0"], pose["y0"], pose["yaw_deg"], FACES, meas)
    tru = face_seams("block_pac", x, y, yaw, FACES, list(size))
    m = build_model(wp_t, save=False)
    labels = {sm.id: sm.face for sm in est}
    plan, items = plan_seams(WeldPlanner(m, HOME_Q), est, WeldParams(), labels=labels)
    out["faces"] = {it["label"]: it["status"] for it in items}
    out["reasons"] = {it["label"]: it.get("reason", "")[:90] for it in items if it["status"] == "skipped"}
    if plan is None:
        out.update(stage="all_faces_skipped", s=round(time.time() - t0, 1)); return out
    keep = {sm.id for sm in plan.seams}
    tr = [s_.points for s_ in tru if s_.id in keep]
    sim = SimRobot(build_model(wp_t, save=False), HOME_Q); sim.backlash = load_backlash()
    res = sim.run_plan(plan, seam_pts=[s_.points for s_ in plan.seams] if len(plan.seams) > 1 else plan.seams[0].points)
    dep = res.get("deposit_err_mm", {}).get("mean")
    verified = bool(plan.report["ok"] and res["track_err_mm"]["weld_max"] < 3.0 and dep is not None and dep < 1.5)
    bvt = bead_deviation(np.array(res["bead"]), tr if len(tr) > 1 else tr[0]) if res["bead"] else None
    out.update(stage="done", plan_ok=bool(plan.report["ok"]), verified=verified, score=plan.report.get("quality_score"),
               bead_vs_truth=bvt, s=round(time.time() - t0, 1))
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=16)
    ap.add_argument("--workers", type=int, default=8)
    a = ap.parse_args()
    jobs = [(s, 83000 + 100 * k + i) for k, s in enumerate(SIZES) for i in range(a.n)]
    with Pool(a.workers) as pool:
        rows = pool.map(trial, jobs, chunksize=1)
    json.dump(rows, open("experiments/E83_block_sizes.json", "w"), indent=1, ensure_ascii=False)
    for s in SIZES:
        rr = [r for r in rows if tuple(r["size"]) == s]
        sc = [r["scan"]["seam_mm"] for r in rr if "scan" in r]
        se = [max(r["scan"]["size_err_mm"]) for r in rr if "scan" in r]
        fc = {f: sum(r.get("faces", {}).get(f) == "ok" for r in rr) for f in FACES}
        dn = [r for r in rr if r["stage"] == "done"]
        bv = [r["bead_vs_truth"]["mean"] for r in dn if r.get("bead_vs_truth")]
        print(f"블록 {s[0]}×{s[1]}×{s[2]} mm: 스캔 실패 {sum(r['stage'] == 'scan_fail' for r in rr)}/{len(rr)}, "
              f"용접선 ≤1 mm {sum(v <= 1 for v in sc)}/{len(sc)} (중앙 {np.median(sc) if sc else float('nan'):.2f}), 크기 오차 중앙 {np.median(se) if se else float('nan'):.1f} mm | "
              f"면 가능 로봇쪽 {fc['front']} 왼 {fc['left']} 오 {fc['right']} /{len(rr)} | 전부 불가 {sum(r['stage'] == 'all_faces_skipped' for r in rr)} | "
              f"검증 통과 {sum(r.get('verified', False) for r in dn)}/{len(dn)}, 비드-정답 평균 {np.median(bv) if bv else float('nan'):.2f} mm")
