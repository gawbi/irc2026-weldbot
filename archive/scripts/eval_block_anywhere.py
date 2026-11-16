"""E81: 블록 1개를 어디에 어떤 각도로 놓아도 — 상단 고정 카메라 + 손목 카메라만으로 밑동 필릿 용접선 추정 정확도.

시행마다(유리한 조건을 고르지 않음):
  자세    : 작업 영역 전체 연속 균등(x, y), yaw −90~90° 균등. env = table(테이블 위) | pac(타공판 위, 구멍 사전정보 안 씀)
  조명    : domain_rand.randomize(세기 1: 조명 세기·위치, 블록·테이블 색, 카메라) + 조명 방향(고도 25~90°, 방위 전체)·그림자 무작위,
            영상 잡음 σ 2 DN
  상단 카메라: 장착 오차 ±5 mm·±1° → 서버 scan 과 같이 ArUco 재보정(명목 K·R·t 에서 시작)
  손목 카메라: 손-눈 보정 잔차 0.5 mm·0.15°(E63 시뮬 수준) — 추정은 명목 장착값으로
단계: ① 상단 전역(coarse_pose) ② 상단 정밀(WristLocator, 상단 시점) ③ 손목 정밀(hover_scan_pose 로 근접 → WristLocator)
지표: 용접선(같은 물리 면 밑동) 최대 거리 mm, 중심 mm, 각도 °. 성공 = 최종 용접선 ≤ 1.0 mm.

  .venv/bin/python scripts/eval_block_anywhere.py --env pac --n 60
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


def sample_pose(env, rng):
    if env == "pac":
        from weldbot import pac_board as P
        tx = P.jig_t()[0]
        return float(rng.uniform(tx - 0.10, tx + 0.09)), float(rng.uniform(-0.10, 0.10)), float(rng.uniform(-90, 90))
    return float(rng.uniform(0.17, 0.36)), float(rng.uniform(-0.15, 0.15)), float(rng.uniform(-90, 90))


def roi_for(env):
    if env == "pac":
        from weldbot import pac_board as P
        lo, hi = P._bbox("pegboard"); wlo, _ = P._bbox("pegboard", zmin=P.BOARD_T + 5)
        return [P.to_irc([x, y, 0])[:2].tolist() for x, y in ((lo[0] + 3, lo[1] + 3), (hi[0] - 3, lo[1] + 3), (hi[0] - 3, wlo[1] - 3), (lo[0] + 3, wlo[1] - 3))]
    return [(0.10, -0.25), (0.45, -0.25), (0.45, 0.25), (0.10, 0.25)]


def pose_err(est, wp_true):
    b = wp_true.boxes[0]
    dyaw = (est[2] - math.degrees(getattr(b, "yaw", 0.0)) + 90) % 180 - 90          # 사각형은 180° 대칭
    return round(math.hypot(est[0] - b.center[0], est[1] - b.center[1]) * 1000, 2), round(abs(dyaw), 2)


def trial(job):
    env, seed = job
    import mujoco
    from weldbot.block_free import coarse_pose, seam_error_mm
    from weldbot.camcal import refine_extrinsics
    from weldbot.domain_rand import _qmul, _rot, randomize
    from weldbot.render import CamRenderer, camera_matrices
    from weldbot.scene import HOME_Q, build_model, make_workpiece
    from weldbot.weld_planner import WeldPlanner
    from weldbot.wrist_locate import WristLocator
    from weldbot.wristcam import hover_scan_pose, robot_mask
    kind = "block_pac" if env == "pac" else "block"
    rng = np.random.default_rng(seed)
    x, y, yaw = sample_pose(env, rng)
    wp_t = make_workpiece(kind, x, y, yaw)
    out = dict(env=env, seed=seed, truth=[round(x, 4), round(y, 4), round(yaw, 1)])
    t0 = time.time()
    # 실제 장면(무작위 조명·장착 오차)
    mt = build_model(wp_t, save=False, markers=True)
    randomize(mt, wp_t, rng, 1.0)
    for i in range(mt.nlight):
        el, az = math.radians(rng.uniform(25, 90)), rng.uniform(0, 2 * math.pi)
        mt.light_dir[i] = -np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
        mt.light_castshadow[i] = int(rng.random() < 0.5)
    ct = mt.camera("top_cam").id
    # 명목 모델(추정에 쓰는 장착값): 장면과 같은 지그, 공작물만 명목 위치
    mn = build_model(make_workpiece(kind, 0.27, 0.0, 0.0), save=False, markers=True)
    dn = mujoco.MjData(mn); dn.qpos[:7] = SCAN_Q; mujoco.mj_forward(mn, dn)
    K, R, t = camera_matrices(mn, dn, "top_cam", 640, 480)
    mt.cam_pos[ct] += rng.uniform(-0.005, 0.005, 3)
    mt.cam_quat[ct] = _qmul(mt.cam_quat[ct], _rot(rng.normal(size=3), math.radians(rng.uniform(-1, 1))))
    cw = mt.camera("wrist_cam_real").id
    mt.cam_pos[cw] += rng.normal(0, 0.0005 / math.sqrt(3), 3)
    mt.cam_quat[cw] = _qmul(mt.cam_quat[cw], _rot(rng.normal(size=3), math.radians(0.15)))
    dt_ = mujoco.MjData(mt); dt_.qpos[:7] = SCAN_Q; mujoco.mj_forward(mt, dt_)
    cam = CamRenderer(mt, 640, 480)
    img = cam.render(dt_, "top_cam")
    img = np.clip(img.astype(np.float32) + rng.normal(0, 2.0, img.shape), 0, 255).astype(np.uint8)
    R2, t2, cal = refine_extrinsics(img, K, R, t)
    out["extr_ok"] = bool(cal.get("ok"))
    # ① 상단 전역
    c0, ci = coarse_pose(img, K, R2, t2, kind, roi_for(env))
    if c0 is None:
        out.update(stage="coarse_fail", info=ci, ok=False); cam.close(); return out
    out["coarse"] = dict(zip(("center_mm", "yaw_deg"), pose_err(c0, wp_t)))
    out["coarse"]["seam_mm"] = round(seam_error_mm(make_workpiece(kind, *c0).seams[0], wp_t), 2)
    # ② 상단 정밀
    rm_top = robot_mask(mn, dn, cam="top_cam", W=640, H=480)
    loc = WristLocator(kind, R2, t2, float(mn.cam_fovy[mn.camera("top_cam").id]), center=c0[:2], yaw0=c0[2])
    try:
        r1 = loc.locate(img, rm_top, span=(0.015, 0.015, 8.0))
    finally:
        loc.close()
    e1 = (r1["x0"], r1["y0"], r1["yaw_deg"])
    out["top"] = dict(zip(("center_mm", "yaw_deg"), pose_err(e1, wp_t)), seam_mm=round(seam_error_mm(r1["seam"], wp_t), 2), score=round(r1["score"], 3))
    # ③ 손목 정밀: 추정 용접선이 보이는 손목 자세 → 근접 촬영
    wp_e = make_workpiece(kind, *e1)
    me = build_model(wp_e, save=False, markers=True)
    q_scan, vis = hover_scan_pose(WeldPlanner(me, HOME_Q), wp_e.seams[0])
    if q_scan is None:
        out.update(stage="no_wrist_pose", ok=out["top"]["seam_mm"] <= 1.0, s=round(time.time() - t0, 1)); cam.close(); return out
    dt_.qpos[:6] = q_scan; dt_.qpos[6] = 0.0; mujoco.mj_forward(mt, dt_)
    img_w = cam.render(dt_, "wrist_cam_real"); cam.close()
    img_w = np.clip(img_w.astype(np.float32) + rng.normal(0, 2.0, img_w.shape), 0, 255).astype(np.uint8)
    dn.qpos[:6] = q_scan; dn.qpos[6] = 0.0; mujoco.mj_forward(mn, dn)
    cid = mn.camera("wrist_cam_real").id
    Rc, pc = dn.cam_xmat[cid].reshape(3, 3).copy(), dn.cam_xpos[cid].copy()
    rm = robot_mask(mn, dn, W=640, H=480)
    loc = WristLocator(kind, Rc, pc, float(mn.cam_fovy[cid]), center=e1[:2], yaw0=e1[2])
    try:
        r2 = loc.locate(img_w, rm, span=(0.008, 0.008, 5.0))
    finally:
        loc.close()
    e2 = (r2["x0"], r2["y0"], r2["yaw_deg"])
    out["wrist"] = dict(zip(("center_mm", "yaw_deg"), pose_err(e2, wp_t)), seam_mm=round(seam_error_mm(r2["seam"], wp_t), 2),
                        score=round(r2["score"], 3), seam_vis=round(float(vis), 2))
    out.update(stage="done", ok=out["wrist"]["seam_mm"] <= 1.0, s=round(time.time() - t0, 1))
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--env", default="pac", choices=["pac", "table"])
    ap.add_argument("--n", type=int, default=60)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--seed", type=int, default=81000)
    a = ap.parse_args()
    with Pool(a.workers) as pool:
        rows = pool.map(trial, [(a.env, a.seed + i) for i in range(a.n)], chunksize=1)
    os.makedirs("experiments", exist_ok=True)
    json.dump(rows, open(f"experiments/E81_block_anywhere_{a.env}.json", "w"), indent=1, ensure_ascii=False)

    def stat(key):
        v = [r[key]["seam_mm"] for r in rows if key in r]
        return f"n={len(v)} 용접선 오차 중앙값 {np.median(v):.2f} / 90% {np.percentile(v, 90):.2f} / 최대 {np.max(v):.2f} mm, ≤1 mm {sum(x <= 1 for x in v)}" if v else "n=0"
    print(f"ENV {a.env}: 시행 {len(rows)}, 성공(최종 ≤1 mm) {sum(r.get('ok', False) for r in rows)}, 단계별 실패 "
          f"{ {s: sum(r['stage'] == s for r in rows) for s in set(r['stage'] for r in rows)} }")
    for k in ("coarse", "top", "wrist"):
        print(f"  {k:6s} {stat(k)}")
