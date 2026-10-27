"""E72: 손-눈 보정을 건너뛰면? — 실제 카메라 장착이 설계와 (dp, dθ) 만큼 다를 때, 시스템이 설계(명목) 장착을 믿고
손목 스캔(모델 기반 정합)을 하면 용접선 위치 오차가 얼마나 되는가. 수준: 이상(0) · 보정 후(E63: 0.9 mm·0.04°) ·
보정 전 전형(E63 처음 장착: 3.9 mm·2.7°) · 큰 오장착(6 mm·5°). 공작물 4종 × 배치 2 × 무작위 방향 3.
결과: experiments/E72_handeye_sensitivity.json
"""
import json, os, sys
sys.path.insert(0, ".")
import weldbot  # noqa: F401
import numpy as np
from concurrent.futures import ProcessPoolExecutor

LEVELS = [("ideal", 0.0, 0.0), ("calibrated", 0.9, 0.04), ("uncalibrated", 3.9, 2.7), ("large", 6.0, 5.0)]
PLACE = [(0.276, -0.01, 5.0), (0.262, 0.012, -8.0)]
KINDS = ["fillet", "lap", "butt", "circle"]


def rot(axis, deg):
    from scipy.spatial.transform import Rotation as Rot
    return Rot.from_rotvec(np.asarray(axis) / np.linalg.norm(axis) * np.deg2rad(deg)).as_matrix()


def run(job):
    import mujoco
    from weldbot.scene import HOME_Q, build_model, make_workpiece
    from weldbot.tools import get_tool
    from weldbot.weld_planner import WeldPlanner
    from weldbot.wristcam import hover_scan_pose, load_config, mount_pose, robot_mask
    from weldbot.wrist_locate import WristLocator
    from weldbot.render import CamRenderer
    from weldbot.vision import seam_error_mm
    kind, pi, level, dmm, ddeg, seed = job
    rng = np.random.default_rng(seed)
    nomcfg = {"ignore_calibration": True}
    p, x, y, f = mount_pose(load_config(nomcfg), get_tool()["length"])
    R = np.column_stack([x, y, -f])
    dp = rng.normal(size=3); dp = dp / np.linalg.norm(dp) * dmm / 1000
    Rt = rot(rng.normal(size=3), ddeg) @ R if ddeg > 0 else R
    truecfg = {"calibration": {"R_link_cam": Rt.tolist(), "p_link_cam": (p + dp).tolist()}}
    wp0 = make_workpiece(kind)
    m0 = build_model(wp0, save=False, markers=True, wristcam=nomcfg)
    q, vis = hover_scan_pose(WeldPlanner(m0, HOME_Q), wp0.seams[0])
    x0, y0, yaw = PLACE[pi]
    true = make_workpiece(kind, x0=x0, y0=y0, yaw_deg=yaw if kind != "circle" else 0.0)
    mt = build_model(true, save=False, markers=True, wristcam=truecfg)
    dt = mujoco.MjData(mt); dt.qpos[:6] = q; mujoco.mj_forward(mt, dt)
    cam = CamRenderer(mt, 640, 480); img = cam.render(dt, "wrist_cam_real"); cam.close()
    d0 = mujoco.MjData(m0); d0.qpos[:6] = q; mujoco.mj_forward(m0, d0)      # 시스템이 믿는 카메라(명목)
    c = m0.camera("wrist_cam_real").id
    loc = WristLocator(kind, d0.cam_xmat[c].reshape(3, 3), d0.cam_xpos[c], float(m0.cam_fovy[c]))
    try:
        r = loc.locate(img, robot_mask(m0, d0))
    finally:
        loc.close()
    e = seam_error_mm(r["seam"], true.seams[0])
    return {"kind": kind, "place": pi, "level": level, "dp_mm": dmm, "dtheta_deg": ddeg, "seed": seed,
            "err_mean_mm": round(e["mean"], 2), "err_max_mm": round(e["max"], 2), "score": round(r["score"], 3)}


if __name__ == "__main__":
    jobs = [(k, pi, lv, dm, dd, 1000 * li + 10 * pi + s) for li, (lv, dm, dd) in enumerate(LEVELS) for k in KINDS
            for pi in range(len(PLACE)) for s in range(1 if lv == "ideal" else 3)]
    with ProcessPoolExecutor(max_workers=int(os.environ.get("E72_WORKERS", "8"))) as ex:
        rows = list(ex.map(run, jobs))
    json.dump(rows, open("experiments/E72_handeye_sensitivity.json", "w"), ensure_ascii=False, indent=1)
    print("수준          장착 오차         위치 오차 평균 / 최대(mm)   정합 점수")
    for lv, dm, dd in LEVELS:
        rr = [r for r in rows if r["level"] == lv]
        print(f"{lv:13s} {dm:4.1f} mm {dd:4.2f}°   {np.mean([r['err_mean_mm'] for r in rr]):6.2f} / {max(r['err_max_mm'] for r in rr):6.2f}"
              f"        {np.mean([r['score'] for r in rr]):.3f}")
