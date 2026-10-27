"""E70: 손목 카메라 인식 강건성 — 영상 교란(잡음·밝기·흐림·JPEG)별 이음 종류 판별(VLM 세움 + 모델 정합 판별)과
모델 정합 위치 오차. 공작물 4종 × 배치 2 × 교란 7. 카메라 장착은 설계값(보정 오차 없음 — 교란 효과만 분리).
결과: experiments/E70_wrist_robust.json"""
import json, sys, time
sys.path.insert(0, ".")
import weldbot  # noqa
import numpy as np, mujoco, cv2
from weldbot.scene import build_model, make_workpiece, HOME_Q
from weldbot.weld_planner import WeldPlanner
from weldbot.render import CamRenderer
from weldbot.wristcam import hover_scan_pose, robot_mask, remove_robot, upright_roi
from weldbot.wrist_locate import WristLocator
from weldbot.vision import seam_error_mm, vlm_classify

rng = np.random.default_rng(5)
PERT = {
    "clean": lambda im: im,
    "noise8": lambda im: np.clip(im + rng.normal(0, 8, im.shape), 0, 255).astype(np.uint8),
    "noise16": lambda im: np.clip(im + rng.normal(0, 16, im.shape), 0, 255).astype(np.uint8),
    "dark-35%": lambda im: np.clip(im * 0.65, 0, 255).astype(np.uint8),
    "bright+30%": lambda im: np.clip(im * 1.3, 0, 255).astype(np.uint8),
    "blur5": lambda im: cv2.GaussianBlur(im, (0, 0), 2.2),
    "jpeg30": lambda im: cv2.imdecode(cv2.imencode(".jpg", im[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 30])[1], 1)[:, :, ::-1],
}
rows = []
for kind in ["fillet", "lap", "butt", "circle"]:
    for j in range(2):
        x0, y0, yaw = 0.27 + rng.uniform(-0.015, 0.015), rng.uniform(-0.025, 0.025), (0 if kind == "circle" else rng.uniform(-10, 10))
        wp = make_workpiece(kind, x0=x0, y0=y0, yaw_deg=yaw)
        m = build_model(wp, save=False, markers=True, wristcam={"ignore_calibration": True})
        q, vis = hover_scan_pose(WeldPlanner(build_model(make_workpiece(kind), save=False, markers=True, wristcam={"ignore_calibration": True}), HOME_Q),
                                 make_workpiece(kind).seams[0])
        d = mujoco.MjData(m); d.qpos[:6] = q; mujoco.mj_forward(m, d)
        base = CamRenderer(m, 640, 480).render(d, "wrist_cam_real")
        rmask = robot_mask(m, d); c = m.camera("wrist_cam_real").id
        R, p, fov = d.cam_xmat[c].reshape(3, 3), d.cam_xpos[c], float(m.cam_fovy[c])
        roi = np.array([np.array(b.center) + np.array([sx, sy, sz]) * np.array(b.half) * 1.6 for b in make_workpiece(kind).boxes
                        for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
        for name, f in PERT.items():
            img = f(base.astype(np.float32) if name.startswith(("noise", "dark", "bright")) else base)
            t = time.time()
            v = vlm_classify(upright_roi(remove_robot(img, rmask), m, d, roi), crop=False)
            vk = v.get("joint_type")
            def loc(k):
                L = WristLocator(k, R, p, fov); r = L.locate(img, rmask); L.close(); return r
            r = loc(vk if vk in ("fillet", "lap", "butt", "circle") else kind)
            pick = vk
            if vk in ("lap", "butt"):
                alt = "butt" if vk == "lap" else "lap"; ra = loc(alt)
                if ra["score"] > r["score"] + 0.01:
                    pick, r = alt, ra
            ok = pick == kind
            err = seam_error_mm(r["seam"], wp.seams[0])["mean"] if ok else None
            row = {"kind": kind, "case": j, "pert": name, "vlm": vk, "type": pick, "type_ok": ok, "err_mm": err, "s": round(time.time() - t, 1)}
            rows.append(row); print(json.dumps(row, ensure_ascii=False), flush=True)
json.dump(rows, open("experiments/E70_wrist_robust.json", "w"), ensure_ascii=False, indent=1)
print("\n교란        종류 판별   위치 오차 평균/최대(mm)")
for name in PERT:
    rr = [r for r in rows if r["pert"] == name]; e = [r["err_mm"] for r in rr if r["err_mm"] is not None]
    print(f"{name:11s} {sum(r['type_ok'] for r in rr)}/{len(rr)}      {np.mean(e) if e else float('nan'):.2f} / {max(e) if e else float('nan'):.2f}")
