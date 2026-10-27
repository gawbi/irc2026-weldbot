"""E49: 용접선 인식(CV) 강건성 — 실사 카메라 조건을 흉내 낸 교란별 횡오차·검출률.
교란: 가우시안 잡음, 밝기, 흐림(초점), JPEG 압축, 카메라 외부보정 오차(실제 카메라 위치·자세가 보정값과 다름).
공작물 4종 × 배치 3개(위치 ±2 cm, 회전 ±10°) × 교란. 결과: experiments/E49_vision_robust.json"""
import json, sys
import numpy as np
import cv2
sys.path.insert(0, ".")
import weldbot  # noqa
import mujoco
from weldbot.render import CamRenderer, camera_matrices
from weldbot.scene import build_model, make_workpiece
from weldbot.vision import detect_seams, seam_error_mm
from weldbot.imgq import quality, denoise_if_needed
PRE = len(sys.argv) > 1 and sys.argv[1] == "pre"      # E49c: 품질 진단 + 잡음 제거 후 검출

SCAN_Q = [1.5, 0.0, 0.8, -1.0, 0.0, 0.0, 0.0]
rng = np.random.default_rng(3)
PERT = [("clean", {}), ("noise σ8", {"noise": 8}), ("noise σ16", {"noise": 16}), ("dark −35%", {"gain": 0.65}),
        ("bright +30%", {"gain": 1.3}), ("blur 5px", {"blur": 5}), ("jpeg q30", {"jpeg": 30}),
        ("calib 5mm/1°", {"cam_dpos": 0.005, "cam_drot": 1.0}), ("calib 10mm/2°", {"cam_dpos": 0.010, "cam_drot": 2.0})]


def perturb(img, p):
    x = img.astype(np.float32)
    if "gain" in p:
        x *= p["gain"]
    if "noise" in p:
        x += rng.normal(0, p["noise"], x.shape)
    x = np.clip(x, 0, 255).astype(np.uint8)
    if "blur" in p:
        x = cv2.GaussianBlur(x, (0, 0), p["blur"] / 2)
    if "jpeg" in p:
        ok, b = cv2.imencode(".jpg", x[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, p["jpeg"]])
        x = cv2.imdecode(b, cv2.IMREAD_COLOR)[:, :, ::-1]
    return x


rows = []
for kind in ["fillet", "lap", "butt", "circle"]:
    for j in range(3):
        x0 = 0.27 + rng.uniform(-0.02, 0.02); y0 = rng.uniform(-0.02, 0.02); yaw = rng.uniform(-10, 10)
        wp = make_workpiece(kind, x0=x0, y0=y0, yaw_deg=yaw)
        m = build_model(wp, save=False); d = mujoco.MjData(m); d.qpos[:7] = SCAN_Q; mujoco.mj_forward(m, d)
        K, R, t = camera_matrices(m, d, "top_cam", 640, 480)       # '보정값'(명목)
        cam = CamRenderer(m, 640, 480)
        for name, p in PERT:
            if "cam_dpos" in p:   # 실제 카메라가 보정값과 다른 곳에 있음 → 렌더만 바뀌고 K,R,t 는 명목값
                cid = m.camera("top_cam").id
                pos0, quat0 = m.cam_pos[cid].copy(), m.cam_quat[cid].copy()
                dirv = rng.normal(size=3); dirv /= np.linalg.norm(dirv)
                m.cam_pos[cid] = pos0 + p["cam_dpos"] * dirv
                ax = rng.normal(size=3); ax /= np.linalg.norm(ax)
                dq = np.zeros(4); mujoco.mju_axisAngle2Quat(dq, ax, np.deg2rad(p["cam_drot"]))
                q = np.zeros(4); mujoco.mju_mulQuat(q, quat0, dq); m.cam_quat[cid] = q
                mujoco.mj_forward(m, d)
                img = cam.render(d, "top_cam")
                m.cam_pos[cid], m.cam_quat[cid] = pos0, quat0; mujoco.mj_forward(m, d)
            else:
                img = perturb(cam.render(d, "top_cam"), p)
            q = quality(img)
            if PRE:
                img, _ = denoise_if_needed(img, q)
            seams, info, _ = detect_seams(img, K, R, t)
            if seams:
                e = seam_error_mm(seams[0], wp.seams[0])
                rows.append(dict(kind=kind, rep=j, pert=name, found=True, err=e["mean"], type_ok=e["type_ok"], warn=q["warnings"]))
            else:
                rows.append(dict(kind=kind, rep=j, pert=name, found=False, err=None, type_ok=False, warn=q["warnings"]))
        cam.close()
json.dump(rows, open("experiments/E49c_vision_robust_pre.json" if PRE else "experiments/E49_vision_robust.json", "w"), ensure_ascii=False, indent=1)
print(f"{'교란':14s} {'검출':>6s} {'횡오차 평균':>10s} {'최대':>7s} {'종류(CV)':>8s}  경고 발생")
for name, _ in PERT:
    r = [x for x in rows if x["pert"] == name]
    f = [x for x in r if x["found"]]
    errs = [x["err"] for x in f]
    print(f"{name:14s} {len(f):3d}/{len(r):<2d} {np.mean(errs) if errs else float('nan'):10.2f} {np.max(errs) if errs else float('nan'):7.2f} "
          f"{sum(x['type_ok'] for x in r):5d}/{len(r)}  {sum(1 for x in r if x['warn'])}/{len(r)}")
