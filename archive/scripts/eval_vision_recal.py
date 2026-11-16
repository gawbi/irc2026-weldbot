"""E49b: 카메라 외부보정 오차 vs 스캔별 ArUco 재보정. 테이블에 실제 마커 텍스처(markers=True)."""
import json, sys
import numpy as np
sys.path.insert(0, ".")
import weldbot  # noqa
import mujoco
from weldbot.camcal import detect_corners, mask_markers, refine_extrinsics
from weldbot.render import CamRenderer, camera_matrices
from weldbot.scene import build_model, make_workpiece
from weldbot.vision import detect_seams, seam_error_mm

SCAN_Q = [1.5, 0.0, 0.8, -1.0, 0.0, 0.0, 0.0]
rng = np.random.default_rng(3)
CASES = [("0 mm / 0°", 0.0, 0.0), ("5 mm / 1°", 0.005, 1.0), ("10 mm / 2°", 0.010, 2.0), ("20 mm / 4°", 0.020, 4.0)]
rows = []
for kind in ["fillet", "lap", "butt", "circle"]:
    for j in range(3):
        x0 = 0.27 + rng.uniform(-0.02, 0.02); y0 = rng.uniform(-0.02, 0.02); yaw = rng.uniform(-10, 10)
        wp = make_workpiece(kind, x0=x0, y0=y0, yaw_deg=yaw)
        m = build_model(wp, save=False, markers=True); d = mujoco.MjData(m); d.qpos[:7] = SCAN_Q; mujoco.mj_forward(m, d)
        K, R, t = [np.array(x) for x in camera_matrices(m, d, "top_cam", 640, 480)]
        cam = CamRenderer(m, 640, 480); cid = m.camera("top_cam").id
        p0, q0 = m.cam_pos[cid].copy(), m.cam_quat[cid].copy()
        for name, dp, dr in CASES:
            v = rng.normal(size=3); v /= np.linalg.norm(v); ax = rng.normal(size=3); ax /= np.linalg.norm(ax)
            dq = np.zeros(4); mujoco.mju_axisAngle2Quat(dq, ax, np.deg2rad(dr)); q = np.zeros(4); mujoco.mju_mulQuat(q, q0, dq)
            m.cam_pos[cid], m.cam_quat[cid] = p0 + dp * v, q; mujoco.mj_forward(m, d)
            img = cam.render(d, "top_cam")
            m.cam_pos[cid], m.cam_quat[cid] = p0, q0; mujoco.mj_forward(m, d)
            masked, _ = mask_markers(img, detect_corners(img))     # 마커는 용접선 검출 전에 지운다
            for mode in ("nominal", "recal"):
                Ru, tu = (R, t)
                info = {}
                if mode == "recal":
                    Ru, tu, info = refine_extrinsics(img, K, R, t)
                seams, _, _ = detect_seams(masked, K, Ru, tu)
                e = seam_error_mm(seams[0], wp.seams[0]) if seams else None
                rows.append(dict(kind=kind, rep=j, case=name, mode=mode, found=bool(seams), err=e["mean"] if e else None,
                                 type_ok=bool(e and e["type_ok"]), recal_ok=info.get("ok"), reproj=info.get("reproj_px")))
        cam.close()
json.dump(rows, open("experiments/E49b_vision_recal_masked.json", "w"), ensure_ascii=False, indent=1)
print(f"{'보정 오차':12s} {'명목 보정값 평균/최대':>18s} {'스캔별 재보정 평균/최대':>20s}  재보정 성공")
for name, _, _ in CASES:
    out = []
    for mode in ("nominal", "recal"):
        e = [r["err"] for r in rows if r["case"] == name and r["mode"] == mode and r["err"] is not None]
        out.append(f"{np.mean(e):6.2f} / {np.max(e):6.2f} ({len(e)}/12)")
    ok = sum(1 for r in rows if r["case"] == name and r["mode"] == "recal" and r["recal_ok"])
    print(f"{name:12s} {out[0]:>18s} {out[1]:>20s}  {ok}/12")
