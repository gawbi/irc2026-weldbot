"""E9: 용접선 비전 인식 정확도 — 공작물 4종 × 위치/회전 랜덤 배치."""
import json, sys
sys.path.insert(0, ".")
import weldbot  # noqa: GL 백엔드 지정이 mujoco import 보다 먼저
import numpy as np, mujoco, cv2
from weldbot.scene import build_model, make_workpiece
from weldbot.render import CamRenderer, camera_matrices
from weldbot.vision import detect_seams, seam_error_mm
SCAN_Q = [1.5, 0.0, 0.8, -1.0, 0, 0, 0]
rng = np.random.default_rng(7)
rows = []
for kind in ["fillet", "butt", "lap", "circle"]:
    for trial in range(5):
        x0 = 0.27 + rng.uniform(-0.02, 0.02); y0 = rng.uniform(-0.03, 0.03); yaw = rng.uniform(-15, 15) if kind != "circle" else 0
        wp = make_workpiece(kind, x0=x0, y0=y0, yaw_deg=yaw)
        m = build_model(wp, save=False); d = mujoco.MjData(m); d.qpos[:7] = SCAN_Q; mujoco.mj_forward(m, d)
        r = CamRenderer(m, 640, 480); img = r.render(d, "top_cam"); r.close()
        K, R, t = camera_matrices(m, d, "top_cam", 640, 480)
        seams, info, dbg = detect_seams(img, K, R, t)
        if trial == 0:
            cv2.imwrite(f"experiments/E9_vision_{kind}.png", dbg[:, :, ::-1])
        if not seams:
            rows.append(dict(kind=kind, trial=trial, ok=False, info=info)); print(kind, trial, "FAIL", info); continue
        e = seam_error_mm(seams[0], wp.seams[0])
        rows.append(dict(kind=kind, trial=trial, ok=True, det_type=seams[0].joint_type, **e))
        print(kind, trial, seams[0].joint_type, e)
json.dump(rows, open("experiments/E9_vision.json", "w"), ensure_ascii=False, indent=1)
for kind in ["fillet", "butt", "lap", "circle"]:
    rr = [r for r in rows if r["kind"] == kind and r["ok"]]
    if rr:
        print(f"SUMMARY {kind}: detect {len(rr)}/5, type_ok {sum(r['type_ok'] for r in rr)}/{len(rr)}, mean dev {np.mean([r['mean'] for r in rr]):.2f}mm, max {max(r['max'] for r in rr):.2f}mm")
