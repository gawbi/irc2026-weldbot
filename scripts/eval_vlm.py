"""E23: 이음 종류 판정 — 고전 CV vs VLM(Qwen3.6 비전) vs 결합. E9 와 같은 무작위 배치 20 장면."""
import json, sys, time
sys.path.insert(0, ".")
import weldbot  # noqa
import numpy as np, mujoco
from weldbot.scene import build_model, make_workpiece
from weldbot.render import CamRenderer, camera_matrices
from weldbot.vision import detect_seams, vlm_classify, fuse_joint_type
SCAN_Q = [1.5, 0.0, 0.8, -1.0, 0, 0, 0]
VIEW = sys.argv[1] if len(sys.argv) > 1 else "top"
rng = np.random.default_rng(7)
rows = []
for kind in ["fillet", "butt", "lap", "circle"]:
    for trial in range(5):
        x0 = 0.27 + rng.uniform(-0.02, 0.02); y0 = rng.uniform(-0.03, 0.03); yaw = rng.uniform(-15, 15) if kind != "circle" else 0
        wp = make_workpiece(kind, x0=x0, y0=y0, yaw_deg=yaw)
        m = build_model(wp, save=False); d = mujoco.MjData(m); d.qpos[:7] = SCAN_Q; mujoco.mj_forward(m, d)
        r = CamRenderer(m, 640, 480); img = r.render(d, "top_cam"); r.close()
        K, R, t = camera_matrices(m, d, "top_cam", 640, 480)
        seams, info, _ = detect_seams(img, K, R, t)
        cv_t = info.get("joint_type", "none")
        if VIEW == "oblique":   # 로봇 쪽에서 비스듬히 본 시점(손목/보조 카메라 모사)
            cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            cam.lookat[:] = (x0, y0, 0.01); cam.distance, cam.azimuth, cam.elevation = 0.26, 200 + rng.uniform(-15, 15), -35
            r = CamRenderer(m, 640, 480); vimg = r.render(d, cam); r.close()
            t0 = time.time(); v = vlm_classify(vimg, crop=False); dt = time.time() - t0
        else:
            t0 = time.time(); v = vlm_classify(img); dt = time.time() - t0
        fused, src = fuse_joint_type(cv_t, v)
        rows.append(dict(kind=kind, trial=trial, cv=cv_t, vlm=v["joint_type"], vlm_conf=v["confidence"], fused=fused, src=src, vlm_s=round(dt, 2), reason=v["reason"]))
        print(kind, trial, "cv:", cv_t, "| vlm:", v["joint_type"], v["confidence"], f"({dt:.1f}s)", "| fused:", fused, src, flush=True)
acc = lambda key: sum(r[key] == r["kind"] for r in rows)
summ = {"n": len(rows), "cv_acc": acc("cv"), "vlm_acc": acc("vlm"), "fused_acc": acc("fused"),
        "vlm_mean_s": round(float(np.mean([r["vlm_s"] for r in rows])), 2)}
for k in ["fillet", "butt", "lap", "circle"]:
    rr = [r for r in rows if r["kind"] == k]
    summ[k] = {"cv": sum(r["cv"] == k for r in rr), "vlm": sum(r["vlm"] == k for r in rr), "fused": sum(r["fused"] == k for r in rr)}
print("SUMMARY", json.dumps(summ))
json.dump({"summary": summ, "rows": rows}, open(f"experiments/E23_vlm_joint_type_{VIEW}.json", "w"), ensure_ascii=False, indent=1)
