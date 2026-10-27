"""E25: 시스템 end-to-end 정확도 — 비전 검출 용접선 → 계획(조준점 보정) → 물리 시뮬(선행6·중력FF·외부루프)
→ 정답 용접선 대비 비드 오차. 이음 4종 × 무작위 배치 5회. 서보는 매 회 도메인 랜덤화(kp ±25%)."""
import json, sys, time
sys.path.insert(0, ".")
import weldbot  # noqa
import numpy as np, mujoco
from weldbot.scene import build_model, make_workpiece, HOME_Q, SERVO
from weldbot.render import CamRenderer, camera_matrices
from weldbot.vision import detect_seams
from weldbot.weld_planner import WeldPlanner, WeldParams
from weldbot.sim import SimRobot, bead_deviation
SCAN_Q = [1.5, 0.0, 0.8, -1.0, 0, 0, 0]
rng = np.random.default_rng(2025)
rows = []
for kind in ["fillet", "lap", "butt", "circle"]:
    for trial in range(5):
        x0 = 0.27 + rng.uniform(-0.015, 0.015); y0 = rng.uniform(-0.03, 0.03); yaw = rng.uniform(-12, 12) if kind != "circle" else 0
        wp = make_workpiece(kind, x0=x0, y0=y0, yaw_deg=yaw)
        m = build_model(wp, save=False); d = mujoco.MjData(m); d.qpos[:7] = SCAN_Q; mujoco.mj_forward(m, d)
        r = CamRenderer(m, 640, 480); img = r.render(d, "top_cam"); r.close()
        seams, info, _ = detect_seams(img, *camera_matrices(m, d, "top_cam", 640, 480))
        if not seams:
            rows.append(dict(kind=kind, trial=trial, ok=False, why="vision")); print(kind, trial, "vision FAIL"); continue
        # 이음 종류는 비스듬 카메라 VLM 이 맡는다(E23: 20/20) → 여기선 정답 종류를 사용, 기하는 CV
        seams[0].joint_type = wp.seams[0].joint_type
        if kind != "butt":
            seams[0].na, seams[0].nb = wp.seams[0].na, wp.seams[0].nb
        t = time.time()
        plan = WeldPlanner(m, HOME_Q).plan(seams, WeldParams(weave="none"))
        kp = SERVO["kp"] * rng.uniform(0.75, 1.25)
        sim = SimRobot(build_model(wp, servo={"kp": kp}, save=False), HOME_Q, servo={"kp": kp}); sim.servo["kp"] = SERVO["kp"]
        res = sim.run_plan(plan, seam_pts=wp.seams[0].points, latency_steps=2)
        bead = np.array(res["bead"]) if res["bead"] else np.zeros((0, 3))
        dev = bead_deviation(bead, wp.seams[0].points) if len(bead) else {"mean": None, "max": None}
        G = np.asarray(wp.seams[0].points, float)
        if len(G) == 2 and len(bead):   # 직선: 횡오차(무한 직선) + 양 끝 위치 오차 분리
            g0, gd = G[0], (G[1] - G[0]) / np.linalg.norm(G[1] - G[0]); L = np.linalg.norm(G[1] - G[0])
            v = bead - g0; sl = v @ gd; lat = np.linalg.norm(v - np.outer(sl, gd), axis=1)
            dev["lateral_mean"] = round(float(lat.mean()) * 1000, 2); dev["lateral_max"] = round(float(lat.max()) * 1000, 2)
            dev["start_err"] = round(float(sl.min()) * 1000, 1); dev["end_err"] = round(float(sl.max() - L) * 1000, 1)
        row = dict(kind=kind, trial=trial, ok=plan.report["ok"], sim_verified=None, score=plan.report["quality_score"],
                   bead_vs_truth=dev, kp=round(kp, 1), plan_s=round(time.time() - t, 1))
        rows.append(row); print(kind, trial, "ok", plan.report["ok"], "score", row["score"], "bead vs truth", dev, flush=True)
summ = {}
for k in ["fillet", "lap", "butt", "circle"]:
    rr = [r for r in rows if r["kind"] == k and r.get("bead_vs_truth", {}).get("mean") is not None]
    summ[k] = {"n_ok": sum(r["ok"] for r in rr), "bead_mean": round(float(np.mean([r["bead_vs_truth"]["mean"] for r in rr])), 2),
               "bead_max": round(float(np.max([r["bead_vs_truth"]["max"] for r in rr])), 2)}
    if rr and "lateral_mean" in rr[0]["bead_vs_truth"]:
        summ[k].update(lateral_mean=round(float(np.mean([r["bead_vs_truth"]["lateral_mean"] for r in rr])), 2),
                       lateral_max=round(float(np.max([r["bead_vs_truth"]["lateral_max"] for r in rr])), 2),
                       end_err_abs_mean=round(float(np.mean([abs(r["bead_vs_truth"]["start_err"]) / 2 + abs(r["bead_vs_truth"]["end_err"]) / 2 for r in rr])), 1))
print("SUMMARY", json.dumps(summ, ensure_ascii=False))
json.dump({"summary": summ, "rows": rows}, open("experiments/E25_system_e2e.json", "w"), ensure_ascii=False, indent=1)
