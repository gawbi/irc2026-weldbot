"""E6: 물리 시뮬 추종 실험 — 중력보상/양자화/지연/도메인 랜덤화가 비드 정확도에 주는 영향."""
import json, sys, time
import numpy as np
sys.path.insert(0, ".")
from weldbot.scene import build_model, make_workpiece, HOME_Q, SERVO
from weldbot.weld_planner import WeldPlanner, WeldParams
from weldbot.sim import SimRobot

rows = []
wp = make_workpiece("fillet"); m = build_model(wp, save=False)
plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(weave="none"))
seam = wp.seams[0].points
def run(label, servo=None, **kw):
    mm = build_model(wp, servo=servo, save=False)
    sim = SimRobot(mm, HOME_Q, servo=servo)
    t = time.time(); r = sim.run_plan(plan, seam_pts=seam, **kw)
    row = dict(label=label, **{k: r[k] for k in ("track_err_mm",)}, bead_dev_mm=r.get("bead_dev_mm"), wall_s=round(time.time()-t, 1))
    rows.append(row); print(json.dumps(row, ensure_ascii=False))
run("ideal(no quant, no latency, gcomp)", quantize=False, latency_steps=0, gravity_comp=True)
run("no gravity comp", gravity_comp=False)
run("gravity comp + quant + 1-step latency", gravity_comp=True)
run("gcomp + latency 3 steps (60ms)", latency_steps=3)
run("gcomp + noise 1 tick", noise_rad=0.0015)
# 도메인 랜덤화: 실제 서보 강성이 모델과 다를 때(보상은 모델 kp 기준)
rng = np.random.default_rng(0)
for i in range(5):
    s = {"kp": SERVO["kp"] * rng.uniform(0.7, 1.3), "damping": SERVO["damping"] * rng.uniform(0.5, 1.5),
         "frictionloss": SERVO["frictionloss"] * rng.uniform(0.5, 2.0)}
    mm = build_model(wp, servo=s, save=False); sim = SimRobot(mm, HOME_Q, servo=s)
    sim.servo["kp"] = SERVO["kp"]   # 보상기는 공칭 kp 사용(모델 불일치 모사)
    r = sim.run_plan(plan, seam_pts=seam, latency_steps=2)
    row = dict(label=f"DR#{i} kp={s['kp']:.1f}", track_err_mm=r["track_err_mm"], bead_dev_mm=r.get("bead_dev_mm"))
    rows.append(row); print(json.dumps(row, ensure_ascii=False))
json.dump(rows, open("experiments/E6_sim_tracking.json", "w"), ensure_ascii=False, indent=1)
