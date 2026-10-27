"""E7: 엔코더 외부 적분 루프(ki) — 서보 강성 불일치(도메인 랜덤화 10개)에서 비드 오차."""
import json, sys
import numpy as np
sys.path.insert(0, ".")
from weldbot.scene import build_model, make_workpiece, HOME_Q, SERVO
from weldbot.weld_planner import WeldPlanner, WeldParams
from weldbot.sim import SimRobot
wp = make_workpiece("fillet"); m = build_model(wp, save=False)
plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams())
rng = np.random.default_rng(42)
servos = [{"kp": SERVO["kp"] * rng.uniform(0.7, 1.3), "damping": SERVO["damping"] * rng.uniform(0.5, 1.5),
           "frictionloss": SERVO["frictionloss"] * rng.uniform(0.5, 2.0)} for _ in range(10)]
out = {}
for ki in [0.0, 2.0, 5.0, 10.0]:
    devs, errs = [], []
    for s in servos:
        mm = build_model(wp, servo=s, save=False); sim = SimRobot(mm, HOME_Q, servo=s); sim.servo["kp"] = SERVO["kp"]
        r = sim.run_plan(plan, seam_pts=wp.seams[0].points, latency_steps=2, outer_ki=ki, noise_rad=0.0015)
        devs.append(r["bead_dev_mm"]["mean"]); errs.append(r["track_err_mm"]["weld_max"])
    out[ki] = dict(bead_dev_mean=round(float(np.mean(devs)), 2), bead_dev_worst=round(float(np.max(devs)), 2),
                   track_weld_max_worst=round(float(np.max(errs)), 2))
    print("ki", ki, out[ki])
json.dump(out, open("experiments/E7_outer_loop.json", "w"), indent=1)
