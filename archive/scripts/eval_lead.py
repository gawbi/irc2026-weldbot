"""E17: 명령 선행(lead) 보상 — 위빙 시 서보 동특성 지연으로 생기는 증착 오차 감소 실험."""
import json, sys
import numpy as np
sys.path.insert(0, ".")
import weldbot  # noqa
from weldbot.scene import build_model, make_workpiece, HOME_Q, SERVO
from weldbot.weld_planner import WeldPlanner, WeldParams
from weldbot.sim import SimRobot
wp = make_workpiece("fillet"); m = build_model(wp, save=False); pl = WeldPlanner(m, HOME_Q)
rng = np.random.default_rng(7)
servos = [None] + [{"kp": SERVO["kp"] * rng.uniform(0.7, 1.3), "damping": SERVO["damping"] * rng.uniform(0.5, 1.5)} for _ in range(4)]
out = []
for weave, amp, f in [("none", 0, 1), ("zigzag", 3, 1.0), ("zigzag", 2.5, 1.5)]:
    plan = pl.plan(wp.seams, WeldParams(weave=weave, weave_amp_mm=amp, weave_freq_hz=f))
    for lead in [0, 1, 2, 3, 4, 6]:
        de, tr = [], []
        for s in servos:
            mm = build_model(wp, servo=s, save=False); sim = SimRobot(mm, HOME_Q, servo=s); sim.servo["kp"] = SERVO["kp"]
            r = sim.run_plan(plan, seam_pts=wp.seams[0].points, latency_steps=1, lead_steps=lead)
            de.append(r["deposit_err_mm"]["mean"]); tr.append(r["track_err_mm"]["weld_max"])
        row = dict(weave=weave, amp=amp, freq=f, lead=lead, dep_mean=round(float(np.mean(de)), 2),
                   dep_worst=round(float(np.max(de)), 2), track_max_worst=round(float(np.max(tr)), 2))
        out.append(row); print(row, flush=True)
json.dump(out, open("experiments/E17_lead_comp.json", "w"), indent=1)
