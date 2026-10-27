"""E73: 반복 학습 제어(ILC) — 같은 용접 경로를 반복하며 백래시·처짐 등 계통 오차를 학습해 줄이는지(시뮬).
조건: 공작물 3종 × 관절 백래시 0.5°·1.0°(E56 실측 범위), 5회 학습. 결과: experiments/E73_ilc.json"""
import json, sys
sys.path.insert(0, ".")
import weldbot  # noqa
import numpy as np
from weldbot.scene import HOME_Q, build_model, make_workpiece
from weldbot.weld_planner import WeldParams, WeldPlanner
from weldbot.ilc import learn

rows = []
for kind in ("fillet", "lap", "circle"):
    wp = make_workpiece(kind)
    m = build_model(wp, save=False)
    pl = WeldPlanner(m, HOME_Q)
    plan = pl.plan(wp.seams, WeldParams())
    for bl_deg in (0.5, 1.0):
        bl = np.deg2rad([bl_deg] * 6)
        _, hist = learn(pl, m, plan, HOME_Q, iters=5, gain=0.7, smooth=9, backlash=bl)
        row = {"kind": kind, "backlash_deg": bl_deg, "history": hist}
        rows.append(row)
        print(kind, bl_deg, " → ".join(f"{h['tip_err_mean_mm']:.2f}" + ("*" if h["best"] else "") for h in hist), "mm (평균, *=채택)",
              "| 최대", " → ".join(f"{h['tip_err_max_mm']:.2f}" for h in hist), flush=True)
json.dump(rows, open("experiments/E73_ilc.json", "w"), ensure_ascii=False, indent=1)
