"""E2/E3: 공작물 4종 × 위빙 유무 계획 검증 배치. 결과는 experiments/ 에 저장."""
import json, sys, time
import numpy as np
sys.path.insert(0, ".")
from weldbot.scene import build_model, make_workpiece, HOME_Q
from weldbot.weld_planner import WeldPlanner, WeldParams

rows = []
for kind in ["fillet", "butt", "lap", "circle"]:
    for weave in ["none", "zigzag", "triangle"]:
        wp = make_workpiece(kind); m = build_model(wp, save=False); pl = WeldPlanner(m, HOME_Q)
        t = time.time(); plan = pl.plan(wp.seams, WeldParams(weave=weave)); dt = time.time() - t
        rep = plan.report; s = rep["seams"][0]
        row = dict(kind=kind, weave=weave, ok=rep["ok"], score=rep["quality_score"], dur=rep["duration_s"],
                   plan_s=round(dt, 2), maxpe_mm=s["max_pos_err_mm"], work=s["work_angle_deg"], travel=s["travel_angle_deg"],
                   vmax=max(rep["joint_vel_max_rad_s"]), ncol=len(rep["collisions"]), issues=rep["issues"], warnings=rep["warnings"])
        rows.append(row)
        print(f"{kind:7s} {weave:8s} ok={rep['ok']!s:5s} score={rep['quality_score']:5.1f} dur={rep['duration_s']:5.1f}s plan={dt:4.1f}s "
              f"pe={s['max_pos_err_mm']:5.2f}mm work={s['work_angle_deg']['mean']:5.1f}/{s['work_angle_deg']['target']} "
              f"travel={s['travel_angle_deg']['mean']:5.1f}/{s['travel_angle_deg']['target']} vmax={max(rep['joint_vel_max_rad_s']):.2f} col={len(rep['collisions'])}")
        for i in rep["issues"] + rep["warnings"]:
            print("     -", i)
tag = sys.argv[1] if len(sys.argv) > 1 else "run"
json.dump(rows, open(f"experiments/{tag}.json", "w"), ensure_ascii=False, indent=1)
