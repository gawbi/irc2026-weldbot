"""E56: 기어 백래시가 비드 정확도에 주는 영향과 대응(외부 적분 루프·토크 부호 역보상).

STS3215 는 출력축 자기 엔코더 → 유격은 위치 루프 '안'에 있다(외부 적분 루프가 볼 수 있음).
최악: 엔코더가 유격을 못 보는 경우(outer_ki=0 으로 근사).
"""
import json, sys, time
import numpy as np
sys.path.insert(0, ".")
from weldbot.scene import build_model, make_workpiece, HOME_Q
from weldbot.weld_planner import WeldPlanner, WeldParams
from weldbot.sim import SimRobot

CASES = [("fillet", dict(weave="none")), ("fillet", dict(weave="zigzag", weave_amp_mm=2.5, weave_freq_hz=1.5)),
         ("butt", dict(work_angle_deg=90, weave="none")), ("circle", dict(weave="none"))]
B_DEG = [0.0, 0.5, 1.0, 2.0]
rows = []
for kind, prm in CASES:
    wp = make_workpiece(kind); m = build_model(wp, save=False)
    plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(**prm))
    seam = np.vstack([s.points for s in wp.seams])
    label = f"{kind}/{prm.get('weave')}"
    for bdeg in B_DEG:
        b = np.deg2rad(bdeg) * np.ones(6)
        conds = [("출력 엔코더+적분(실물 STS3215)", dict(outer_ki=3.0)),
                 ("유격 미관측(최악)", dict(outer_ki=0.0))]
        if bdeg > 0:
            conds += [("적분+역보상(b 정확)", dict(outer_ki=3.0, backlash_comp=b)),
                      ("적분+역보상(b 50% 과소)", dict(outer_ki=3.0, backlash_comp=0.5 * b)),
                      ("적분+역보상(b 50% 과대)", dict(outer_ki=3.0, backlash_comp=1.5 * b))]
        for name, kw in conds:
            sim = SimRobot(m, HOME_Q); sim.backlash = b
            t = time.time(); r = sim.run_plan(plan, seam_pts=seam, latency_steps=2, **kw)
            row = dict(case=label, backlash_deg=bdeg, cond=name, deposit=r["deposit_err_mm"],
                       track=r["track_err_mm"], wall_s=round(time.time() - t, 1))
            rows.append(row)
            print(f"{label:16s} b={bdeg:3.1f}° {name:24s} dep mean {r['deposit_err_mm']['mean']:5.2f} p95 {r['deposit_err_mm']['p95']:5.2f} max {r['deposit_err_mm']['max']:5.2f} mm", flush=True)
json.dump(rows, open(sys.argv[1] if len(sys.argv) > 1 else "experiments/E56_backlash.json", "w"), ensure_ascii=False, indent=1)
