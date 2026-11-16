"""E74: 여러 판 배치(config/layout.json 기본 4판) — 용접 순서·TWI 분할 비교 + 배치 탐색 요약.
배치 탐색 원본: scripts/e74/layout_search.py(2판), layout_search_more.py(3·4판) → experiments/E74_layout_ok{2,3,4}.json
결과: experiments/E74_layout.json"""
import json, sys
sys.path.insert(0, ".")
import weldbot  # noqa
from weldbot.scene import HOME_Q, build_model
from weldbot.layout import DEFAULT_LAYOUT, air_travel_mm, make_layout
from weldbot.weld_planner import WeldParams, WeldPlanner
from weldbot.sim import SimRobot

wp = make_layout(DEFAULT_LAYOUT)
m = build_model(wp, save=False)
rows = []
for name, kw in [("지정 순서", {}), ("가까운 순", {"sequence": "nearest"}),
                 ("가까운 순 + 후진법 3조각", {"sequence": "nearest", "segment_mode": "backstep", "segments": 3}),
                 ("가까운 순 + 건너뛰기 3조각", {"sequence": "nearest", "segment_mode": "skip", "segments": 3})]:
    p = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(**kw))
    res = SimRobot(m, HOME_Q).run_plan(p, seam_pts=[s.points for s in wp.seams])
    seq = p.report.get("sequence") or {}
    rows.append({"order": name, "ok": p.report["ok"], "duration_s": p.report["duration_s"],
                 "air_travel_mm": (seq.get("air_travel_mm") or {}).get("planned") or air_travel_mm(p.seams, p.tip[0]),
                 "welds": len(p.seams), "deposit_mean_mm": res.get("deposit_err_mm", {}).get("mean")})
    print(rows[-1], flush=True)
search = []
for n in (2, 3, 4):
    ok = json.load(open(f"experiments/E74_layout_ok{n}.json"))
    search.append({"plates": n, "candidates": 240, "passed": len(ok)})
json.dump({"layout": DEFAULT_LAYOUT, "sequence": rows, "search": search}, open("experiments/E74_layout.json", "w"), ensure_ascii=False, indent=1)
print(search)
