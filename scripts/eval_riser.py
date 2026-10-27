"""E68: 로봇 받침대 높이 × 용접봉 길이 — 긴 봉(200·240 mm)을 쓰려면 로봇을 얼마나 올려야 하나.
공구 3종 × 받침 0/30/60/90 mm × 공작물 4종 × 27 배치(x0 0.24/0.27/0.30, y0 ±5 cm, 회전 ±20°), 계획(방향 반전 폴백) +
물리 시뮬 → sim_verified. 결과: experiments/E68_riser.jsonl"""
import itertools, json, os, sys, time
from multiprocessing import Pool
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
sys.path.insert(0, ".")


def cases():
    out = []
    for tool, h, kind, x0, y0, yaw in itertools.product(["mock_torch", "smaw_32", "smaw_40_long"], [0.0, 0.03, 0.06, 0.09],
                                                        ["fillet", "lap", "butt", "circle"], [0.24, 0.27, 0.30], [-0.05, 0.0, 0.05], [-20, 0, 20]):
        if kind == "circle" and yaw != 0:
            continue
        out.append(dict(tool=tool, h=h, kind=kind, x0=x0, y0=y0, yaw=yaw))
    return out


def run(c):
    import numpy as np
    import weldbot  # noqa
    from weldbot.scene import build_model, make_workpiece, HOME_Q
    from weldbot.weld_planner import WeldPlanner, WeldParams, plan_with_fallback
    from weldbot.sim import SimRobot
    from weldbot.tools import get_tool
    t0 = time.time()
    try:
        wp = make_workpiece(c["kind"], x0=c["x0"], y0=c["y0"], yaw_deg=c["yaw"])
        m = build_model(wp, save=False, tool=c["tool"], base_raise=c["h"])
        plan = plan_with_fallback(WeldPlanner(m, HOME_Q), wp.seams, WeldParams(**get_tool(c["tool"]).get("defaults", {})))
        res = SimRobot(m, HOME_Q).run_plan(plan, seam_pts=np.vstack([s.points for s in wp.seams]), latency_steps=2)
        dep = res.get("deposit_err_mm", {}).get("mean")
        ok = bool(plan.report["ok"] and res["track_err_mm"]["weld_max"] < 3.0 and dep is not None and dep < 1.5)
        return {**c, "verified": ok, "deposit_mean": dep, "issue": (plan.report.get("issues") or [""])[0][:60], "wall_s": round(time.time() - t0, 1)}
    except Exception as e:
        return {**c, "verified": False, "error": repr(e)[:200]}


if __name__ == "__main__":
    cs = cases(); print("cases", len(cs), flush=True)
    with open("experiments/E68_riser.jsonl", "w") as f, Pool(12) as pool:
        for i, r in enumerate(pool.imap_unordered(run, cs)):
            f.write(json.dumps(r, ensure_ascii=False) + "\n"); f.flush()
            if (i + 1) % 100 == 0:
                print(i + 1, flush=True)
    rows = [json.loads(l) for l in open("experiments/E68_riser.jsonl")]
    for tool in ["mock_torch", "smaw_32", "smaw_40_long"]:
        print(tool, {h: f"{sum(r['verified'] for r in rows if r['tool']==tool and r['h']==h)}/{sum(1 for r in rows if r['tool']==tool and r['h']==h)}" for h in [0.0, 0.03, 0.06, 0.09]})
    print("done")
