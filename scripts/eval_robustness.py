"""E60: 강건성 대규모 검증 — 공작물 4종 × 판 위치·각도 × 용접봉/토치 6종.
각 경우: 공구 프로파일로 모델 생성 → 계획(공구별 기본 공정 조건) → 물리 시뮬(지연 2스텝·중력보상·외부 루프) →
서버와 같은 sim_verified 판정(계획 ok + 추종 최대 < 3 mm + 증착 평균 < 1.5 mm). 재학습 없이 IK 가 공구 치수를 따르는지 확인.
결과: experiments/E60_robustness.jsonl"""
import itertools, json, os, sys, time
from multiprocessing import Pool
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1"); os.environ.setdefault("OMP_NUM_THREADS", "1")
sys.path.insert(0, ".")

KINDS = ["fillet", "lap", "butt", "circle"]


def cases():
    out = []
    for kind, x0, y0, yaw in itertools.product(KINDS, [0.22, 0.26, 0.30, 0.34], [-0.08, -0.04, 0.0, 0.04, 0.08], [-30, -15, 0, 15, 30]):
        out.append(dict(grid="workspace", tool="mock_torch", kind=kind, x0=x0, y0=y0, yaw=0 if kind == "circle" else yaw))
    from weldbot.tools import tool_names
    for tool, kind, x0, y0, yaw in itertools.product(tool_names(), KINDS, [0.24, 0.27, 0.30], [-0.05, 0.0, 0.05], [-20, 0, 20]):
        out.append(dict(grid="tools", tool=tool, kind=kind, x0=x0, y0=y0, yaw=0 if kind == "circle" else yaw))
    # 원형은 yaw 무관 → 중복 제거
    seen, uniq = set(), []
    for c in out:
        k = tuple(sorted(c.items()))
        if k not in seen:
            seen.add(k); uniq.append(c)
    return uniq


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
        m = build_model(wp, save=False, tool=c["tool"])
        prm = WeldParams(**get_tool(c["tool"]).get("defaults", {}))
        plan = plan_with_fallback(WeldPlanner(m, HOME_Q), wp.seams, prm) if os.environ.get("E60_FALLBACK") else WeldPlanner(m, HOME_Q).plan(wp.seams, prm)
        rep = plan.report
        res = SimRobot(m, HOME_Q).run_plan(plan, seam_pts=np.vstack([s.points for s in wp.seams]), latency_steps=2)
        dep = res.get("deposit_err_mm", {}).get("mean")
        verified = bool(rep["ok"] and res["track_err_mm"]["weld_max"] < 3.0 and dep is not None and dep < 1.5)
        wa = [w for w in rep.get("warnings", []) if "작업각" in w]
        return {**c, "ok": bool(rep["ok"]), "verified": verified, "score": rep.get("quality_score"),
                "deposit_mean": dep, "deposit_max": res.get("deposit_err_mm", {}).get("max"),
                "track_max": res["track_err_mm"]["weld_max"], "issues": rep.get("issues", [])[:2],
                "work_angle_warn": wa[:1], "dur_s": round(float(plan.t[-1]), 1), "wall_s": round(time.time() - t0, 1)}
    except Exception as e:
        return {**c, "ok": False, "verified": False, "error": repr(e)[:200], "wall_s": round(time.time() - t0, 1)}


if __name__ == "__main__":
    cs = cases()
    print("cases", len(cs), flush=True)
    out = sys.argv[2] if len(sys.argv) > 2 else "experiments/E60_robustness.jsonl"
    done = 0
    with open(out, "w") as f, Pool(int(sys.argv[1]) if len(sys.argv) > 1 else 12) as pool:
        for r in pool.imap_unordered(run, cs):
            f.write(json.dumps(r, ensure_ascii=False) + "\n"); f.flush()
            done += 1
            if done % 50 == 0:
                print(done, "/", len(cs), flush=True)
    print("done", out)
