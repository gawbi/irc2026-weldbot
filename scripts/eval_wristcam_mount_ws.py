"""E62b: 손목 카메라 브래킷을 '작업 영역 전체'로 다시 탐색 — E62(기본 배치 4건)는 전완 충돌을 놓쳤다(E60b: 카메라-전완 충돌 100+건).
표본: E60 에서 통과한 모의 토치 계획 중 공작물·배치가 고르게 섞인 30개(카메라 없이 계획한 관절 궤적).
후보마다: 전 궤적(4 프레임 간격) 카메라 몸체 충돌 수 + 용접 중간 3 프레임의 용접점·앞쪽 가시율·가림.
결과: experiments/E62b_wristcam_mount_ws.json"""
import itertools, json, os, sys
from multiprocessing import Pool
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
sys.path.insert(0, ".")
DIRS = [0, 45, 90, 135, 180, 225, 270, 315]
MOUNT = json.loads(os.environ.get("MOUNT_JSON", "{}"))        # 장착 위치 덮어쓰기(예: 그리퍼 모터 아래 구멍, E62c)
OUT = os.environ.get("MOUNT_OUT", "experiments/E62b_wristcam_mount_ws.json")
UPS = [50, 60, 70, 80, 95]
BACKS = [0, 25]


def sample_cases(n=30, seed=0):
    import numpy as np
    rows = [json.loads(l) for l in open("experiments/E60_robustness.jsonl")]
    ok = [r for r in rows if r["grid"] == "workspace" and r["verified"]]
    rng = np.random.default_rng(seed)
    idx = rng.choice(len(ok), size=min(n, len(ok)), replace=False)
    return [ok[i] for i in idx]


def init():
    global PLANS
    import numpy as np
    import weldbot  # noqa
    from weldbot.scene import build_model, make_workpiece, HOME_Q
    from weldbot.weld_planner import WeldPlanner, WeldParams
    PLANS = []
    for c in sample_cases():
        wp = make_workpiece(c["kind"], x0=c["x0"], y0=c["y0"], yaw_deg=c["yaw"])
        p = WeldPlanner(build_model(wp, save=False, wristcam=False), HOME_Q).plan(wp.seams, WeldParams())
        PLANS.append((c, p.q, np.array([ph == "weld" for ph in p.phase]), p.tip, p.axis))


def evaluate(cfg):
    d_deg, up, back = cfg
    import numpy as np, mujoco
    import weldbot  # noqa
    from weldbot.scene import build_model, make_workpiece, HOME_Q
    from weldbot.weld_planner import WeldPlanner
    from weldbot.wristcam import seam_visibility
    col_plans, col_frames, vis, ahead = 0, 0, [], []
    for c, Q, weld, TIP, AX in PLANS:
        wp = make_workpiece(c["kind"], x0=c["x0"], y0=c["y0"], yaw_deg=c["yaw"])
        m = build_model(wp, save=False, wristcam={**MOUNT, "bracket": {"dir_deg": d_deg, "up_mm": up, "back_mm": back}, "ignore_calibration": True})
        pl = WeldPlanner(m, HOME_Q); d = mujoco.MjData(m)
        hits = sum(any("wrist_cam" in h for h in pl.collisions(Q[k])) for k in range(0, len(Q), 4))
        col_frames += hits; col_plans += hits > 0
        idx = np.where(weld)[0]
        for k in idx[[len(idx) // 4, len(idx) // 2, 3 * len(idx) // 4]]:
            d.qpos[:6] = Q[k]; mujoco.mj_forward(m, d)
            ax = AX[k] / np.linalg.norm(AX[k]); dep = TIP[k] + 0.012 * ax
            vis.append(seam_visibility(m, d, [dep]))
            k2 = min(k + 25, len(TIP) - 1); t = TIP[k2] - TIP[k]; t /= np.linalg.norm(t) + 1e-9
            ahead.append(seam_visibility(m, d, [dep + s * t for s in (0.01, 0.02, 0.03, 0.04)]))
    r = {"dir_deg": d_deg, "up_mm": up, "back_mm": back, "plans": len(PLANS), "collide_plans": col_plans, "collide_frames": col_frames,
         "tip_vis": float(np.mean(vis)), "ahead_vis": float(np.mean(ahead))}
    r["score"] = r["tip_vis"] * 0.5 + r["ahead_vis"] * 0.3 - 0.8 * col_plans / len(PLANS)
    return r


if __name__ == "__main__":
    grid = list(itertools.product(DIRS, UPS, BACKS))
    with Pool(int(sys.argv[1]) if len(sys.argv) > 1 else 12, initializer=init) as pool:
        rows = pool.map(evaluate, grid)
    rows.sort(key=lambda r: -r["score"])
    json.dump(rows, open(OUT, "w"), ensure_ascii=False, indent=1)
    print("충돌 없는 후보:", sum(r["collide_plans"] == 0 for r in rows), "/", len(rows))
    for r in rows[:12]:
        print(f"dir {r['dir_deg']:3d}° up {r['up_mm']:3d} back {r['back_mm']:2d} | 충돌 계획 {r['collide_plans']:2d}/{r['plans']} 프레임 {r['collide_frames']:4d} | 용접점 {r['tip_vis']:.2f} 앞쪽 {r['ahead_vis']:.2f} | {r['score']:.3f}")
    cur = [r for r in rows if r["dir_deg"] == 135 and r["up_mm"] == 80 and r["back_mm"] == 0]
    if cur:
        r = cur[0]; print(f"현재(135°·80): 충돌 계획 {r['collide_plans']}/{r['plans']}, 용접점 {r['tip_vis']:.2f}, 앞쪽 {r['ahead_vis']:.2f}")
