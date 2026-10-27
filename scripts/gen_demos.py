"""모방학습용 전문가 시연 생성 (MuJoCo, 호스트).

전문가 = 비전 없이 CAD 정답 용접선 + WeldPlanner + 처짐보상 제어(실기와 동일 저수준 제어).
공작물(T-필릿) 위치·회전을 랜덤화하고, 25 fps 로
  observation.state  : 실제 관절각 7
  observation.images.front / wrist : 128x160 RGB
  action             : 목표 관절각 7 (저수준 제어기에 넣는 값 = 정책 출력)
을 기록 → datasets/raw/ep_XXX.npz. 이후 scripts/to_lerobot.py 가 LeRobotDataset 으로 변환(도커).

python scripts/gen_demos.py --n 60 --workers 6
"""
import argparse
import json
import os
import sys
import time
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401  (GL 백엔드 먼저)
import mujoco
import numpy as np

from weldbot.render import CamRenderer
from weldbot.scene import HOME_Q, build_model, make_workpiece
from weldbot.sim import SimRobot, bead_deviation
from weldbot.weld_planner import DT, WeldParams, WeldPlanner

FPS = 25
STRIDE = int(round(1 / FPS / DT))      # 50 Hz 제어 → 25 fps 기록
H, W = 128, 160
OUT = "datasets/raw"


RANGE = dict(x=(0.255, 0.285), y=0.03, yaw=12.0)


def sample_pose(rng):
    return dict(x0=float(rng.uniform(*RANGE["x"])), y0=float(rng.uniform(-RANGE["y"], RANGE["y"])),
                yaw_deg=float(rng.uniform(-RANGE["yaw"], RANGE["yaw"])))


def episode(args):
    idx, seed, speed = args
    OUT = os.environ.get("GEN_OUT", "datasets/raw")
    if os.path.exists(f"{OUT}/ep_{idx:03d}.npz"):
        return {"idx": idx, "skip": True, "existing": True}
    rng = np.random.default_rng(seed)
    pose = sample_pose(rng)
    wp = make_workpiece("fillet", **pose)
    m = build_model(wp, save=False, tool=os.environ.get("GEN_TOOL", "mock_torch"), wristcam=False)   # 공구별 시연(E61b)
    plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(travel_speed_mm_s=speed))
    if not plan.report["ok"]:
        return {"idx": idx, "skip": True, "pose": pose, "issues": plan.report["issues"]}
    sim = SimRobot(m, HOME_Q)
    cam = CamRenderer(m, W, H)
    states, actions, front, wrist, arc = [], [], [], [], []
    integ = np.zeros(6)
    bead = []
    for k in range(len(plan.t)):
        q_des = plan.q[k]
        if k % STRIDE == 0:
            states.append(sim.q.astype(np.float32))
            # 행동 = 다음 STRIDE 구간 끝의 목표(25 fps 정책이 내는 목표 관절각)
            kk = min(k + STRIDE, len(plan.q) - 1)
            actions.append(np.r_[plan.q[kk], 0.0].astype(np.float32))
            front.append(cam.render(sim.d, "demo_cam"))
            wrist.append(cam.render(sim.d, "wrist_cam"))
            arc.append(bool(plan.arc[kk]))
        q_cmd = q_des + sim.gravity_offset(q_des)
        integ = np.clip(integ + 3.0 * (q_des - sim.q[:6]) * DT, -0.15, 0.15)
        sim.step_cmd(q_cmd + integ)
        if plan.arc[k]:
            p, a = sim.tip()
            bead.append(p + plan.params.standoff_mm / 1000 * a)
    cam.close()
    os.makedirs(OUT, exist_ok=True)
    np.savez_compressed(f"{OUT}/ep_{idx:03d}.npz", state=np.array(states), action=np.array(actions),
                        front=np.array(front, np.uint8), wrist=np.array(wrist, np.uint8), arc=np.array(arc),
                        seam=np.array(wp.seams[0].points, np.float32), pose=json.dumps(pose))
    dev = bead_deviation(np.array(bead), wp.seams[0].points)
    return {"idx": idx, "frames": len(states), "pose": pose, "bead_dev_mm": dev}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=60)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--speed", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=1000)
    ap.add_argument("--out", default=OUT)
    ap.add_argument("--wide", action="store_true", help="배치 범위 확대: x 0.25~0.29, y ±3.5 cm, yaw ±15°")
    ap.add_argument("--tool", default="mock_torch", help="용접봉/토치 프로파일(E61b)")
    a = ap.parse_args()
    os.environ["GEN_TOOL"] = a.tool
    OUT = a.out
    os.environ["GEN_OUT"] = OUT
    if a.wide:
        RANGE.update(x=(0.25, 0.29), y=0.035, yaw=15.0)
    t = time.time()
    jobs = [(i, a.seed + i, a.speed) for i in range(a.n)]
    with Pool(a.workers) as pool:
        res = pool.map(episode, jobs)
    ok = [r for r in res if not r.get("skip")]
    print("skipped(existing):", sum(1 for r in res if r.get("existing")))
    print(f"episodes {len(ok)}/{a.n}, frames {sum(r['frames'] for r in ok)}, {time.time()-t:.0f}s")
    print("expert bead dev mean(mm):", round(float(np.mean([r['bead_dev_mm']['mean'] for r in ok])), 3))
    json.dump(res, open(f"{OUT}/manifest.json", "w"), indent=1, ensure_ascii=False)
