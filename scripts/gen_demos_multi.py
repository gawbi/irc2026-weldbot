"""E76: VLA 학습용 다중 작업·다중 위치 전문가 시연 (MuJoCo, 호스트).

작업 = 이음 4종(T-필릿·겹치기·맞대기·원형 보스) × 비드 2종(직선·지그재그 위빙) = 8. 언어 지시가 작업마다 다르고,
위빙 여부는 영상만으로는 알 수 없어 '언어로만' 구분된다(언어 조건부 정책 시험).
위치 = 작업 영역 전체(x 0.22~0.34 m, y ±0.08 m, 회전 ±30°, 원형은 회전 없음)에서 무작위 — 단, 일반화 시험용으로
한 구석(HOLDOUT: x ≥ 0.31 이고 y ≥ 0.04)은 학습에서 뺀다.

기록(25 fps): observation.state = 관절 7, 진행 시계, 용접선 시작·중간·끝 xy(6) / images front·wrist 128x160 /
action = 목표 관절각 7 / task 문자열. 전문가 = 계획기(plan_with_fallback) + 실기와 같은 저수준 제어(중력 FF + 적분).

python scripts/gen_demos_multi.py --per-task 60 --workers 8 --out datasets/raw_multi

E79 다양화: --dart SIGMA(rad) = 실행 목표 관절각에 느린 잡음(에피소드마다 0~SIGMA 배율)을 더해 실제로 궤적에서 벗어나게 하고,
라벨은 계획 궤적 그대로(DART, Laskey 2017) → 벗어났다 돌아오는 장면. --rand K = 조명·판 색·카메라 무작위화(weldbot/domain_rand).
python scripts/gen_demos_multi.py --dart 0.01 --rand 1 --seed 40000 --out datasets/raw_multi_dr
"""
import argparse
import json
import os
import sys
import time
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401  (GL 백엔드 먼저)
import numpy as np

from weldbot.domain_rand import OUNoise, randomize
from weldbot.render import CamRenderer
from weldbot.scene import HOME_Q, build_model, make_workpiece
from weldbot.sim import SimRobot, bead_deviation
from weldbot.weld_planner import DT, WeldParams, WeldPlanner, plan_with_fallback

FPS = 25
STRIDE = int(round(1 / FPS / DT))
H, W = 128, 160
KINDS = ["fillet", "lap", "butt", "circle"]
WEAVES = ["none", "zigzag"]
NAME = {"fillet": "T-joint fillet seam", "lap": "lap joint seam", "butt": "butt joint seam",
        "circle": "fillet seam around the circular boss"}
BEAD = {"none": "with a straight stringer bead", "zigzag": "with a zigzag weave"}
X, Y, YAW = (0.22, 0.34), 0.08, 30.0
DART, RAND = 0.0, 0.0                                    # __main__ 에서 설정(fork 로 작업자에 상속)


def task_text(kind, weave):
    return f"Weld the {NAME[kind]} {BEAD[weave]}."


def in_holdout(x0, y0):
    return x0 >= 0.31 and y0 >= 0.04


def sample_pose(rng, kind, holdout=False):
    while True:
        x0 = float(rng.uniform(*X)); y0 = float(rng.uniform(-Y, Y))
        if in_holdout(x0, y0) == holdout:
            yaw = 0.0 if kind == "circle" else float(rng.uniform(-YAW, YAW))
            return dict(x0=x0, y0=y0, yaw_deg=yaw)


def seam_obs(points, reverse):
    """용접선 시작·중간·끝 xy(실제 용접 진행 방향 기준) — 비전/스캔이 주는 값과 같은 형식."""
    P = np.asarray(points, float)
    if reverse:
        P = P[::-1]
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1); s = np.r_[0, np.cumsum(seg)]
    mid = np.array([np.interp(s[-1] / 2, s, P[:, k]) for k in range(3)])
    return np.array([P[0, 0], P[0, 1], mid[0], mid[1], P[-1, 0], P[-1, 1]], np.float32)


def episode(job):
    idx, seed, kind, weave, holdout, out = job
    path = f"{out}/ep_{idx:04d}.npz"
    if os.path.exists(path):
        return {"idx": idx, "skip": True, "existing": True}
    rng = np.random.default_rng(seed)
    for _ in range(6):                                   # 도달 불가 배치는 다시 뽑음(전문가가 풀 수 있는 배치만)
        pose = sample_pose(rng, kind, holdout)
        wp = make_workpiece(kind, **pose)
        m = build_model(wp, save=False, wristcam=False)
        plan = plan_with_fallback(WeldPlanner(m, HOME_Q), wp.seams, WeldParams(travel_speed_mm_s=10.0, weave=weave))
        if plan.report["ok"]:
            break
    else:
        return {"idx": idx, "skip": True, "kind": kind, "weave": weave}
    rinfo = randomize(m, wp, rng, RAND) if RAND > 0 else {}
    sig = float(rng.uniform(0, DART)) if DART > 0 else 0.0
    ou = OUNoise(rng, sig)
    sim = SimRobot(m, HOME_Q)
    cam = CamRenderer(m, W, H)
    states, actions, front, wrist, arc = [], [], [], [], []
    integ = np.zeros(6)
    bead = []
    for k in range(len(plan.t)):
        q_des = plan.q[k] + ou.step(DT)                  # 실행 목표만 흔듦(라벨 = plan.q 그대로)
        if k % STRIDE == 0:
            states.append(sim.q.astype(np.float32))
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
    np.savez_compressed(path, state=np.array(states), action=np.array(actions), front=np.array(front, np.uint8),
                        wrist=np.array(wrist, np.uint8), arc=np.array(arc), seam=np.array(wp.seams[0].points, np.float32),
                        seam_obs=seam_obs(wp.seams[0].points, plan.params.reverse), task=task_text(kind, weave),
                        meta=json.dumps({"pose": pose, "kind": kind, "weave": weave, "holdout": holdout,
                                         "reversed": bool(plan.params.reverse),
                                         "dart_sigma": sig, "rand": rinfo}))
    dev = bead_deviation(np.array(bead), wp.seams[0].points)
    return {"idx": idx, "frames": len(states), "pose": pose, "kind": kind, "weave": weave, "bead_dev_mm": dev, "dart_sigma": sig}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--per-task", type=int, default=60)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--seed", type=int, default=20000)
    ap.add_argument("--out", default="datasets/raw_multi")
    ap.add_argument("--dart", type=float, default=0.0, help="실행 잡음 최대 표준편차(rad)")
    ap.add_argument("--rand", type=float, default=0.0, help="화면 무작위화 세기(0=끔, 1=기본)")
    a = ap.parse_args()
    DART, RAND = a.dart, a.rand
    os.makedirs(a.out, exist_ok=True)
    jobs, i = [], 0
    for kind in KINDS:
        for weave in WEAVES:
            for _ in range(a.per_task):
                jobs.append((i, a.seed + i, kind, weave, False, a.out)); i += 1
    t = time.time()
    with Pool(a.workers) as pool:
        res = pool.map(episode, jobs, chunksize=1)
    ok = [r for r in res if not r.get("skip")]
    print(f"episodes {len(ok)}/{len(jobs)}, frames {sum(r['frames'] for r in ok)}, {time.time()-t:.0f}s")
    for kind in KINDS:
        for weave in WEAVES:
            rr = [r for r in ok if r["kind"] == kind and r["weave"] == weave]
            if rr:
                print(f"  {kind:6s} {weave:6s} n={len(rr)} frames/ep={np.mean([r['frames'] for r in rr]):.0f} "
                      f"bead dev {np.mean([r['bead_dev_mm']['mean'] for r in rr]):.2f} mm")
    json.dump(res, open(f"{a.out}/manifest.json", "w"), indent=1, ensure_ascii=False)
