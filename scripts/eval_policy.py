"""학습된 LeRobot 정책(ACT 등)을 MuJoCo 폐루프로 평가 — 도커에서 실행.

scripts/lerobot_docker.sh env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026 \
    python scripts/eval_policy.py --ckpt outputs/act_weld/checkpoints/last/pretrained_model --n 10

정책 출력(목표 관절각, 25 fps)은 실기와 같은 저수준 제어기(중력 FF + 엔코더 외부 루프)로 들어간다.
지표(전문가와 동일 기준):
  - coverage: 용접선 길이 중 '토치 축 연장점(증착점)이 2 mm 이내로 지나간' 비율
  - lateral_mm: 용접선 근접 구간(아크 ON 간주: 증착점-용접선 < 6 mm, 높이 OK) 증착점의 평균 횡편차
  - collisions: 로봇-공작물/테이블 침투 접촉 프레임 수
"""
import argparse
TOOL = "mock_torch"
import json
import os
import sys
import time

sys.path.insert(0, os.getcwd())
import weldbot  # noqa: F401
import mujoco
import numpy as np
import torch

from weldbot.render import CamRenderer
from weldbot.scene import HOME_Q, build_model, make_workpiece
from weldbot.sim import SimRobot
from weldbot.weld_planner import DT

TASK = "Weld the T-joint fillet seam with the torch (push, 45 deg work angle)."
TIME_FEAT = False   # 정책 state 차원이 8 이면 진행 시계(f/400) 추가 — main 에서 자동 설정
SEAM_FEAT = False   # 12 이면 + 비전(CV) 검출 용접선 끝점 (x0,y0,x1,y1)
TOOL_FEAT = False   # 13 이면 + 공구 길이(m) — 공구 조건부 정책(E69)


def seam_metrics(dep, seam, standoff=0.012):
    seam = np.asarray(seam, float)
    a, b = seam[0], seam[-1]
    L = np.linalg.norm(b - a)
    t_hat = (b - a) / L
    dep = np.asarray(dep, float)
    if len(dep) == 0:
        return {"coverage": 0.0, "lateral_mm": None, "n_arc": 0}
    v = dep - a
    s = v @ t_hat
    lat = np.linalg.norm(v - np.outer(s, t_hat), axis=1)
    arc = (lat < 0.006) & (s > -0.005) & (s < L + 0.005)
    bins = np.zeros(100, bool)
    good = lat < 0.002
    idx = np.clip((s[good & arc] / L * 100).astype(int), 0, 99)
    bins[idx] = True
    return {"coverage": round(float(bins.mean()), 3),
            "lateral_mm": round(float(lat[arc].mean()) * 1000, 2) if arc.any() else None,
            "n_arc": int(arc.sum())}


def run_episode(policy, pre, post, pose, frames, device):
    wp = make_workpiece("fillet", **pose)
    m = build_model(wp, save=False, tool=TOOL, wristcam=False)   # 학습 때와 같은 장면(실물 손목 카메라 몸체 없음), 공구만 바꿈(E61)
    sim = SimRobot(m, HOME_Q)
    cam = CamRenderer(m, 160, 128)
    seam_obs = None
    if SEAM_FEAT:   # 실제 파이프라인: 스캔 자세에서 상단 카메라 → CV 검출(정답 아님)
        from weldbot.render import camera_matrices
        from weldbot.vision import detect_seams
        dsc = mujoco.MjData(m); dsc.qpos[:7] = [1.5, 0.0, 0.8, -1.0, 0, 0, 0]; mujoco.mj_forward(m, dsc)
        rt = CamRenderer(m, 640, 480); img = rt.render(dsc, "top_cam"); rt.close()
        seams, _, _ = detect_seams(img, *camera_matrices(m, dsc, "top_cam", 640, 480))
        sp = np.asarray(seams[0].points, float); sp = sp[np.argsort(sp[:, 1])]
        seam_obs = np.array([sp[0, 0], sp[0, 1], sp[-1, 0], sp[-1, 1]])
    if policy is not None:
        policy.reset()
    integ = np.zeros(6)
    dep, col = [], 0
    robot = set(m.body(n).id for n in ["upper_arm_link", "lower_arm_link", "wrist_flex_link", "wrist_yaw_link",
                                       "gripper_link", "jaw_link"])
    t0 = time.time()
    expert_q = None
    if policy is None:     # 전문가 기준선: 계획기 궤적을 같은 25 fps·같은 저수준 제어로 재생
        from weldbot.weld_planner import WeldParams, WeldPlanner
        expert_q = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(travel_speed_mm_s=10)).q
    for f in range(frames):
        if expert_q is not None:
            q_des = expert_q[min(2 * f + 2, len(expert_q) - 1)]
            for _ in range(2):
                q_cmd = q_des + sim.gravity_offset(q_des)
                integ = np.clip(integ + 3.0 * (q_des - sim.q[:6]) * DT, -0.15, 0.15)
                sim.step_cmd(q_cmd + integ)
            p, a = sim.tip(); dep.append(p + 0.012 * a)
            continue
        obs = {
            "observation.state": torch.tensor(np.concatenate([sim.q, [f / 400.0] if TIME_FEAT else [], seam_obs if SEAM_FEAT else [],
                                                               [TOOL_LEN] if TOOL_FEAT else []]),
                                              dtype=torch.float32)[None],
            "observation.images.front": torch.from_numpy(cam.render(sim.d, "demo_cam")).permute(2, 0, 1)[None].float() / 255,
            "observation.images.wrist": torch.from_numpy(cam.render(sim.d, "wrist_cam")).permute(2, 0, 1)[None].float() / 255,
            "task": [TASK],
        }
        obs = pre(obs)
        with torch.inference_mode():
            act = policy.select_action(obs)
        act = post(act)
        q_des = act[0].detach().cpu().numpy()[:6].astype(float)
        for _ in range(2):           # 25 fps 정책 → 50 Hz 제어
            q_cmd = q_des + sim.gravity_offset(q_des)
            integ = np.clip(integ + 3.0 * (q_des - sim.q[:6]) * DT, -0.15, 0.15)
            sim.step_cmd(q_cmd + integ)
        p, a = sim.tip()
        dep.append(p + 0.012 * a)
        for i in range(sim.d.ncon):
            c = sim.d.contact[i]
            if c.dist < -0.002 and (m.geom_bodyid[c.geom1] in robot or m.geom_bodyid[c.geom2] in robot):
                col += 1
                break
    cam.close()
    met = seam_metrics(dep, wp.seams[0].points)
    met.update(collision_frames=col, wall_s=round(time.time() - t0, 1), pose=pose)
    return met


if __name__ == "__main__":
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", default=None)
    ap.add_argument("--expert", action="store_true", help="정책 대신 계획기(전문가) 기준선 평가")
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--frames", type=int, default=420)
    ap.add_argument("--seed", type=int, default=777)      # 학습 시드(1000~)와 다른 배치
    ap.add_argument("--out", default="experiments/E21_policy_eval.json")
    ap.add_argument("--n-action-steps", type=int, default=0, help=">0 이면 시간적 앙상블 끄고 청크를 n 스텝씩 개루프 실행")
    ap.add_argument("--tool", default="mock_torch", help="용접봉/토치 프로파일(config/tools.json) — 학습 때와 다른 공구로 일반화 시험(E61)")
    a = ap.parse_args()
    globals()["TOOL"] = a.tool
    device = "cuda" if torch.cuda.is_available() else "cpu"
    if a.expert:
        policy = pre = post = None
    else:
        policy = ACTPolicy.from_pretrained(a.ckpt).to(device).eval()
    sd = 7 if a.expert else policy.config.input_features["observation.state"].shape[0]
    TIME_FEAT, SEAM_FEAT, TOOL_FEAT = sd >= 8, sd >= 12, sd == 13
    globals()["TIME_FEAT"], globals()["SEAM_FEAT"], globals()["TOOL_FEAT"] = TIME_FEAT, SEAM_FEAT, TOOL_FEAT
    from weldbot.tools import get_tool
    globals()["TOOL_LEN"] = float(get_tool(a.tool)["length"])
    print("time feature:", TIME_FEAT, "seam feature:", SEAM_FEAT)
    if not a.expert:
        pre, post = make_pre_post_processors(policy.config, pretrained_path=a.ckpt)
    if a.n_action_steps > 0 and not a.expert:
        policy.config.temporal_ensemble_coeff = None
        policy.config.n_action_steps = a.n_action_steps
    rng = np.random.default_rng(a.seed)
    res = []
    for i in range(a.n):
        pose = dict(x0=float(rng.uniform(0.255, 0.285)), y0=float(rng.uniform(-0.03, 0.03)),
                    yaw_deg=float(rng.uniform(-12, 12)))
        r = run_episode(policy, pre, post, pose, a.frames, device)
        res.append(r)
        print(i, json.dumps(r), flush=True)
    cov = [r["coverage"] for r in res]
    lat = [r["lateral_mm"] for r in res if r["lateral_mm"] is not None]
    summ = {"tool": a.tool, "ckpt": a.ckpt or "expert(planner)", "n": a.n, "n_action_steps": a.n_action_steps or "ensemble", "coverage_mean": round(float(np.mean(cov)), 3),
            "success_rate(cov>=0.8)": round(float(np.mean([c >= 0.8 for c in cov])), 2),
            "lateral_mm_mean": round(float(np.mean(lat)), 2) if lat else None,
            "collision_episodes": int(sum(r["collision_frames"] > 0 for r in res))}
    print("SUMMARY", json.dumps(summ))
    json.dump({"summary": summ, "episodes": res}, open(a.out, "w"), indent=1)
