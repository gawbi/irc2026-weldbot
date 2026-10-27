"""DAgger 데이터 수집(E53): 학습된 ACT 정책이 실제로 방문한 상태에 전문가(계획기) 정답 행동을 단다.

ACT v1~v4 의 실패 = 학습 궤적에서 조금만 벗어나면 복구 못 함(공변량 이동). DAgger(Ross et al., 2011):
  정책(확률 1-β)과 전문가(β)를 섞어 실행 → 방문 상태 s_t 에서 전문가 행동 a*_t = plan.q[2f+2] 를 기록 → 기존 시연과 합쳐 재학습.
진행 시계가 관측에 있으므로 시각 색인 전문가가 곧 '그 시각에 있어야 할 목표'(복구 행동) 이다.
출력은 gen_demos 와 같은 npz → scripts/to_lerobot.py 로 기존 데이터와 함께 변환.

scripts/lerobot_docker.sh env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026 \
  python scripts/dagger_collect.py --ckpt outputs/act_weld_v3/checkpoints/015000/pretrained_model --n 60
"""
import argparse, json, os, sys
import numpy as np
sys.path.insert(0, os.getcwd())
import weldbot  # noqa: F401
import mujoco
import torch
from weldbot.render import CamRenderer, camera_matrices
from weldbot.scene import HOME_Q, build_model, make_workpiece
from weldbot.sim import SimRobot
from weldbot.vision import detect_seams
from weldbot.weld_planner import DT, WeldParams, WeldPlanner

TASK = "Weld the T-joint fillet seam with the torch (push, 45 deg work angle)."

ap = argparse.ArgumentParser()
ap.add_argument("--ckpt", required=True)
ap.add_argument("--n", type=int, default=60)
ap.add_argument("--seed", type=int, default=5000)
ap.add_argument("--beta", type=float, default=0.3, help="전문가 행동을 실행할 확률(나머지는 정책)")
ap.add_argument("--frames", type=int, default=420)
ap.add_argument("--out", default="datasets/raw_dagger")
ap.add_argument("--tool", default="mock_torch")
a = ap.parse_args()

from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_pre_post_processors
device = "cuda" if torch.cuda.is_available() else "cpu"
policy = ACTPolicy.from_pretrained(a.ckpt).to(device).eval()
pre, post = make_pre_post_processors(policy.config, pretrained_path=a.ckpt)
sd = policy.config.input_features["observation.state"].shape[0]
TIME_FEAT, SEAM_FEAT = sd >= 8, sd == 12
os.makedirs(a.out, exist_ok=True)
rng = np.random.default_rng(a.seed)
stats = []
for i in range(a.n):
    pose = dict(x0=float(rng.uniform(0.255, 0.285)), y0=float(rng.uniform(-0.03, 0.03)), yaw_deg=float(rng.uniform(-12, 12)))
    wp = make_workpiece("fillet", **pose)
    m = build_model(wp, save=False, tool=a.tool, wristcam=False)     # 공구별 DAgger(E61b)
    plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams(travel_speed_mm_s=10))
    expert_q = plan.q
    sim = SimRobot(m, HOME_Q)
    cam = CamRenderer(m, 160, 128)
    seam_obs = None
    if SEAM_FEAT:
        dsc = mujoco.MjData(m); dsc.qpos[:7] = [1.5, 0.0, 0.8, -1.0, 0, 0, 0]; mujoco.mj_forward(m, dsc)
        rt = CamRenderer(m, 640, 480); img = rt.render(dsc, "top_cam"); rt.close()
        seams, _, _ = detect_seams(img, *camera_matrices(m, dsc, "top_cam", 640, 480))
        sp = np.asarray(seams[0].points, float); sp = sp[np.argsort(sp[:, 1])]
        seam_obs = np.array([sp[0, 0], sp[0, 1], sp[-1, 0], sp[-1, 1]])
    policy.reset()
    integ = np.zeros(6)
    S, A, F, W, ARC = [], [], [], [], []
    n_exp = 0
    frames = min(a.frames, len(expert_q) // 2 + 10)
    for f in range(frames):
        front = cam.render(sim.d, "demo_cam"); wrist = cam.render(sim.d, "wrist_cam")
        kk = min(2 * f + 2, len(expert_q) - 1)
        a_star = expert_q[kk]
        S.append(sim.q.astype(np.float32)); A.append(np.r_[a_star, 0.0].astype(np.float32))
        F.append(front); W.append(wrist); ARC.append(bool(plan.arc[kk]))
        obs = {"observation.state": torch.tensor(np.concatenate([sim.q, [f / 400.0] if TIME_FEAT else [], seam_obs if SEAM_FEAT else []]),
                                                 dtype=torch.float32)[None],
               "observation.images.front": torch.from_numpy(front).permute(2, 0, 1)[None].float() / 255,
               "observation.images.wrist": torch.from_numpy(wrist).permute(2, 0, 1)[None].float() / 255,
               "task": [TASK]}
        with torch.inference_mode():
            act = post(policy.select_action(pre(obs)))
        q_pol = act[0].detach().cpu().numpy()[:6].astype(float)
        use_exp = rng.random() < a.beta
        n_exp += use_exp
        q_des = a_star if use_exp else q_pol
        for _ in range(2):
            q_cmd = q_des + sim.gravity_offset(q_des)
            integ = np.clip(integ + 3.0 * (q_des - sim.q[:6]) * DT, -0.15, 0.15)
            sim.step_cmd(q_cmd + integ)
    cam.close()
    idx = int(os.environ.get("DAGGER_IDX0", "500")) + i
    np.savez_compressed(f"{a.out}/ep_{idx:03d}.npz", state=np.array(S), action=np.array(A), front=np.array(F, np.uint8),
                        wrist=np.array(W, np.uint8), arc=np.array(ARC), seam=np.array(wp.seams[0].points, np.float32),
                        pose=json.dumps(pose))
    dev = float(np.mean(np.abs(np.array(S)[:, :6] - np.array(A)[:, :6])))
    stats.append({"ep": idx, "frames": len(S), "expert_frac": round(n_exp / len(S), 2), "mean_abs_gap_rad": round(dev, 4), "pose": pose})
    print(json.dumps(stats[-1]), flush=True)
json.dump(stats, open(os.environ.get("DAGGER_STATS", "experiments/E53_dagger_collect.json"), "w"), indent=1)
