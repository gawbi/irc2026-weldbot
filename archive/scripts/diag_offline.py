"""E76 진단: 학습 데이터 프레임에서 정책이 예측한 '다음 행동'과 정답(전문가) 행동의 차이를 토치 끝 위치(mm)로.
오프라인 오차가 작은데 폐루프가 실패하면 → 실행 중 오차 누적(공변량 이동, DAgger 로 해결).
오프라인 오차부터 크면 → 학습 부족·표현 문제(데이터·모델·입력 설계).

scripts/lerobot_docker.sh env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026 \
    python scripts/diag_offline.py --ckpt outputs/vla_act/checkpoints/last/pretrained_model --repo weldbot/weld_multi --n 200
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.getcwd())
import weldbot  # noqa: F401
import mujoco
import numpy as np
import torch

from weldbot.scene import build_model

ap = argparse.ArgumentParser()
ap.add_argument("--ckpt", required=True)
ap.add_argument("--repo", default="weldbot/weld_multi")
ap.add_argument("--n", type=int, default=200)
ap.add_argument("--out", required=True)
a = ap.parse_args()

from lerobot.configs.policies import PreTrainedConfig
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.policies.factory import get_policy_class, make_pre_post_processors

cfg = PreTrainedConfig.from_pretrained(a.ckpt)
policy = get_policy_class(cfg.type).from_pretrained(a.ckpt, config=cfg).to("cuda").eval()
pre, post = make_pre_post_processors(policy.config, pretrained_path=a.ckpt)
ds = LeRobotDataset(a.repo, root=os.path.join(os.environ.get("HF_LEROBOT_HOME", "datasets"), a.repo))
delta = "delta" in a.repo
m = build_model(None, save=False, wristcam=False)
d = mujoco.MjData(m)
sid = m.site("torch_tip").id


def tip(q6):
    d.qpos[:6] = q6; mujoco.mj_kinematics(m, d)
    return d.site_xpos[sid].copy()


rng = np.random.default_rng(0)
idx = rng.choice(len(ds), size=a.n, replace=False)
errs, jerr, arc_errs = [], [], []
for i in idx:
    fr = ds[int(i)]
    obs = {"observation.state": fr["observation.state"][None], "task": [fr["task"]],
           "observation.images.front": fr["observation.images.front"][None],
           "observation.images.wrist": fr["observation.images.wrist"][None]}
    policy.reset()
    with torch.inference_mode():
        act = post(policy.select_action(pre(obs)))[0].float().cpu().numpy()[:6]
    gt = fr["action"].numpy()[:6]
    q = fr["observation.state"].numpy()[:6]
    if "seamframe" in a.repo:                      # 행동이 이미 토치 끝 위치(용접선 좌표계)
        e = np.linalg.norm(act[:3] - gt[:3]) * 1000
        errs.append(e); jerr.append(np.abs(act - gt)); continue
    if delta:
        act, gt = q + act, q + gt
    e = np.linalg.norm(tip(act) - tip(gt)) * 1000
    errs.append(e); jerr.append(np.abs(act - gt))
summ = {"ckpt": a.ckpt, "n": a.n, "tip_err_mm_mean": round(float(np.mean(errs)), 3), "tip_err_mm_p90": round(float(np.percentile(errs, 90)), 3),
        "tip_err_mm_max": round(float(np.max(errs)), 3), "joint_err_deg_mean": np.round(np.rad2deg(np.mean(jerr, axis=0)), 3).tolist()}
print("SUMMARY", json.dumps(summ))
json.dump(summ, open(a.out, "w"), indent=1)
