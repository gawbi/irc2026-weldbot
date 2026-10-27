"""E76: datasets/raw_multi/ep_*.npz → LeRobotDataset (다중 작업, 언어 지시). LeRobot 도커에서 실행:
scripts/lerobot_docker.sh python scripts/to_lerobot_multi.py --raw datasets/raw_multi --repo weldbot/weld_multi
state(14) = 관절 7 + 진행 시계 t/400 + 용접선 시작·중간·끝 xy(6, 에피소드마다 고정 잡음 0.8 mm = 스캔 오차 모사).
task = 에피소드의 언어 지시(이음 종류 × 직선/지그재그)."""
import argparse
import glob
import os
import shutil

import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll", "gripper"]
SEAM = ["seam_sx", "seam_sy", "seam_mx", "seam_my", "seam_ex", "seam_ey"]
T_REF = 400.0

ap = argparse.ArgumentParser()
ap.add_argument("--raw", default="datasets/raw_multi")
ap.add_argument("--repo", default="weldbot/weld_multi")
ap.add_argument("--seam-noise-mm", type=float, default=0.8)
ap.add_argument("--delta", action="store_true", help="행동 = 목표 관절각 − 현재 관절각(델타). 넓은 작업 영역에서 출력 범위를 줄여 정밀도↑(E76b)")
a = ap.parse_args()
root = os.path.join(os.environ.get("HF_LEROBOT_HOME", "datasets"), a.repo)
if os.path.exists(root):
    shutil.rmtree(root)
files = sorted(glob.glob(f"{a.raw}/ep_*.npz"))
d0 = np.load(files[0]); H, W = d0["front"].shape[1:3]
names = JOINTS + ["t_norm"] + SEAM
features = {
    "observation.state": {"dtype": "float32", "shape": (len(names),), "names": names},
    "observation.images.front": {"dtype": "image", "shape": (H, W, 3), "names": ["height", "width", "channels"]},
    "observation.images.wrist": {"dtype": "image", "shape": (H, W, 3), "names": ["height", "width", "channels"]},
    "action": {"dtype": "float32", "shape": (7,), "names": JOINTS},
}
ds = LeRobotDataset.create(repo_id=a.repo, fps=25, features=features, root=root, robot_type="soarm101_7dof",
                           use_videos=False, image_writer_threads=8)
rng = np.random.default_rng(0)
n = 0
for f in files:
    z = np.load(f)
    d = {k: z[k] for k in ("state", "front", "wrist", "action", "seam_obs")}
    task = str(z["task"])
    so = d["seam_obs"] + rng.normal(0, a.seam_noise_mm / 1000, 6).astype(np.float32)
    for i in range(len(d["state"])):
        st = np.concatenate([d["state"][i], [i / T_REF], so]).astype(np.float32)
        act = d["action"][i] - d["state"][i] if a.delta else d["action"][i]
        ds.add_frame({"observation.state": st, "observation.images.front": d["front"][i],
                      "observation.images.wrist": d["wrist"][i], "action": act.astype(np.float32), "task": task})
    ds.save_episode()
    n += len(d["state"])
ds.finalize()
print(f"LeRobotDataset {a.repo}: {len(files)} episodes, {n} frames → {root}")
