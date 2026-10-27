"""datasets/raw/ep_*.npz → LeRobotDataset (v3) 변환. LeRobot 도커에서 실행:

scripts/lerobot_docker.sh python scripts/to_lerobot.py --repo weldbot/fillet_sim
결과: datasets/weldbot/fillet_sim (HF_LEROBOT_HOME=/workspace/IRC2026/datasets)
"""
import argparse
import glob
import os
import shutil

import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll", "gripper"]
TASK = "Weld the T-joint fillet seam with the torch (push, 45 deg work angle)."

ap = argparse.ArgumentParser()
ap.add_argument("--raw", default="datasets/raw")
ap.add_argument("--repo", default="weldbot/fillet_sim")
ap.add_argument("--videos", action="store_true")
ap.add_argument("--time-feature", action="store_true", help="state 에 진행 시계 t/T_REF 추가(8차원)")
ap.add_argument("--seam-feature", action="store_true", help="state 에 용접선 끝점 (x0,y0,x1,y1) 추가 — 비전 검출값 조건부 정책")
ap.add_argument("--seam-noise-mm", type=float, default=0.8, help="학습용 끝점 잡음(비전 오차 모사)")
ap.add_argument("--tool-map", default="", help="폴더=공구길이(m),… — state 끝에 공구 길이 추가(공구 조건부 정책, E69)")
a = ap.parse_args()

root = os.path.join(os.environ.get("HF_LEROBOT_HOME", "datasets"), a.repo)
if os.path.exists(root):
    shutil.rmtree(root)
files = sorted(f for d in a.raw.split(",") for f in glob.glob(f"{d}/ep_*.npz"))   # 쉼표로 여러 폴더
d0 = np.load(files[0])
H, W = d0["front"].shape[1:3]
img_dtype = "video" if a.videos else "image"
T_REF = 400.0   # 25 fps 기준 대표 에피소드 길이(프레임) — 정책 실행 시에도 같은 값으로 정규화
TOOL_MAP = {k.rstrip("/"): float(v) for k, v in (x.split("=") for x in a.tool_map.split(",") if x)}
STATE_NAMES = JOINTS + (["t_norm"] if a.time_feature else []) + (["seam_x0", "seam_y0", "seam_x1", "seam_y1"] if a.seam_feature else []) \
    + (["tool_len"] if TOOL_MAP else [])
rng = np.random.default_rng(0)
features = {
    "observation.state": {"dtype": "float32", "shape": (len(STATE_NAMES),), "names": STATE_NAMES},
    "observation.images.front": {"dtype": img_dtype, "shape": (H, W, 3), "names": ["height", "width", "channels"]},
    "observation.images.wrist": {"dtype": img_dtype, "shape": (H, W, 3), "names": ["height", "width", "channels"]},
    "action": {"dtype": "float32", "shape": (7,), "names": JOINTS},
}
ds = LeRobotDataset.create(repo_id=a.repo, fps=25, features=features, root=root, robot_type="soarm101_7dof",
                           use_videos=a.videos, image_writer_threads=8)
n_frames = 0
for f in files:
    z = np.load(f)
    # 주의: NpzFile 은 키 접근마다 배열 전체를 다시 압축해제 → 에피소드당 한 번만 읽는다(속도 ~80배)
    d = {k: z[k] for k in ("state", "front", "wrist", "action")}
    if a.seam_feature:
        sp = np.asarray(z["seam"], np.float32)
        sp = sp[np.argsort(sp[:, 1])]                     # y 오름차순(비전 출력과 같은 순서)
        seam_obs = np.array([sp[0, 0], sp[0, 1], sp[-1, 0], sp[-1, 1]], np.float32)
        seam_obs += rng.normal(0, a.seam_noise_mm / 1000, 4).astype(np.float32)   # 에피소드마다 고정 잡음
    for i in range(len(d["state"])):
        st = d["state"][i]
        if a.time_feature:
            st = np.append(st, np.float32(i / T_REF)).astype(np.float32)
        if a.seam_feature:
            st = np.concatenate([st, seam_obs]).astype(np.float32)
        if TOOL_MAP:
            st = np.append(st, np.float32(TOOL_MAP[os.path.dirname(f).rstrip("/")])).astype(np.float32)
        ds.add_frame({"observation.state": st, "observation.images.front": d["front"][i],
                      "observation.images.wrist": d["wrist"][i], "action": d["action"][i], "task": TASK})
    ds.save_episode()
    n_frames += len(d["state"])
ds.finalize()
print(f"LeRobotDataset {a.repo}: {len(files)} episodes, {n_frames} frames → {root}")
