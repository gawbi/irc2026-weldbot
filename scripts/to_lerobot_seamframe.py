"""E77: datasets/raw_multi → LeRobotDataset '용접선 좌표계' 표현. LeRobot 도커에서 실행:
scripts/lerobot_docker.sh env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026 \
    python scripts/to_lerobot_seamframe.py --raw datasets/raw_multi --repo weldbot/weld_multi_seamframe

용접선 좌표계 F: 원점 = 실제 용접 시작점, x = 시작→끝 방향(수평), z = 위, y = z × x.
state(11) = 토치 끝 위치(F, 3) + 토치 축(F, 3) + 진행 시계 + 용접선 중간·끝 xy(F, 4)
action(7) = 목표 토치 끝 위치(F, 3) + 목표 토치 축(F, 3) + 0(그리퍼)
→ 공작물이 어디에 어떤 각도로 놓이든 같은 용접 동작은 같은 숫자. 실행 때는 F → 월드 → IK 로 관절각.
학습 라벨은 참 용접선 기준(평가 때는 스캔 오차를 넣은 용접선으로 F 를 만듦 → 인식 오차가 그대로 반영)."""
import argparse
import glob
import json
import os
import shutil
import sys

sys.path.insert(0, os.getcwd())
import weldbot  # noqa: F401
import mujoco
import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset

from weldbot.scene import build_model

T_REF = 400.0


def seam_frame(points, reverse):
    P = np.asarray(points, float)
    if reverse:
        P = P[::-1]
    s, e = P[0], P[-1]
    x = np.array([e[0] - s[0], e[1] - s[1], 0.0]); x /= np.linalg.norm(x)
    z = np.array([0.0, 0.0, 1.0]); y = np.cross(z, x)
    R = np.column_stack([x, y, z])                      # F → 월드
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1); sc = np.r_[0, np.cumsum(seg)]
    mid = np.array([np.interp(sc[-1] / 2, sc, P[:, k]) for k in range(3)])
    return s, R, mid, e


class FK:
    def __init__(self):
        self.m = build_model(None, save=False, wristcam=False)
        self.d = mujoco.MjData(self.m)
        self.sid = self.m.site("torch_tip").id

    def __call__(self, q6):
        self.d.qpos[:6] = q6
        mujoco.mj_kinematics(self.m, self.d)
        return self.d.site_xpos[self.sid].copy(), self.d.site_xmat[self.sid].reshape(3, 3)[:, 0].copy()


def to_frame(p, a, s, R):
    return R.T @ (p - s), R.T @ a


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default="datasets/raw_multi")
    ap.add_argument("--repo", default="weldbot/weld_multi_seamframe")
    a = ap.parse_args()
    root = os.path.join(os.environ.get("HF_LEROBOT_HOME", "datasets"), a.repo)
    if os.path.exists(root):
        shutil.rmtree(root)
    files = sorted(glob.glob(f"{a.raw}/ep_*.npz"))
    d0 = np.load(files[0]); H, W = d0["front"].shape[1:3]
    names = ["tip_x", "tip_y", "tip_z", "ax_x", "ax_y", "ax_z", "t_norm", "mid_x", "mid_y", "end_x", "end_y"]
    anames = ["tip_x", "tip_y", "tip_z", "ax_x", "ax_y", "ax_z", "gripper"]
    features = {
        "observation.state": {"dtype": "float32", "shape": (len(names),), "names": names},
        "observation.images.front": {"dtype": "image", "shape": (H, W, 3), "names": ["height", "width", "channels"]},
        "observation.images.wrist": {"dtype": "image", "shape": (H, W, 3), "names": ["height", "width", "channels"]},
        "action": {"dtype": "float32", "shape": (7,), "names": anames},
    }
    ds = LeRobotDataset.create(repo_id=a.repo, fps=25, features=features, root=root, robot_type="soarm101_7dof",
                               use_videos=False, image_writer_threads=8)
    fk = FK()
    n, rng_err = 0, []
    for f in files:
        z = np.load(f)
        d = {k: z[k] for k in ("state", "front", "wrist", "action")}
        meta = json.loads(str(z["meta"]))
        s, R, mid, e = seam_frame(z["seam"], meta["reversed"])
        mid_f, end_f = R.T @ (mid - s), R.T @ (e - s)
        for i in range(len(d["state"])):
            tp, ax = to_frame(*fk(d["state"][i][:6]), s, R)
            tpa, axa = to_frame(*fk(d["action"][i][:6]), s, R)
            st = np.concatenate([tp, ax, [i / T_REF], mid_f[:2], end_f[:2]]).astype(np.float32)
            act = np.concatenate([tpa, axa, [0.0]]).astype(np.float32)
            ds.add_frame({"observation.state": st, "observation.images.front": d["front"][i],
                          "observation.images.wrist": d["wrist"][i], "action": act, "task": str(z["task"])})
        ds.save_episode()
        n += len(d["state"])
    ds.finalize()
    print(f"LeRobotDataset {a.repo}: {len(files)} episodes, {n} frames → {root}")
