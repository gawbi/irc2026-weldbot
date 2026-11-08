"""Run a trained LeRobot policy on the real SO-102 follower (lerobot-rollout, base strategy).

    .venv/bin/python scripts/rollout_lerobot.py --policy outputs/hub_models/<dir> [--seconds 40]

THE ARM MOVES ON ITS OWN. Stand by it; Ctrl+C stops the policy and the arm holds its pose
(torque stays on), after which lerobot eases it back to where the run started.

Before the policy starts this script
  1. makes sure the ZMQ camera publisher runs (cameras: same adapter as recording),
  2. stops WeldBot's teleop bridge (it would hold the serial port),
  3. sets the follower goal to its present pose (gripper moved inside its range if needed),
  4. walks the follower at --ramp-deg-s to the dataset's median start pose, so the policy starts
     from the pose it was trained to start from.
"""
import argparse
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))
from record_lerobot import CAMERAS, stop_teleop_bridge  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll", "gripper"]


def dataset_start_pose(root):
    import glob
    import numpy as np
    import pandas as pd
    files = sorted(glob.glob(str(root / "data/*/*.parquet")))
    if not files:
        sys.exit(f"시작 자세를 구할 데이터셋이 없음: {root}")
    data = pd.concat([pd.read_parquet(f, columns=["episode_index", "frame_index", "observation.state"]) for f in files])
    first = np.stack(data[data.frame_index == 0]["observation.state"].values)
    return dict(zip(JOINTS, np.median(first, axis=0).astype(float))), len(first)


def ramp_follower_to(port, pose, deg_s, hz=50, timeout_s=30.0):
    from lerobot_robot_so102 import SO102Follower, SO102FollowerConfig
    from weldbot.teleop_setup import GRIPPER_INSET_TICKS, GRIPPER_RECOVER_TICKS
    follower = SO102Follower(SO102FollowerConfig(port=port, id="so102_follower"))
    bus = follower.bus
    bus.connect()
    try:
        if not follower.is_calibrated:
            sys.exit("팔로워 보정이 서보 값과 다름 — 재보정 필요")
        raw = bus.sync_read("Present_Position", normalize=False)
        goal = dict(raw)
        cal = follower.calibration["gripper"]
        if not cal.range_min - GRIPPER_RECOVER_TICKS <= raw["gripper"] <= cal.range_max + GRIPPER_RECOVER_TICKS:
            sys.exit(f"팔로워 gripper {raw['gripper']}가 보정 범위에서 너무 멀다 — 재보정 필요")
        if not cal.range_min <= raw["gripper"] <= cal.range_max:
            goal["gripper"] = (cal.range_min + GRIPPER_INSET_TICKS if raw["gripper"] < cal.range_min
                               else cal.range_max - GRIPPER_INSET_TICKS)
        bus.sync_write("Goal_Position", goal, normalize=False)
        bus.enable_torque()
        time.sleep(0.5)
        target = {k: float(v) for k, v in bus.sync_read("Present_Position").items()}
        gap = max(abs(pose[k] - target[k]) for k in JOINTS)
        print(f"시작 자세까지 최대 {gap:.1f}° — {deg_s:.0f}°/s로 이동", flush=True)
        step, deadline = deg_s / hz, time.monotonic() + timeout_s
        while max(abs(pose[k] - target[k]) for k in JOINTS) > 0.2:
            for k in JOINTS:
                target[k] += max(-step, min(step, pose[k] - target[k]))
            bus.sync_write("Goal_Position", target)
            if time.monotonic() > deadline:
                sys.exit("시작 자세 이동 시간 초과")
            time.sleep(1 / hz)
        time.sleep(0.5)
        present = bus.sync_read("Present_Position")
        print("시작 자세 도착 (남은 차이 " + ", ".join(f"{k} {abs(pose[k]-present[k]):.1f}" for k in JOINTS) + ")", flush=True)
    finally:
        bus.port_handler.closePort()  # torque stays on: the arm holds the start pose


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--policy", type=Path, required=True, help="pretrained_model 폴더 (config.json, model.safetensors)")
    ap.add_argument("--seconds", type=float, default=40)
    ap.add_argument("--dataset", default="real_corner3_v1", help="시작 자세를 구할 datasets/<이름>")
    ap.add_argument("--task", default="corner3 바닥 용접선 레이저 추종")
    ap.add_argument("--ramp-deg-s", type=float, default=20)
    ap.add_argument("--max-step", type=float, default=30, help="max_relative_target (°/%% per step)")
    a, extra = ap.parse_known_args()
    if not (a.policy / "config.json").exists() or not (a.policy / "model.safetensors").exists():
        sys.exit(f"정책 폴더가 아님: {a.policy}")

    import subprocess
    subprocess.run(["bash", str(ROOT / "scripts/run_camera_publisher.sh")], check=True)
    stop_teleop_bridge()
    from weldbot.hardware import _ports_by_usb_serial
    port = _ports_by_usb_serial().get("follower")
    if not port:
        sys.exit("팔로워 포트를 찾지 못함")
    pose, n = dataset_start_pose(ROOT / "datasets" / a.dataset)
    print(f"데이터셋 {n}개 에피소드의 시작 자세 중앙값: " + ", ".join(f"{k} {v:.1f}" for k, v in pose.items()), flush=True)
    ramp_follower_to(port, pose, a.ramp_deg_s)

    os.environ.setdefault("SVT_LOG", "1")
    os.environ["PATH"] = str(Path(sys.executable).parent) + os.pathsep + os.environ.get("PATH", "")
    import lerobot_camera_weldbot_zmq  # noqa: F401  registers camera type "weldbot_zmq"
    from lerobot.scripts.lerobot_rollout import main as rollout_main
    sys.argv = [
        "lerobot-rollout", "--strategy.type=base", f"--policy.path={a.policy}",
        "--robot.type=so102_follower", f"--robot.port={port}", "--robot.id=so102_follower",
        "--robot.disable_torque_on_disconnect=false", f"--robot.max_relative_target={a.max_step}",
        f"--robot.cameras={CAMERAS}", f"--task={a.task}", f"--duration={a.seconds}", "--fps=30",
        *extra,
    ]
    print(f"정책 실행 {a.seconds:.0f}초 — Ctrl+C로 정지", flush=True)
    rollout_main()


if __name__ == "__main__":
    main()
