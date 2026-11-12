"""Walk the follower back to the demos' median start pose (GUI button "원래 자리로").

    .venv/bin/python scripts/arm_home.py [--dataset real_tplate_v1] [--deg-s 15]
    .venv/bin/python scripts/arm_home.py --auto-plate     # 판 종류를 YOLO로 보고 그 정책의 시작 자세로 (:8790 "초기 설정")

Same walk as the rollout start (scripts/rollout_lerobot.py ramp_follower_to): goal advanced at
--deg-s in joint space from the present pose, hand interlock checked every step (a hand in the top
camera stops the arm where it is and exits). The gripper goes to open, not to the demos' start value,
so going home never presses the laser button. Torque stays on afterwards.
"""
import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", default="real_tplate_v1")
    ap.add_argument("--deg-s", type=float, default=15.0)
    ap.add_argument("--auto-plate", action="store_true",
                    help="상단 카메라 YOLO 판 판정 → config/weld_policies.json 의 그 판 데이터셋 시작 자세(실행과 같은 판정)")
    a = ap.parse_args()
    if a.auto_plate:
        from weldbot.plate_select import LABELS, choose_plate, load_config
        subprocess.run(["bash", str(ROOT / "scripts/run_camera_publisher.sh")], check=True)
        print("판 판정: 상단 카메라 YOLO …", flush=True)
        cfg = load_config()
        pick = choose_plate(cfg)
        if not pick["plate"]:
            sys.exit(f"판 판정 실패, 팔은 움직이지 않음: {pick['reason']} — 판을 작업대에 놓고 다시 누르세요")
        a.dataset = cfg["plates"][pick["plate"]]["dataset"]
        print(f"판 판정: {LABELS.get(pick['plate'], pick['plate'])} (conf {pick['conf']:.2f}) → 시작 자세 {a.dataset}",
              flush=True)
    from rollout_lerobot import dataset_start_pose, ramp_follower_to
    from record_lerobot import stop_teleop_bridge
    from weldbot.hardware import _ports_by_usb_serial
    from weldbot.hand_interlock import HandInterlock
    stop_teleop_bridge()
    port = _ports_by_usb_serial().get("follower")
    if not port:
        sys.exit("팔로워 포트를 찾지 못함")
    pose, n = dataset_start_pose(ROOT / "datasets" / a.dataset)
    from lerobot_robot_so102 import SO102Follower, SO102FollowerConfig
    from weldbot.hand_interlock import gripper_open
    opened = gripper_open(SO102Follower(SO102FollowerConfig(port=port, id="so102_follower")))
    if opened:  # arm to the start pose, gripper open (never toward the laser button)
        pose["gripper"] = opened[1]
    subprocess.run(["bash", str(ROOT / "scripts/run_hand_guard.sh")], check=True)
    interlock = HandInterlock()
    try:
        interlock.wait_clear(timeout_s=15)
    except RuntimeError as exc:
        sys.exit(f"{exc} — 작업 영역에서 손을 빼고 다시 누르세요")
    try:
        print(f"{a.dataset} 시연 {n}개의 시작 자세로 이동", flush=True)
        ramp_follower_to(port, pose, a.deg_s, interlock=interlock)
    finally:
        interlock.close()
    print("원래 자리 도착", flush=True)


if __name__ == "__main__":
    main()
