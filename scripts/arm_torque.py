"""Turn the follower's torque off (operator screen :8790 button "토크 해제").

    .venv/bin/python scripts/arm_torque.py --off

Every follower servo (arm joints + gripper) gets Torque_Enable 0 in one bus write. The arm then
sags or falls under gravity — the operator holds it first (the screen asks for that). Nothing moves
the arm here, so the hand interlock is not involved. Torque comes back with "초기 설정"
(scripts/arm_home.py) or a run, both of which enable torque before walking to the start pose.
Teleop (scripts/teleop_bridge.py) is stopped first, like every other script that opens the follower.
"""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--off", action="store_true", required=True, help="토크 끄기")
    ap.parse_args()
    from record_lerobot import stop_teleop_bridge
    from weldbot.hardware import _ports_by_usb_serial
    from lerobot_robot_so102 import SO102Follower, SO102FollowerConfig
    stop_teleop_bridge()
    port = _ports_by_usb_serial().get("follower")
    if not port:
        sys.exit("팔로워 포트를 찾지 못함")
    follower = SO102Follower(SO102FollowerConfig(port=port, id="so102_follower"))
    bus = follower.bus
    bus.connect()
    try:
        bus.disable_torque()
        print("토크 해제됨: 팔을 손으로 움직일 수 있습니다", flush=True)
    finally:
        bus.port_handler.closePort()


if __name__ == "__main__":
    main()
