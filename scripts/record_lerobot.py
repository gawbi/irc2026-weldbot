"""lerobot-record with the SO-102 arms and WeldBot's shared ZMQ cameras.

    .venv/bin/python scripts/record_lerobot.py --task "작업 문장" [--dataset real_corner3_v1]
        [--episodes 30] [--seconds 40] [--reset 5] [extra lerobot-record args ...]

Before LeRobot opens the arms this script
  1. makes sure the camera publisher runs (the ZMQ web page keeps working while recording),
  2. stops WeldBot's own teleop bridge, which would otherwise hold both serial ports,
  3. sets the follower goal to its present pose (moving a gripper resting just outside its
     calibrated range back inside), so enabling torque cannot jump to an old goal,
  4. lerobot-record has no start ramp (the follower jumps straight to the leader), so the
     follower is first walked to the leader pose at 30°/s; beyond --max-diff it refuses.
Keys during recording (this desktop session only): → end episode early, ← re-record, Esc stop.
Datasets go to datasets/<name>; an existing one is resumed. The task text can be replaced later:
    lerobot-edit-dataset --repo_id weldbot/<name> --root datasets/<name> \
        --operation.type modify_tasks --operation.new_task "새 문장"
"""
import argparse
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

CAMERAS = ("{top: {type: weldbot_zmq, role: top, width: 640, height: 480, fps: 30}, "
           "wrist: {type: weldbot_zmq, role: wrist, width: 1280, height: 720, fps: 30}}")


def stop_teleop_bridge():
    pids = subprocess.run(["pgrep", "-f", r"python scripts/teleop_bridge\.py"], capture_output=True, text=True).stdout.split()
    for pid in pids:
        subprocess.run(["kill", "-INT", pid])
    deadline = time.monotonic() + 10
    while pids and time.monotonic() < deadline:
        pids = [p for p in pids if Path(f"/proc/{p}").exists()]
        time.sleep(0.2)
    if pids:
        sys.exit(f"WeldBot 텔레옵(pid {' '.join(pids)})이 10초 안에 끝나지 않음")


ALIGNED_DEG = 4.0  # follower sags ~2° under gravity, so "aligned" cannot be tighter


def ramp_to_leader(follower, leader, start, deg_s=30.0, hz=50, timeout_s=20.0):
    """Walk the follower's arm goal toward the (live) leader pose at deg_s, like teleop_bridge's
    start ramp, so lerobot-record starts without a jump. The gripper is left where it is."""
    joints = [k for k in start if k != "gripper"]
    target = {k: float(start[k]) for k in joints}
    follower.bus.enable_torque()  # goal == present was written just before
    step, deadline = deg_s / hz, time.monotonic() + timeout_s
    print(f"팔로워를 리더 자세로 맞추는 중 ({deg_s:.0f}°/s) — 리더를 잡고 기다리세요", flush=True)
    while True:
        lead = leader.bus.sync_read("Present_Position")
        for k in joints:
            target[k] += max(-step, min(step, lead[k] - target[k]))
        follower.bus.sync_write("Goal_Position", target)
        if max(abs(lead[k] - target[k]) for k in joints) < 0.5:
            time.sleep(0.5)  # let the servos settle on the last goal
            present = follower.bus.sync_read("Present_Position")
            gap = max(abs(lead[k] - present[k]) for k in joints)
            print(f"정렬 완료 (남은 최대 차이 {gap:.1f}°, 중력 처짐 포함)", flush=True)
            return
        if time.monotonic() > deadline:
            sys.exit(f"{timeout_s:.0f}초 안에 정렬되지 않음 — 정렬 중에는 리더를 움직이지 마세요")
        time.sleep(1 / hz)


def add_countdowns(preroll_s):
    """lerobot-record only announces phases by voice. Show a live countdown line in the terminal
    for every recording/reset phase, and run teleop for preroll_s (not recorded) before the first
    episode so the operator gets a start countdown."""
    import lerobot.scripts.lerobot_record as rec
    original = rec.record_loop
    first = [True]

    def show(label, seconds, done):
        end = time.monotonic() + seconds
        while not done.wait(0.2):
            sys.stdout.write(f"\r\033[K{label}  {max(0.0, end - time.monotonic()):4.1f}초")
            sys.stdout.flush()
        sys.stdout.write("\r\033[K")  # clear the line (Korean text is double width)
        sys.stdout.flush()

    def run(label, kwargs):
        done = threading.Event()
        thread = threading.Thread(target=show, args=(label, kwargs["control_time_s"], done), daemon=True)
        thread.start()
        try:
            return original(**kwargs)
        finally:
            done.set()
            thread.join()

    def record_loop(**kwargs):  # lerobot calls it with keyword arguments only
        dataset = kwargs.get("dataset")
        if dataset is not None and first[0] and preroll_s > 0:
            first[0] = False
            run("녹화 시작까지 (텔레옵 동작, 녹화 안 함)", {**kwargs, "dataset": None, "control_time_s": preroll_s})
        if dataset is not None:
            label = f"● 녹화 중 ep {dataset.num_episodes}  [→ 저장 | ← 다시 | Esc 중단]  남은"
        else:
            label = "리셋 — 다음 녹화까지  [← 방금 것 삭제 | Esc 저장 후 중단]"
        return run(label, kwargs)

    rec.record_loop = record_loop


def prepare_arms(ports, max_diff):
    from lerobot_robot_so102 import SO102Follower, SO102FollowerConfig, SO102Leader, SO102LeaderConfig
    from weldbot.teleop_setup import GRIPPER_INSET_TICKS, GRIPPER_RECOVER_TICKS
    follower = SO102Follower(SO102FollowerConfig(port=ports["follower"], id="so102_follower"))
    leader = SO102Leader(SO102LeaderConfig(port=ports["leader"], id="so102_leader"))
    opened = []
    try:
        for device in (follower, leader):
            device.bus.connect()
            opened.append(device)
            if not device.is_calibrated:
                sys.exit(f"{device} 보정이 서보 값과 다름 — 재보정 필요")
        raw = follower.bus.sync_read("Present_Position", normalize=False)
        goal = dict(raw)
        cal = follower.calibration["gripper"]
        position = raw["gripper"]
        if not cal.range_min - GRIPPER_RECOVER_TICKS <= position <= cal.range_max + GRIPPER_RECOVER_TICKS:
            sys.exit(f"팔로워 gripper {position}가 보정 범위 {cal.range_min}~{cal.range_max}에서 너무 멀다 — 재보정 필요")
        if not cal.range_min <= position <= cal.range_max:
            goal["gripper"] = (cal.range_min + GRIPPER_INSET_TICKS if position < cal.range_min
                               else cal.range_max - GRIPPER_INSET_TICKS)
            print(f"팔로워 gripper {position} → {goal['gripper']} (보정 범위 안으로)", flush=True)
        follower.bus.sync_write("Goal_Position", goal, normalize=False)
        if goal["gripper"] != position:
            follower.bus.enable_torque("gripper")
            time.sleep(1.0)
        f = follower.bus.sync_read("Present_Position")
        l = leader.bus.sync_read("Present_Position")
        diff = {k: abs(f[k] - l[k]) for k in f if k != "gripper"}
        worst = max(diff, key=diff.get)
        print("리더-팔로워 관절 차이(°): " + ", ".join(f"{k} {v:.1f}" for k, v in diff.items()), flush=True)
        if not all(math.isfinite(v) for v in diff.values()) or diff[worst] > max_diff:
            sys.exit(f"리더와 팔로워가 {worst}에서 {diff[worst]:.1f}° 차이 (한도 {max_diff}°) — "
                     "리더를 팔로워 자세 쪽으로 옮긴 뒤 다시 실행")
        if diff[worst] > ALIGNED_DEG:
            ramp_to_leader(follower, leader, f)
    finally:
        for device in opened:
            device.bus.port_handler.closePort()  # never drop the arm by disabling torque


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--task", default="corner3 바닥 용접선 레이저 추종", help="매 에피소드에 붙는 작업 문장 (VLA 입력, 나중에 modify_tasks로 일괄 변경 가능)")
    ap.add_argument("--dataset", default="real_corner3_v1", help="datasets/<이름>, repo_id weldbot/<이름>")
    ap.add_argument("--episodes", type=int, default=30)
    ap.add_argument("--seconds", type=float, default=40)
    ap.add_argument("--reset", type=float, default=5, help="에피소드 사이 리셋 시간(s)")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--countdown", type=float, default=3, help="첫 녹화 전 카운트다운(s), 텔레옵은 동작")
    ap.add_argument("--max-diff", type=float, default=90, help="이보다 크게 다르면 시작 정렬도 하지 않음(°)")
    # max_relative_target clips each goal to present±limit. 5 left the gripper stuck (goal stayed
    # 5 % = 23 ticks ahead, too little torque at P16 to move the lever) and the arm lagging up to
    # 90° (11-08 first episode). 30 matches teleop_bridge --run-step: it only rejects glitches;
    # the start jump is covered by --max-diff.
    ap.add_argument("--max-step", type=float, default=30, help="스텝당 팔로워 최대 이동(°/%%), max_relative_target")
    # Off by default: when the Rerun viewer falls behind, rr.log blocks the control loop and the
    # follower stops (11-08 17:17: "Sender has been blocked ... waiting for space in channel").
    # Cameras stay visible on the ZMQ page (http://127.0.0.1:8770) anyway.
    ap.add_argument("--display", action="store_true",
                    help="Rerun 창(카메라·관절 그래프) 켜기 — 뷰어가 밀리면 녹화 루프와 팔로워가 멈출 수 있음")
    a, extra = ap.parse_known_args()

    subprocess.run(["bash", str(ROOT / "scripts/run_camera_publisher.sh")], check=True)
    stop_teleop_bridge()
    from weldbot.hardware import _ports_by_usb_serial
    ports = _ports_by_usb_serial()
    if not ports.get("follower") or not ports.get("leader"):
        sys.exit(f"팔 포트를 찾지 못함: {ports}")
    prepare_arms(ports, a.max_diff)

    # The Rerun viewer binary sits next to this interpreter; a non-activated venv lacks it in PATH.
    os.environ["PATH"] = str(Path(sys.executable).parent) + os.pathsep + os.environ.get("PATH", "")
    os.environ.setdefault("SVT_LOG", "1")  # AV1 encoder: errors only, no per-episode banner
    import lerobot_camera_weldbot_zmq  # noqa: F401  registers camera type "weldbot_zmq"
    from lerobot.scripts.lerobot_record import main as record_main
    root = ROOT / "datasets" / a.dataset
    sys.argv = [
        "lerobot-record",
        "--robot.type=so102_follower", f"--robot.port={ports['follower']}", "--robot.id=so102_follower",
        "--robot.disable_torque_on_disconnect=false", f"--robot.max_relative_target={a.max_step}",
        f"--robot.cameras={CAMERAS}",
        "--teleop.type=so102_leader", f"--teleop.port={ports['leader']}", "--teleop.id=so102_leader",
        f"--dataset.repo_id=weldbot/{a.dataset}", f"--dataset.root={root}",
        f"--dataset.single_task={a.task}", f"--dataset.num_episodes={a.episodes}",
        f"--dataset.episode_time_s={a.seconds}", f"--dataset.reset_time_s={a.reset}",
        f"--dataset.fps={a.fps}", "--dataset.push_to_hub=false",
        # Encode while recording: batch encoding of a 40 s episode takes ~45 s after it,
        # during which the follower does not track the leader (measured 11-08: 20 s → 22 s).
        "--dataset.streaming_encoding=true", "--dataset.encoder_threads=2",
        # JPEG to the viewer: raw 1280x720 frames at 30 fps would be ~80 MB/s.
        *([f"--display_data=true", "--display_compressed_images=true"] if a.display else []),
        *(["--resume=true"] if (root / "meta/info.json").exists() else []),
        *extra,
    ]
    print("datasets:", root, flush=True)
    add_countdowns(a.countdown)
    record_main()


if __name__ == "__main__":
    main()
