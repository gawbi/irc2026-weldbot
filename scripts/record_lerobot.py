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
Datasets go to datasets/<name>; an existing one is resumed, and --episodes is the dataset total
(only the missing episodes are recorded). Servo reads retry 3 times before giving up. The task text can be replaced later:
    lerobot-edit-dataset --repo_id weldbot/<name> --root datasets/<name> \
        --operation.type modify_tasks --operation.new_task "새 문장"
"""
import argparse
import json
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


def ramp_to_leader(follower, leader, start, deg_s=30.0, hz=50, timeout_s=20.0, interlock=None):
    """Walk the follower's arm goal toward the (live) leader pose at deg_s, like teleop_bridge's
    start ramp, so lerobot-record starts without a jump. The gripper is left where it is."""
    joints = [k for k in start if k != "gripper"]
    target = {k: float(start[k]) for k in joints}
    follower.bus.enable_torque()  # goal == present was written just before
    step, deadline = deg_s / hz, time.monotonic() + timeout_s
    print(f"팔로워를 리더 자세로 맞추는 중 ({deg_s:.0f}°/s) — 리더를 잡고 기다리세요", flush=True)
    while True:
        if interlock and (problem := interlock.problem()):
            follower.bus.sync_write("Goal_Position", follower.bus.sync_read("Present_Position"))
            sys.exit(f"시작 정렬 중 정지(손 감시): {problem}")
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


SEAM_YOLO_RESET = f"http://127.0.0.1:{os.environ.get('WELDBOT_SEAM_YOLO_PORT', '8792')}/api/reset"


def reset_seam_colors():
    """Clear the YOLO view's laser-progress colours (scripts/seam_yolo_view.py, separate process) so each
    episode/reset starts blue again. Fire-and-forget on a thread: the record loop never waits on it,
    and nothing happens if the YOLO view is not running."""
    import urllib.request

    def post():
        try:
            urllib.request.urlopen(urllib.request.Request(SEAM_YOLO_RESET, data=b"", method="POST"), timeout=0.5).close()
        except Exception:
            pass

    threading.Thread(target=post, daemon=True, name="seam-yolo-reset").start()


def add_countdowns(preroll_s, status=None):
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

    def run(label, kwargs, phase="reset", episode=None):
        if status:
            status(phase=phase, episode=episode, seconds=kwargs["control_time_s"])
        if phase in ("recording", "reset"):  # new episode or reset: YOLO "welded" colours start blue again
            reset_seam_colors()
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
            run("녹화 시작까지 (텔레옵 동작, 녹화 안 함)", {**kwargs, "dataset": None, "control_time_s": preroll_s},
                phase="countdown")
        if dataset is not None:
            label = f"● 녹화 중 ep {dataset.num_episodes}  [→ 저장 | ← 다시 | Esc 중단]  남은"
            return run(label, kwargs, phase="recording", episode=dataset.num_episodes)
        label = "리셋 — 다음 녹화까지  [→ 바로 다음 | ← 방금 것 삭제 | Esc 저장 후 중단]"
        return run(label, kwargs)

    rec.record_loop = record_loop


BUS_READ_RETRIES = 3


def retry_bus_reads():
    """lerobot's get_observation/get_action call sync_read with num_retry=0, so one missing status
    packet ends the whole session (11-10 21:42: follower 'There is no status packet!', all 7 servos
    still torque-on at 12 V afterwards, i.e. a transient bus glitch, not a servo reboot).
    A retry costs a few ms; a servo that is really gone still raises after the retries."""
    from lerobot.motors.motors_bus import MotorsBus
    original = MotorsBus.sync_read
    if getattr(original, "_weldbot_retry", False):
        return

    def sync_read(self, data_name, motors=None, *, normalize=True, num_retry=0):
        return original(self, data_name, motors, normalize=normalize,
                        num_retry=max(num_retry, BUS_READ_RETRIES))

    sync_read._weldbot_retry = True
    MotorsBus.sync_read = sync_read


class GuiControl:
    """File-based remote for the web GUI (scripts/lerobot_gui.py): it writes <dir>/command
    (save | redo | stop) and reads <dir>/status.json. In GUI mode the keyboard is NOT listened to."""

    def __init__(self, folder):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.command = self.folder / "command"
        self.command.unlink(missing_ok=True)
        self.state = {"pid": os.getpid(), "phase": "preparing", "episode": None, "seconds": None,
                      "phase_started": time.time(), "saved": None, "target": None, "message": ""}
        self.write()

    def write(self, **changes):
        self.state.update(changes, time=time.time())
        tmp = self.folder / "status.json.tmp"
        tmp.write_text(json.dumps(self.state, ensure_ascii=False))
        tmp.replace(self.folder / "status.json")

    def status(self, phase, episode, seconds):
        self.write(phase=phase, episode=episode, seconds=seconds, phase_started=time.time())

    def install(self):
        """Replace lerobot's keyboard listener: GUI commands set the same event flags."""
        import lerobot.scripts.lerobot_record as rec
        from lerobot.utils.keyboard_input import apply_recording_control
        keys = {"save": "right", "redo": "left", "stop": "esc"}

        def init_keyboard_listener():
            # GUI mode: no global keyboard listener. pynput catches keys typed in ANY window, and on
            # 11-11 12:07 typing elsewhere (→ ← ← ← → Esc within 8 s) ended the session at once.
            listener = None
            events = {"exit_early": False, "rerecord_episode": False, "stop_recording": False}

            def poll():
                while True:
                    try:
                        cmd = self.command.read_text().strip()
                        self.command.unlink()
                    except FileNotFoundError:
                        time.sleep(0.05)
                        continue
                    if cmd in keys:
                        apply_recording_control(keys[cmd], events)
                        self.write(message=f"GUI: {cmd}")

            threading.Thread(target=poll, daemon=True).start()
            return listener, events

        rec.init_keyboard_listener = init_keyboard_listener


def prepare_arms(ports, max_diff, align_deg_s=30.0, interlock=None):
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
            ramp_to_leader(follower, leader, f, deg_s=align_deg_s,
                           timeout_s=max(20.0, diff[worst] / align_deg_s + 10.0), interlock=interlock)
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
    ap.add_argument("--align-deg-s", type=float, default=30.0, help="시작 때 팔로워를 리더 자세로 옮기는 속도(°/s)")
    ap.add_argument("--hand-guard", action="store_true",
                    help="시작 정렬(팔로워가 스스로 움직이는 구간)에 손 감시 인터록 적용: 손이 보이면 그 자리에서 멈추고 종료")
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
    ap.add_argument("--control-dir", type=Path, help="웹 GUI 제어 폴더(command/status.json)")
    ap.add_argument("--seam-marker", action="store_true", help="A: 상단 영상에 용접선 양 끝 표시를 그려서 녹화")
    ap.add_argument("--seam-state", action="store_true", help="B: 용접선 끝점 좌표 4개를 observation.state에 추가")
    a, extra = ap.parse_known_args()
    gui = GuiControl(a.control_dir) if a.control_dir else None

    subprocess.run(["bash", str(ROOT / "scripts/run_camera_publisher.sh")], check=True)
    stop_teleop_bridge()
    from weldbot.hardware import _ports_by_usb_serial
    ports = _ports_by_usb_serial()
    if not ports.get("follower") or not ports.get("leader"):
        sys.exit(f"팔 포트를 찾지 못함: {ports}")
    interlock = None
    if a.hand_guard:
        subprocess.run(["bash", str(ROOT / "scripts/run_hand_guard.sh")], check=True)
        from weldbot.hand_interlock import HandInterlock
        interlock = HandInterlock()
        try:
            interlock.wait_clear(timeout_s=15)
        except RuntimeError as exc:
            sys.exit(f"{exc} — 작업 영역에서 손을 빼고 다시 시작")
        print("손 감시 준비됨: 시작 정렬 중 손이 보이면 멈춤", flush=True)
    try:
        prepare_arms(ports, a.max_diff, a.align_deg_s, interlock)
    finally:
        if interlock:
            interlock.close()

    # The Rerun viewer binary sits next to this interpreter; a non-activated venv lacks it in PATH.
    os.environ["PATH"] = str(Path(sys.executable).parent) + os.pathsep + os.environ.get("PATH", "")
    os.environ.setdefault("SVT_LOG", "1")  # AV1 encoder: errors only, no per-episode banner
    import lerobot_camera_weldbot_zmq  # noqa: F401  registers camera type "weldbot_zmq"
    from lerobot.scripts.lerobot_record import main as record_main
    root = ROOT / "datasets" / a.dataset
    # lerobot-record --resume counts num_episodes as *additional* episodes; --episodes here is the
    # dataset total (11-10: 14 saved + --episodes 32 would have recorded 46).
    have = json.loads((root / "meta/info.json").read_text())["total_episodes"] if (root / "meta/info.json").exists() else 0
    if have == 0 and root.exists():
        # A session that ended before its first save leaves only meta/info.json. Resuming that makes
        # lerobot look for the dataset on the Hub (11-11: 401 for weldbot/real_tplate_v3), so start over.
        aside = root.with_name(f".{root.name}_empty_{time.strftime('%Y%m%d_%H%M%S')}")
        root.rename(aside)
        print(f"빈 데이터셋 폴더(에피소드 0개)를 {aside.name}로 옮기고 새로 만듦", flush=True)
    todo = a.episodes - have
    if todo <= 0:
        sys.exit(f"{a.dataset}에 이미 {have}개 — 목표 {a.episodes}개 달성. 더 찍으려면 --episodes를 늘리세요")
    print(f"저장된 에피소드 {have}개, 이번에 {todo}개 더 녹화 (목표 {a.episodes})", flush=True)
    if gui:
        gui.write(saved=have, target=a.episodes, dataset=a.dataset)
        gui.install()
    retry_bus_reads()
    sys.argv = [
        "lerobot-record",
        "--robot.type=so102_follower", f"--robot.port={ports['follower']}", "--robot.id=so102_follower",
        "--robot.disable_torque_on_disconnect=false", f"--robot.max_relative_target={a.max_step}",
        f"--robot.cameras={CAMERAS}",
        "--teleop.type=so102_leader", f"--teleop.port={ports['leader']}", "--teleop.id=so102_leader",
        f"--dataset.repo_id=weldbot/{a.dataset}", f"--dataset.root={root}",
        f"--dataset.single_task={a.task}", f"--dataset.num_episodes={todo}",
        f"--dataset.episode_time_s={a.seconds}", f"--dataset.reset_time_s={a.reset}",
        f"--dataset.fps={a.fps}", "--dataset.push_to_hub=false",
        # Encode while recording: batch encoding of a 40 s episode takes ~45 s after it,
        # during which the follower does not track the leader (measured 11-08: 20 s → 22 s).
        "--dataset.streaming_encoding=true", "--dataset.encoder_threads=2",
        # JPEG to the viewer: raw 1280x720 frames at 30 fps would be ~80 MB/s.
        *([f"--display_data=true", "--display_compressed_images=true"] if a.display else []),
        *(["--resume=true"] if have > 0 else []),
        *extra,
    ]
    print("datasets:", root, flush=True)
    from weldbot.seam_endpoint import read_sidecar, sidecar as seam_sidecar
    seam_on = a.seam_marker or a.seam_state
    weights = None
    if have > 0:  # a resumed dataset keeps the inputs (and the YOLO weights) it was started with
        sidecar = root / "meta/seam_features.json"
        old = read_sidecar(sidecar) if sidecar.exists() else {"marker": False, "state": False}
        if (old["marker"], old["state"]) != (a.seam_marker, a.seam_state):
            sys.exit(f"{a.dataset}는 끝점 입력 {old}로 녹화됨 — 같은 설정으로 이어서 녹화하거나 새 데이터셋을 쓰세요")
        if seam_on and old.get("detector") != "yolo":  # made before 2026-11-11 with the template matcher
            sys.exit(f"{a.dataset}는 예전 템플릿 끝점으로 녹화됨(YOLO보다 9~19 px 밖) — 새 데이터셋을 쓰세요")
        weights = old.get("weights")
    seam_info = {"marker": a.seam_marker, "state": a.seam_state}
    if seam_on:
        from weldbot.seam_endpoint import install as install_seam
        tracker = install_seam(marker=a.seam_marker, state=a.seam_state, weights=weights)
        seam_info = seam_sidecar(a.seam_marker, a.seam_state, tracker.detector)
        print(f"용접선 끝점 입력: 표시(A) {'켬' if a.seam_marker else '끔'}, 좌표(B) {'켬' if a.seam_state else '끔'}, "
              f"YOLO {tracker.detector.weights}", flush=True)
    add_countdowns(a.countdown, status=gui.status if gui else None)
    try:
        record_main()
    finally:
        if (root / "meta/info.json").exists():
            (root / "meta/seam_features.json").write_text(json.dumps(seam_info))
        if gui:
            info = root / "meta/info.json"
            gui.write(phase="finished", saved=json.loads(info.read_text())["total_episodes"] if info.exists() else have)


if __name__ == "__main__":
    main()
