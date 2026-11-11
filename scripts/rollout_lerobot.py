"""Run a trained LeRobot policy on the real SO-102 follower (lerobot-rollout, base strategy).

    .venv/bin/python scripts/rollout_lerobot.py --policy outputs/hub_models/<dir> [--seconds 40]

THE ARM MOVES ON ITS OWN. Stand by it; Ctrl+C stops the policy and the arm holds its pose
(torque stays on), after which it walks back to where the run started.

Hand interlock (default on, --no-hand-guard turns it off): scripts/hand_guard.py watches the top
camera; a hand there (or a blind/silent guard) stops the arm at once and walks it home, pausing
while the hand is still visible (weldbot/hand_interlock.py). Software interlock only — keep the
power switch in reach.

Before the policy starts this script
  1. makes sure the ZMQ camera publisher runs (cameras: same adapter as recording),
  2. stops WeldBot's teleop bridge (it would hold the serial port),
  3. sets the follower goal to its present pose (gripper moved inside its range if needed),
  4. walks the follower at --ramp-deg-s to the dataset's median start pose, so the policy starts
     from the pose it was trained to start from,
  5. starts the hand guard and refuses to run unless it sees the camera and no hand for 1 s.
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


def ramp_follower_to(port, pose, deg_s, hz=50, timeout_s=30.0, interlock=None, max_gap=None):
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
        if max_gap is not None and gap > max_gap:
            sys.exit(f"팔로워가 시작 자세에서 {gap:.1f}° 떨어져 있음 (한도 {max_gap:.0f}°) — "
                     "GUI의 '멀어도 천천히 맞춘 뒤 시작'을 켜거나 팔로워를 가까이 옮긴 뒤 다시 실행")
        timeout_s = max(timeout_s, gap / deg_s + 10.0)
        print(f"시작 자세까지 최대 {gap:.1f}° — {deg_s:.0f}°/s로 이동", flush=True)
        step, deadline = deg_s / hz, time.monotonic() + timeout_s
        while max(abs(pose[k] - target[k]) for k in JOINTS) > 0.2:
            if interlock and (problem := interlock.problem()):
                bus.sync_write("Goal_Position", bus.sync_read("Present_Position", normalize=False), normalize=False)
                sys.exit(f"시작 자세 이동 중 정지: {problem}")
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


def policy_seam_inputs(policy_dir):
    """Which seam inputs (A marker / B state) and detector the policy was trained with: the training dataset's
    meta/seam_features.json if it is here (no 'detector' key = template, datasets before 2026-11-11),
    else an 11-dim state means B (and marker unknown -> off, template)."""
    import json
    from weldbot.seam_endpoint import read_sidecar
    policy_dir = Path(policy_dir)
    try:
        ds = json.loads((policy_dir / "train_config.json").read_text())["dataset"]
        name = Path(ds.get("root") or ds["repo_id"]).name
        sidecar = ROOT / "datasets" / name / "meta/seam_features.json"
        if sidecar.exists():
            return read_sidecar(sidecar)
    except (OSError, ValueError, KeyError, TypeError):
        pass
    try:
        cfg = json.loads((policy_dir / "config.json").read_text())
        dim = cfg["input_features"]["observation.state"]["shape"][0]
        return {"marker": False, "state": dim == 11, "detector": "template"}
    except (OSError, ValueError, KeyError):
        return {"marker": False, "state": False, "detector": "template"}


def install_rate_limit(start_s=3.0, start_deg=1.0, run_deg=4.0, gripper_pct=10.0, fps=30):
    """Limit how fast the commanded goal may move, measured from the goal sent last step (not from the
    present position): first start_s at start_deg per step, then run_deg per step; gripper at
    gripper_pct per step. The first goal starts from the present pose.
    Why (11-11): the earlier soft start clipped goal to present ± 1°. 1° is inside what the servos
    (P 16) respond to, so the arm did not move at all for 3 s while the policy asked for elbow 47°
    from 99°; at 3 s the limit opened to 30°/step and the elbow jumped 38° in 0.3 s (7°/step) in
    all five 14:19-14:28 runs. Limiting the command rate instead never lets a backlog build up.
    Demo motions stay within ~3-4°/step at 30 fps, so run_deg=4 (120°/s) does not slow them."""
    from lerobot_robot_so102 import SO102Follower
    send, steps, state = SO102Follower.send_action, round(start_s * fps), {"n": 0, "last": None}

    def send_action(robot, action):
        if state["last"] is None:
            present = robot.bus.sync_read("Present_Position")
            state["last"] = {f"{k}.pos": float(v) for k, v in present.items()}
        limit = start_deg if state["n"] < steps else run_deg
        out = dict(action)
        for key, goal in action.items():
            if key in state["last"]:
                step = gripper_pct if key == "gripper.pos" else limit
                prev = state["last"][key]
                out[key] = prev + max(-step, min(step, float(goal) - prev))
        state["n"] += 1
        state["last"] = {k: float(v) for k, v in out.items() if k in state["last"]}
        return send(robot, out)

    SO102Follower.send_action = send_action


def install_weave(amp_deg, hz, joint="wrist_flex", laser_closed=17.0, ramp_s=0.5):
    """Add a sine weave on one joint while the policy keeps the laser on (commanded gripper below
    laser_closed %), on top of whatever the policy (ACT or a VLA) sends. Policy-agnostic: it acts
    on the action dict right before SO102Follower.send_action. The weave fades in/out over ramp_s
    so switching the laser on or off never steps the joint; its phase runs continuously.
    Why (11-11): demos follow the seam in a straight line; the weave is a separate pattern, like
    an industrial weld controller's weave on top of the path, so amplitude and frequency are exact."""
    import math
    from lerobot_robot_so102 import SO102Follower
    send, key, state = SO102Follower.send_action, f"{joint}.pos", {"t0": None, "gain": 0.0, "last": None}

    def send_action(robot, action):
        now = time.monotonic()
        state["t0"] = state["t0"] or now
        dt = 0.0 if state["last"] is None else now - state["last"]
        state["last"] = now
        on = float(action.get("gripper.pos", 100.0)) < laser_closed
        step = dt / ramp_s if ramp_s > 0 else 1.0
        state["gain"] = min(1.0, state["gain"] + step) if on else max(0.0, state["gain"] - step)
        if state["gain"] > 0 and key in action:
            action = dict(action)
            action[key] = float(action[key]) + state["gain"] * amp_deg * math.sin(2 * math.pi * hz * (now - state["t0"]))
        return send(robot, action)

    SO102Follower.send_action = send_action


class Trace:
    """Log what the policy saw and commanded (11-11: the policy sometimes jumped to the end pose and
    nothing was recorded). <dir>/trace.jsonl has one line per control step (state, action sent);
    top/wrist JPEGs every `every` steps (3 Hz at 30 fps). Written on a background thread."""

    def __init__(self, folder, every=10):
        import queue
        self.folder = Path(folder)
        (self.folder / "images").mkdir(parents=True, exist_ok=True)
        self.queue, self.every, self.n, self.t0 = queue.Queue(maxsize=600), every, 0, None
        self.last_obs = None
        self.file = open(self.folder / "trace.jsonl", "w", encoding="utf-8")
        import threading
        threading.Thread(target=self._writer, daemon=True).start()

    def _writer(self):
        import json
        import cv2
        while True:
            item = self.queue.get()
            if item is None:
                break
            kind, payload = item
            if kind == "line":
                self.file.write(json.dumps(payload) + "\n")
                self.file.flush()
            else:
                name, image = payload
                cv2.imwrite(str(self.folder / "images" / name), image[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 85])

    def put(self, item):
        try:
            self.queue.put_nowait(item)
        except Exception:
            pass  # never slow the control loop down

    def install(self):
        from lerobot_robot_so102 import SO102Follower
        trace, get_obs, send = self, SO102Follower.get_observation, SO102Follower.send_action

        def get_observation(robot):
            obs = get_obs(robot)
            trace.last_obs = obs
            return obs

        def send_action(robot, action):
            sent = send(robot, action)
            now = time.monotonic()
            trace.t0 = trace.t0 or now
            obs = trace.last_obs or {}
            line = {"step": trace.n, "t": round(now - trace.t0, 4),
                    "state": [round(float(obs.get(f"{k}.pos", float("nan"))), 3) for k in JOINTS],
                    "action": [round(float(action.get(f"{k}.pos", float("nan"))), 3) for k in JOINTS],
                    "sent": [round(float(sent.get(f"{k}.pos", float("nan"))), 3) for k in JOINTS]}
            trace.put(("line", line))
            if trace.n % trace.every == 0:
                for role in ("top", "wrist"):
                    if role in obs:
                        trace.put(("image", (f"{trace.n:05d}_{role}.jpg", obs[role])))
            trace.n += 1
            return sent

        SO102Follower.get_observation = get_observation
        SO102Follower.send_action = send_action

    def close(self, **summary):
        import json
        self.put(None)
        time.sleep(0.5)
        self.file.close()
        (self.folder / "summary.json").write_text(json.dumps({**summary, "steps": self.n}, ensure_ascii=False, indent=1))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--policy", type=Path, required=True, help="pretrained_model 폴더 (config.json, model.safetensors)")
    ap.add_argument("--seconds", type=float, default=40)
    ap.add_argument("--dataset", default="real_corner3_v1", help="시작 자세를 구할 datasets/<이름>")
    ap.add_argument("--task", default="corner3 바닥 용접선 레이저 추종")
    ap.add_argument("--ramp-deg-s", type=float, default=20)
    ap.add_argument("--max-start-gap", type=float, default=None,
                    help="시작 자세와 이보다 더 떨어져 있으면 움직이지 않고 종료(°, 기본 제한 없음)")
    ap.add_argument("--max-step", type=float, default=30, help="max_relative_target (°/%% per step)")
    ap.add_argument("--no-hand-guard", action="store_true", help="손 감시 인터록 끄기(권장하지 않음)")
    ap.add_argument("--soft-start-s", type=float, default=3.0, help="정책 시작 후 이 시간 동안 느린 명령 속도")
    ap.add_argument("--soft-start-deg", type=float, default=1.0, help="부드러운 시작 중 명령 변화 상한(°/step)")
    ap.add_argument("--max-deg-step", type=float, default=4.0,
                    help="그 뒤 명령 변화 상한(°/step, 30 fps에서 4 = 120°/s). 0이면 속도 제한 끔")
    ap.add_argument("--approach", action="store_true",
                    help="C: 상단 카메라로 용접선 시작 끝점을 찾아 시연 경로로 접근, 레이저 켜고 점 보정 뒤 정책 시작")
    ap.add_argument("--no-dot-servo", action="store_true", help="--approach에서 레이저 점 보정 생략")
    ap.add_argument("--seam-marker", choices=["auto", "on", "off"], default="auto", help="A: 영상에 끝점 표시")
    ap.add_argument("--seam-state", choices=["auto", "on", "off"], default="auto", help="B: 끝점 좌표를 state에 추가")
    ap.add_argument("--seam-detector", choices=["auto", "yolo", "template"], default="auto",
                    help="A/B 끝점 검출기. auto: 학습 데이터셋의 meta/seam_features.json 그대로(없으면 template)")
    ap.add_argument("--weave-deg", type=float, default=0.0, help="위빙 폭 ±°(0이면 끔). 레이저 켜진 동안만")
    ap.add_argument("--weave-hz", type=float, default=1.0, help="위빙 주기(Hz)")
    ap.add_argument("--weave-joint", default="wrist_flex", choices=["wrist_flex", "wrist_yaw", "wrist_roll"])
    ap.add_argument("--trace-dir", type=Path, help="실행 기록 폴더 (기본 outputs/rollouts/<시각>)")
    ap.add_argument("--no-trace", action="store_true", help="실행 기록 끄기")
    a, extra = ap.parse_known_args()
    if not (a.policy / "config.json").exists() or not (a.policy / "model.safetensors").exists():
        sys.exit(f"정책 폴더가 아님: {a.policy}")

    import subprocess
    subprocess.run(["bash", str(ROOT / "scripts/run_camera_publisher.sh")], check=True)
    interlock = None
    if a.no_hand_guard:
        print("경고: 손 감시 인터록 꺼짐", flush=True)
    else:
        from weldbot.hand_interlock import HandInterlock
        subprocess.run(["bash", str(ROOT / "scripts/run_hand_guard.sh")], check=True)
        interlock = HandInterlock()
        try:
            interlock.wait_clear(timeout_s=15)
        except RuntimeError as exc:
            sys.exit(f"{exc} — 작업 영역에서 손을 빼고 다시 실행 (로그: journalctl --user -u wang-hand-guard)")
        print("손 감시 준비됨: 상단 카메라에 손이 보이면 즉시 정지 후 복귀", flush=True)
    stop_teleop_bridge()
    from weldbot.hardware import _ports_by_usb_serial
    port = _ports_by_usb_serial().get("follower")
    if not port:
        sys.exit("팔로워 포트를 찾지 못함")
    pose, n = dataset_start_pose(ROOT / "datasets" / a.dataset)
    print(f"데이터셋 {n}개 에피소드의 시작 자세 중앙값: " + ", ".join(f"{k} {v:.1f}" for k, v in pose.items()), flush=True)
    ramp_follower_to(port, pose, a.ramp_deg_s, interlock=interlock, max_gap=a.max_start_gap)

    approach_report = None
    if a.approach:
        from weldbot.seam_approach import approach
        approach_report = approach(port, interlock=interlock, servo=not a.no_dot_servo,
                                   log=lambda m: print(m, flush=True))

    seam_auto = policy_seam_inputs(a.policy)
    seam_marker = seam_auto["marker"] if a.seam_marker == "auto" else a.seam_marker == "on"
    seam_state = seam_auto["state"] if a.seam_state == "auto" else a.seam_state == "on"
    seam_detector = seam_auto["detector"] if a.seam_detector == "auto" else a.seam_detector
    if seam_marker or seam_state:
        from weldbot.seam_endpoint import install as install_seam
        tracker = install_seam(marker=seam_marker, state=seam_state, detector=seam_detector,
                               weights=seam_auto.get("weights") if seam_detector == seam_auto["detector"] else None)
        print(f"용접선 끝점 입력: 표시(A) {'켬' if seam_marker else '끔'}, 좌표(B) {'켬' if seam_state else '끔'}, "
              f"검출기 {seam_detector}" + (f" ({tracker.detector.weights})" if seam_detector == "yolo" else ""), flush=True)

    os.environ.setdefault("SVT_LOG", "1")
    os.environ["PATH"] = str(Path(sys.executable).parent) + os.pathsep + os.environ.get("PATH", "")
    import lerobot_camera_weldbot_zmq  # noqa: F401  registers camera type "weldbot_zmq"
    if interlock:
        from weldbot.hand_interlock import install
        install(interlock)
    from lerobot.scripts.lerobot_rollout import main as rollout_main
    sys.argv = [
        "lerobot-rollout", "--strategy.type=base", f"--policy.path={a.policy}",
        "--robot.type=so102_follower", f"--robot.port={port}", "--robot.id=so102_follower",
        "--robot.disable_torque_on_disconnect=false", f"--robot.max_relative_target={a.max_step}",
        f"--robot.cameras={CAMERAS}", f"--task={a.task}", f"--duration={a.seconds}", "--fps=30",
        *extra,
    ]
    if a.max_deg_step > 0:
        install_rate_limit(a.soft_start_s, a.soft_start_deg, a.max_deg_step)
        print(f"명령 속도 제한: 처음 {a.soft_start_s:.0f}초 {a.soft_start_deg * 30:.0f}°/s, "
              f"이후 {a.max_deg_step * 30:.0f}°/s (직전 명령 기준)", flush=True)
    if a.weave_deg > 0:  # installed after the soft start, so the soft start also limits the weave
        install_weave(a.weave_deg, a.weave_hz, a.weave_joint)
        print(f"위빙: 레이저 켜진 동안 {a.weave_joint} ±{a.weave_deg:.1f}° {a.weave_hz:.2f} Hz", flush=True)
    trace = None
    if not a.no_trace:
        folder = a.trace_dir or ROOT / "outputs/rollouts" / time.strftime("%Y%m%d_%H%M%S")
        trace = Trace(folder)
        trace.install()
        print(f"실행 기록: {folder}", flush=True)
    print(f"정책 실행 {a.seconds:.0f}초 — Ctrl+C로 정지", flush=True)
    try:
        rollout_main()
    finally:
        if trace:
            trace.close(policy=str(a.policy), dataset=a.dataset, task=a.task, seconds=a.seconds,
                        weave={"deg": a.weave_deg, "hz": a.weave_hz, "joint": a.weave_joint},
                        approach=approach_report, seam={"marker": seam_marker, "state": seam_state, "detector": seam_detector},
                        start_pose=pose, hand_guard_tripped=bool(interlock and interlock.tripped.is_set()))
    if interlock and interlock.tripped.is_set():
        print(f"손 인터록으로 중단됨: {interlock.reason}", flush=True)


if __name__ == "__main__":
    main()
