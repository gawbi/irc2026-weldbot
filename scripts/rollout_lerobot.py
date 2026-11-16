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

--auto-plate (GUI "용접 시작"): after the hand guard is ready and before the arm moves, the top camera is
run through the seam YOLO (T-plate line / corner3 V); the plate type picks --policy, --dataset and --task
from config/weld_policies.json (weldbot/plate_select.py). No clear plate -> exit without moving.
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
        bus.enable_torque(num_retry=3)  # 11-12: USB 재연결 직후 id 3 응답 한 번 누락으로 실행 실패 → 재시도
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
    """Which seam inputs (A marker / B state) and YOLO weights the policy was trained with: the training dataset's
    meta/seam_features.json if it is here, else an 11-dim state means B (and marker unknown -> off).
    Endpoints always come from YOLO now; 'detector' is missing for datasets made before 2026-11-11 (template)."""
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
        return {"marker": False, "state": dim == 11}
    except (OSError, ValueError, KeyError):
        return {"marker": False, "state": False}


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


class ActionSmoother:
    """Moving-average filter on the arm joints' commanded goals: while the laser is on (scope "laser")
    or for the whole policy run (scope "all", default since 11-12 evening).

    Why (11-12): ACT runs open-loop through its 100-action chunk, so within a chunk the goal moves
    ~0.06°/step (p50) but at every chunk change it steps up to 7.7° (12 runs, every >1.5° step was at
    step % 100 == 0). While the laser is on that step shows up in the weld line.
      ema: f += alpha (raw - f), alpha = 1 - exp(-1 / (fps tau)); lag on a steady motion = tau
      ma:  mean of the last `window` goals;                         lag = (window - 1) / 2 steps
    Replaying those 12 runs (laser-on steps): off 7.68° max step; ma 10 0.76° (|out - raw| p50 0.29°);
    ema tau 0.15 1.52° (p50 0.27°) — for a step, ma spreads it evenly over the window while ema moves
    alpha of it at once, so ma (default) smooths the chunk change more for the same lag.
    The gripper (laser button) is never filtered: pressing and releasing must not be delayed.
    Laser on/off fades the filtered goal in/out over ramp_s (weight w: out = raw + w (f - raw)), and
    the filter starts from the raw goal, so switching never steps the joints."""

    def __init__(self, kind="ma", tau_s=0.15, window=10, fps=30, ramp_s=0.3, laser_closed=17.0, scope="all",
                 bypass=None):
        import math
        if kind not in ("ema", "ma") or scope not in ("laser", "all"):
            raise ValueError((kind, scope))
        self.kind, self.window, self.laser_closed, self.scope = kind, max(1, int(window)), laser_closed, scope
        self.bypass = bypass   # callable: True while the arm walks home (interlock return) -> fade the filter out
        self.alpha = 1.0 - math.exp(-1.0 / (fps * tau_s)) if tau_s > 0 else 1.0
        self.ramp = 1.0 / (ramp_s * fps) if ramp_s > 0 else 1.0
        self.f, self.hist, self.w = None, [], 0.0
        self.max_diff = 0.0          # largest |out - raw| seen (report)

    def __call__(self, action):
        on = self.scope == "all" or float(action.get("gripper.pos", 100.0)) < self.laser_closed
        if self.bypass is not None and self.bypass():
            on = False  # the return walk must reach its goal exactly, not lag behind it
        raw = {k: float(v) for k, v in action.items() if k.endswith(".pos") and k != "gripper.pos"}
        if not on and self.f is None:
            return action
        if self.f is None:  # laser just came on: start from the raw goal
            self.f, self.hist = dict(raw), [dict(raw)]
        elif self.kind == "ema":
            self.f = {k: self.f.get(k, v) + self.alpha * (v - self.f.get(k, v)) for k, v in raw.items()}
        else:
            self.hist = (self.hist + [dict(raw)])[-self.window:]
            self.f = {k: sum(h.get(k, v) for h in self.hist) / len(self.hist) for k, v in raw.items()}
        self.w = min(1.0, self.w + self.ramp) if on else max(0.0, self.w - self.ramp)
        out = dict(action)
        for k, v in raw.items():
            out[k] = v + self.w * (self.f[k] - v)
            self.max_diff = max(self.max_diff, abs(out[k] - v))
        if not on and self.w == 0.0:
            self.f, self.hist = None, []
        return out


def install_smoothing(smoother):
    """Filter the policy's goals (ActionSmoother) before the weave and the rate limit."""
    from lerobot_robot_so102 import SO102Follower
    send = SO102Follower.send_action

    def send_action(robot, action):
        return send(robot, smoother(action))

    SO102Follower.send_action = send_action


def laser_presses_for(dataset):
    """How many laser presses a demo of this dataset has: T-plate 1 seam, corner3 2 seams (11-12 check:
    real_tplate_v4 40/40 episodes 1 press, real_corner3_v4 73/74 two presses + one 0.5 s blip)."""
    name = str(dataset)
    return 1 if "tplate" in name else 2 if "corner3" in name else 0


def install_laser_stop(presses, after_s, report, laser_closed=17.0, min_press_s=1.0, merge_s=0.5):
    """End the rollout after_s seconds after the policy lets go of the laser button for the `presses`-th
    time (commanded gripper back above laser_closed %), instead of idling until --seconds.
    Why (11-12): demos end ~2-4 s after the last release, but the run kept going for the full --seconds
    with the arm doing nothing useful. A press counts only if it lasted min_press_s; an opening shorter
    than merge_s is the same press (one corner3 demo has a 0.5 s blip right before the real press).
    Stops through the rollout's shutdown event, i.e. exactly like Ctrl+C: the arm then walks home."""
    from lerobot.rollout.strategies.core import RolloutStrategy
    from lerobot_robot_so102 import SO102Follower
    send, init_engine = SO102Follower.send_action, RolloutStrategy._init_engine
    st = {"event": None, "t0": None, "seg": None, "last_on": None, "count": 0, "stop_at": None}

    def hooked_init_engine(self, ctx):
        init_engine(self, ctx)
        st["event"] = ctx.runtime.shutdown_event

    def send_action(robot, action):
        now = time.monotonic()
        st["t0"] = st["t0"] or now
        if float(action.get("gripper.pos", 100.0)) < laser_closed:
            st["seg"] = st["seg"] or now
            st["last_on"] = now
        elif st["seg"] is not None and now - st["last_on"] >= merge_s:
            length = st["last_on"] - st["seg"]
            if length >= min_press_s:
                st["count"] += 1
                report.setdefault("presses", []).append(
                    {"start_s": round(st["seg"] - st["t0"], 2), "length_s": round(length, 2)})
                print(f"레이저 {st['count']}/{presses}번째 끝 ({st['seg'] - st['t0']:.1f}초부터 {length:.1f}초)", flush=True)
                if st["count"] >= presses and st["stop_at"] is None:
                    st["stop_at"] = st["last_on"] + after_s
            st["seg"] = None
        if st["stop_at"] is not None and now >= st["stop_at"] and st["event"] is not None and not st["event"].is_set():
            report["stopped_s"] = round(now - st["t0"], 2)
            print(f"레이저 {presses}번 끝나고 {after_s:.1f}초 → 자동 종료 ({now - st['t0']:.1f}초)", flush=True)
            st["event"].set()
        return send(robot, action)

    RolloutStrategy._init_engine = hooked_init_engine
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
    ap.add_argument("--policy", type=Path, help="pretrained_model 폴더 (config.json, model.safetensors)")
    ap.add_argument("--auto-plate", action="store_true",
                    help="상단 카메라 YOLO로 판 종류(T판/ㄱ자)를 보고 config/weld_policies.json 의 정책·시작 자세·작업 선택")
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
    ap.add_argument("--weave-deg", type=float, default=0.0, help="위빙 폭 ±°(0이면 끔). 레이저 켜진 동안만")
    ap.add_argument("--weave-hz", type=float, default=1.0, help="위빙 주기(Hz)")
    ap.add_argument("--weave-joint", default="wrist_flex", choices=["wrist_flex", "wrist_yaw", "wrist_roll"])
    ap.add_argument("--smooth", choices=["ma", "ema", "off"], default="ma",
                    help="ACT 관절 목표에 이동평균(ma 단순 / ema 지수), 범위는 --smooth-scope. 그리퍼는 안 거름")
    ap.add_argument("--smooth-tau", type=float, default=0.15, help="ema 시간 상수(s), 클수록 부드럽고 늦음")
    ap.add_argument("--smooth-window", type=int, default=10, help="ma 창 크기(스텝, 30 fps)")
    ap.add_argument("--smooth-scope", choices=["all", "laser"], default="all",
                    help="all = 정책 실행 전체, laser = 레이저 켜진 동안만. 복귀(손 감지·종료 후)에는 안 걸림")
    ap.add_argument("--laser-stop", default="auto",
                    help="레이저를 N번째로 끈 뒤 --laser-stop-after 초에 자동 종료. auto = T판 1, corner3 2(데이터셋 이름), off = 끔")
    ap.add_argument("--laser-stop-after", type=float, default=1.0, help="마지막 레이저 끈 뒤 종료까지(s)")
    ap.add_argument("--n-action-steps", type=int, default=None,
                    help="한 번 예측한 행동 묶음(100스텝)에서 실제로 쓰는 스텝 수. 기본 = 학습 설정(100, 3.3초마다 다시 예측). "
                         "주의(11-13 사용자 경험): 25로 줄이면 실물에서 항상 결과가 나빴다 — 기본값 권장, 비교 시험용 옵션")
    ap.add_argument("--temporal-ensemble", type=float, default=None,
                    help="ACT 시간 앙상블 계수(원 논문 0.01): 매 스텝 예측해 겹치는 예측을 평균. 추론이 33 ms 를 넘으면 "
                         "제어 주기가 느려지므로 --n-action-steps 와 같이 쓸 수 없고, 먼저 속도를 확인할 것")
    ap.add_argument("--light-match", action="store_true",
                    help="카메라 밝기·색을 학습 데이터 시작 장면에 맞춤: 상단 위치별+색, 손목 색별 (weldbot/light_match.py)")
    ap.add_argument("--trace-dir", type=Path, help="실행 기록 폴더 (기본 outputs/rollouts/<시각>)")
    ap.add_argument("--no-trace", action="store_true", help="실행 기록 끄기")
    a, extra = ap.parse_known_args()
    if a.n_action_steps is not None and a.temporal_ensemble is not None:
        sys.exit("--n-action-steps 와 --temporal-ensemble 은 같이 쓸 수 없음(시간 앙상블은 매 스텝 예측)")
    if a.n_action_steps is not None and a.n_action_steps < 1:
        sys.exit("--n-action-steps 는 1 이상")
    # lerobot-rollout 의 정책 설정 덮어쓰기(학습 때 값 대신 실행 때 값): 재학습 없이 바꿀 수 있는 실행 방식
    exec_mode = ([f"--policy.temporal_ensemble_coeff={a.temporal_ensemble}", "--policy.n_action_steps=1"]
                 if a.temporal_ensemble is not None else
                 [f"--policy.n_action_steps={a.n_action_steps}"] if a.n_action_steps is not None else [])
    if a.auto_plate:
        from weldbot.plate_select import load_config
        plate_cfg = load_config()
        for k, e in plate_cfg["plates"].items():
            if not (ROOT / e["policy"] / "model.safetensors").exists():
                sys.exit(f"config/weld_policies.json {k} 정책 폴더가 없음: {e['policy']}")
    elif a.policy is None:
        sys.exit("--policy 또는 --auto-plate 필요")
    if a.policy is not None and not ((a.policy / "config.json").exists() and (a.policy / "model.safetensors").exists()):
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
    plate_pick = None
    if a.auto_plate:
        from weldbot.plate_select import LABELS, choose_plate
        print("판 판정: 상단 카메라 YOLO …", flush=True)
        plate_pick = choose_plate(plate_cfg)
        votes = ", ".join(f"{LABELS.get(k, k)} {v['n']}장 conf {v['conf']:.2f}" for k, v in plate_pick["votes"].items())
        if not plate_pick["plate"]:
            sys.exit(f"판 판정 실패, 팔은 움직이지 않음: {plate_pick['reason']} ({votes or '검출 없음'})")
        entry = plate_cfg["plates"][plate_pick["plate"]]
        a.policy, a.dataset, a.task = ROOT / entry["policy"], entry["dataset"], entry["task"]
        print(f"판 판정: {LABELS.get(plate_pick['plate'], plate_pick['plate'])} (conf {plate_pick['conf']:.2f}, "
              f"{plate_pick['seen']}/{plate_pick['frames']}장, {plate_pick['seconds']:.1f}초) → 정책 {entry['policy']}",
              flush=True)
        if a.approach and plate_pick["plate"] != "tplate_seam":
            a.approach = False
            print("  끝점 접근(C)은 T판 시연으로만 맞춰져 있어 이 판에서는 생략", flush=True)
    stop_teleop_bridge()
    from weldbot.hardware import _ports_by_usb_serial
    port = _ports_by_usb_serial().get("follower")
    if not port:
        sys.exit("팔로워 포트를 찾지 못함")
    pose, n = dataset_start_pose(ROOT / "datasets" / a.dataset)
    print(f"데이터셋 {n}개 에피소드의 시작 자세 중앙값: " + ", ".join(f"{k} {v:.1f}" for k, v in pose.items()), flush=True)
    ramp_follower_to(port, pose, a.ramp_deg_s, interlock=interlock, max_gap=a.max_start_gap)
    from record_lerobot import reset_seam_colors
    reset_seam_colors()  # YOLO view (:8792) "welded" colours start blue for this run

    approach_report = None
    if a.approach:
        from weldbot.seam_approach import approach
        approach_report = approach(port, interlock=interlock, servo=not a.no_dot_servo,
                                   log=lambda m: print(m, flush=True))

    light_report = None
    if a.light_match:  # before the seam install, so YOLO and the marker also see the corrected image
        from weldbot.light_match import install as install_light
        light_report = install_light(a.dataset, ("top", "wrist"), log=lambda m: print(m, flush=True))

    seam_auto = policy_seam_inputs(a.policy)
    seam_marker = seam_auto["marker"] if a.seam_marker == "auto" else a.seam_marker == "on"
    seam_state = seam_auto["state"] if a.seam_state == "auto" else a.seam_state == "on"
    if seam_marker or seam_state:
        from weldbot.seam_endpoint import install as install_seam
        tracker = install_seam(marker=seam_marker, state=seam_state, weights=seam_auto.get("weights"))
        print(f"용접선 끝점 입력: 표시(A) {'켬' if seam_marker else '끔'}, 좌표(B) {'켬' if seam_state else '끔'}, "
              f"YOLO {tracker.detector.weights}", flush=True)
        if seam_auto.get("detector") != "yolo":
            print("  주의: 이 정책은 예전 템플릿 끝점(YOLO보다 시작 19 px·끝 10 px 밖)으로 학습됨 — 표시 위치가 학습 때와 다름",
                  flush=True)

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
        *exec_mode, *extra,
    ]
    if a.temporal_ensemble is not None:
        print(f"실행 방식: 시간 앙상블(계수 {a.temporal_ensemble}) — 매 스텝 예측", flush=True)
    elif a.n_action_steps is not None:
        print(f"실행 방식: {a.n_action_steps}스텝({a.n_action_steps / 30:.2f}초)마다 다시 예측", flush=True)
    if a.max_deg_step > 0:
        install_rate_limit(a.soft_start_s, a.soft_start_deg, a.max_deg_step)
        print(f"명령 속도 제한: 처음 {a.soft_start_s:.0f}초 {a.soft_start_deg * 30:.0f}°/s, "
              f"이후 {a.max_deg_step * 30:.0f}°/s (직전 명령 기준)", flush=True)
    if a.weave_deg > 0:  # installed after the soft start, so the soft start also limits the weave
        install_weave(a.weave_deg, a.weave_hz, a.weave_joint)
        print(f"위빙: 레이저 켜진 동안 {a.weave_joint} ±{a.weave_deg:.1f}° {a.weave_hz:.2f} Hz", flush=True)
    smoother = None
    if a.smooth != "off":  # installed after the weave: the policy's goal is filtered, the weave is added on top
        bypass = (lambda: interlock.returning or interlock.tripped.is_set()) if interlock else None
        smoother = ActionSmoother(a.smooth, a.smooth_tau, a.smooth_window, scope=a.smooth_scope, bypass=bypass)
        install_smoothing(smoother)
        print(("실행 전체" if a.smooth_scope == "all" else "레이저 ON 동안") + " 관절 목표 필터: "
              + (f"EMA τ {a.smooth_tau:.2f}s (alpha {smoother.alpha:.2f})" if a.smooth == "ema"
                 else f"이동평균 {a.smooth_window}스텝") + ", 그리퍼 제외, 복귀 중 해제", flush=True)
    laser_stop = {}
    presses = laser_presses_for(a.dataset) if a.laser_stop == "auto" else 0 if a.laser_stop == "off" else int(a.laser_stop)
    if presses > 0:
        # installed after the rate limit / weave, so it sees the policy's own gripper command
        install_laser_stop(presses, a.laser_stop_after, laser_stop)
        laser_stop.update(presses_needed=presses, after_s=a.laser_stop_after)
        print(f"자동 종료: 레이저를 {presses}번째로 끄고 {a.laser_stop_after:.1f}초 뒤 (최대 {a.seconds:.0f}초)", flush=True)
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
                        approach=approach_report, seam={"marker": seam_marker, "state": seam_state}, laser_stop=laser_stop,
                        light_match=light_report,
                        exec_mode={"n_action_steps": a.n_action_steps, "temporal_ensemble": a.temporal_ensemble},
                        smooth=smoother and {"kind": a.smooth, "scope": a.smooth_scope, "tau_s": a.smooth_tau, "window": a.smooth_window,
                                             "alpha": round(smoother.alpha, 3), "max_diff_deg": round(smoother.max_diff, 2)},
                        start_pose=pose, plate_select=plate_pick, hand_guard_tripped=bool(interlock and interlock.tripped.is_set()))
    if interlock and interlock.tripped.is_set():
        print(f"손 인터록으로 중단됨: {interlock.reason}", flush=True)


if __name__ == "__main__":
    main()
