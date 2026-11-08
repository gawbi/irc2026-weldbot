"""SO-102 teleop startup: validate both calibrations before enabling torque."""
import os
import math
from pathlib import Path
import time

STOP_FILE = Path(os.environ.get("WELDBOT_TELEOP_STOP", Path(__file__).resolve().parents[1] / "outputs/teleop.stop"))


def request_stop():
    STOP_FILE.parent.mkdir(parents=True, exist_ok=True)
    STOP_FILE.write_text(str(time.time_ns()))


def stop_requested(started_ns):
    try:
        return STOP_FILE.stat().st_mtime_ns >= started_ns
    except FileNotFoundError:
        return False


class CommandSlew:
    """Limit commanded velocity independently of the measured-position error cap.

    Arm values use degrees; the gripper uses percent open. Track the actual
    command returned by LeRobot to avoid accumulating hidden targets while its
    measured-position cap is active.
    """

    def __init__(self, initial, arm_deg_s, gripper_percent_s, max_dt):
        if not all(math.isfinite(v) and v > 0 for v in (arm_deg_s, gripper_percent_s, max_dt)):
            raise ValueError("Command rates and max_dt must be finite and positive")
        if not initial or not all(math.isfinite(v) for v in initial.values()):
            raise ValueError("Initial joint positions must be finite")
        self.previous = dict(initial)
        self.arm_deg_s = arm_deg_s
        self.gripper_percent_s = gripper_percent_s
        self.max_dt = max_dt

    def limit(self, requested, dt):
        if not math.isfinite(dt) or dt < 0:
            raise ValueError("Invalid command time interval")
        if set(requested) != set(self.previous) or not all(math.isfinite(v) for v in requested.values()):
            raise ValueError("Invalid joint command")
        dt = min(dt, self.max_dt)
        out = {}
        for key, goal in requested.items():
            speed = self.gripper_percent_s if key == "gripper.pos" else self.arm_deg_s
            step = speed * dt
            out[key] = self.previous[key] + max(-step, min(step, goal - self.previous[key]))
        return out

    def accept(self, sent):
        if set(sent) != set(self.previous) or not all(math.isfinite(v) for v in sent.values()):
            raise ValueError("Invalid sent command")
        self.previous = dict(sent)


def relative_teleop_action(action, leader_start, follower_start, calibration, gripper_only=False):
    """Follow operator motion from the current poses without a startup jump."""
    if (set(action)!=set(leader_start) or set(action)!=set(follower_start) or
        not all(math.isfinite(v) for data in (action,leader_start,follower_start) for v in data.values())):
        raise ValueError('Invalid relative teleop input')
    result={}
    for key,start in follower_start.items():
        name=key.removesuffix('.pos');cal=calibration[name]
        value=start+action[key]-leader_start[key] if not gripper_only or name=='gripper' else start
        low,high=(0,100) if name=='gripper' else (-(cal.range_max-cal.range_min)*180/4095,(cal.range_max-cal.range_min)*180/4095)
        result[key]=max(low,min(high,value))
    return result


def relative_target_limits(default, overrides, joints):
    """Build the full motor-keyed cap map required by LeRobot, before connecting."""
    if not math.isfinite(default) or default <= 0:
        raise ValueError("Default relative target limit must be finite and positive")
    if not overrides:
        return float(default)
    limits = dict.fromkeys(joints, float(default))
    seen = set()
    for item in overrides:
        name, sep, raw = item.partition("=")
        if not sep or name not in limits or name in seen:
            raise ValueError(f"Invalid or duplicate joint limit: {item}")
        value = float(raw)
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"Joint limit must be finite and positive: {item}")
        limits[name] = value
        seen.add(name)
    return limits


# A gripper resting a little past its calibrated end (e.g. 2004 vs 2000 against the
# laser lever) is moved inside at startup; farther than this means an assembly or
# calibration problem, so startup still refuses.
GRIPPER_RECOVER_TICKS = 200
GRIPPER_INSET_TICKS = 10


def _wait_gripper_inside(bus, low, high, timeout_s=2.0):
    deadline = time.monotonic() + timeout_s
    while True:
        position = bus.read("Present_Position", "gripper", normalize=False)
        if low <= position <= high:
            return
        if time.monotonic() > deadline:
            raise RuntimeError(f"팔로워 gripper가 {timeout_s:.0f} s 안에 보정 범위 {low}~{high}로 들어오지 않음 (현재 {position})")
        time.sleep(0.02)


def connect_teleop(leader, follower):
    opened = []
    try:
        for device in (leader, follower):
            device.bus.connect()
            opened.append(device)
            if not device.is_calibrated:
                raise RuntimeError(f"{device} 보정이 서보 값과 다름 — 재보정 필요")
        # configure() enables follower torque when its context exits. Replace any
        # old goal first, so enabling torque cannot send it to a previous pose.
        current = follower.bus.sync_read("Present_Position", normalize=False)
        if set(current) != set(follower.bus.motors):
            raise RuntimeError("팔로워 7개 관절의 현재 위치를 모두 읽지 못함")
        # Gripper normalization clips an out-of-range encoder value to 0/100%.
        # A small normalized step could then command a large raw-position jump,
        # so a gripper resting just outside its range is first moved inside it.
        goal = dict(current)
        gripper_range = None
        if "gripper" in current:
            gripper_cal = follower.calibration.get("gripper")
            position = current["gripper"]
            if gripper_cal is None or not math.isfinite(position):
                raise RuntimeError(f"팔로워 gripper 현재 위치 {position}를 읽지 못했거나 보정이 없음 — 재보정 필요")
            low, high = gripper_cal.range_min, gripper_cal.range_max
            if not low - GRIPPER_RECOVER_TICKS <= position <= high + GRIPPER_RECOVER_TICKS:
                raise RuntimeError(
                    f"팔로워 gripper 현재 위치 {position}가 보정 범위 {low}~{high}에서 "
                    f"{GRIPPER_RECOVER_TICKS} tick 넘게 벗어남 — 집게 조립 상태와 가동 범위를 확인하고 재보정 필요")
            if not low <= position <= high:
                goal["gripper"] = low + GRIPPER_INSET_TICKS if position < low else high - GRIPPER_INSET_TICKS
                gripper_range = (low, high)
                print(f"팔로워 gripper {position} → {goal['gripper']} (보정 범위 {low}~{high} 안으로 이동)", flush=True)
        follower.bus.sync_write("Goal_Position", goal, normalize=False)
        leader.configure()
        follower.configure()
        if gripper_range is not None:
            _wait_gripper_inside(follower.bus, *gripper_range)
    except BaseException:
        for device in reversed(opened):
            # Closing a port must not drop an arm by disabling torque.
            device.bus.port_handler.closePort()
        raise
