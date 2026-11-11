"""Stop a lerobot-rollout the moment scripts/hand_guard.py sees a hand, then walk the arm home.

    interlock = HandInterlock()
    interlock.wait_clear()          # guard alive, sees the camera, no hand -> else refuse to start
    install(interlock)              # patches lerobot 0.6 rollout; call before lerobot_rollout.main()

Trip conditions (any one): a hand in the guard's state, a blind guard ("hand": null — no fresh
camera frame), or no guard message for STALE_S. On a trip, from the listener thread:
  1. one bus write under the robot wrapper's lock: every arm joint Goal := Present (the arm stops
     where it is) and the gripper Goal := open (releases the laser button). It does not wait for
     the control loop, whose chunk-inference tick can take ~60 ms,
  2. the ACT action queue is emptied at once (deque.clear on this thread), and the control loop's
     next policy call resets the engine (policy queue + processors) and the action interpolator
     instead of returning an action — a chunk being predicted during the trip cannot refill it;
     any action that still reaches the robot wrapper is dropped,
  3. the rollout's shutdown event is set, so the loop ends and teardown runs,
  4. teardown holds still until HOLD_S after the trip, then walks the arm joints back to the pose
     the run started from at RETURN_DEG_S with the gripper kept open, pausing that walk while the
     guard still reports a hand (or is blind); after MAX_PAUSE_S it gives up and leaves the arm
     holding with torque on.
The speed-limited, hand-aware return replaces lerobot's fixed 3 s return for normal ends too
(there the gripper returns to its start value as well).
"""
from __future__ import annotations

import json
import logging
import os
import threading
import time

import zmq

ENDPOINT = os.environ.get("WELDBOT_HAND_GUARD_ZMQ", "tcp://127.0.0.1:5561")
STALE_S = 0.3
RETURN_DEG_S = 20.0
RETURN_HZ = 50
CLEAR_S = 0.5        # the guard must report "no hand" this long before a paused return resumes
MAX_PAUSE_S = 60.0
HOLD_S = 3.0         # stand still this long after a trip before walking home
GRIPPER_INSET_TICKS = 10  # open to just short of the calibrated end, not into the hard stop

log = logging.getLogger("hand_interlock")


class HandInterlock:
    def __init__(self, endpoint=ENDPOINT, stale_s=STALE_S):
        self.endpoint, self.stale_s = endpoint, stale_s
        self.tripped = threading.Event()
        self.reason = None
        self.trip_time = None
        self.returning = False
        self._lock = threading.Lock()
        self._last_msg = 0.0          # monotonic receive time of the last guard message
        self._last_hand = None        # last "hand" field (True / False / None = blind)
        self._clear_since = None      # monotonic time since which the guard reports no hand
        self._last_state = {}
        self._armed = None            # (robot_wrapper, shutdown_event) once the rollout runs
        self._engine = None           # lerobot inference engine, for emptying the ACT queue
        self.flushed = 0              # queued actions thrown away by the trip
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._listen, daemon=True, name="hand-interlock")
        self._thread.start()

    # --- guard state ---------------------------------------------------------------------------
    def _listen(self):
        context = zmq.Context.instance()
        sock = context.socket(zmq.SUB)
        sock.setsockopt(zmq.LINGER, 0)
        sock.setsockopt(zmq.SUBSCRIBE, b"")
        sock.connect(self.endpoint)
        try:
            while not self._stop.is_set():
                if sock.poll(20):
                    while sock.poll(0):
                        self._on_state(json.loads(sock.recv()))
                problem = self.problem()
                if problem and self._armed:
                    self.trip(problem)
        finally:
            sock.close()

    def _on_state(self, state):
        now = time.monotonic()
        with self._lock:
            self._last_msg, self._last_hand, self._last_state = now, state.get("hand"), state
            if self._last_hand is False:
                self._clear_since = self._clear_since or now
            else:
                self._clear_since = None

    def problem(self):
        """Why the arm must not move now, or None."""
        with self._lock:
            age = time.monotonic() - self._last_msg
            hand, state = self._last_hand, self._last_state
        if age > self.stale_s:
            return f"손 감시 신호 끊김 ({age:.2f}s) — scripts/run_hand_guard.sh 확인"
        if hand is None:
            return f"손 감시가 카메라를 못 봄: {state.get('error')}"
        if hand:
            return (f"손 감지 {state.get('n')}개 (score {state.get('score')}, frame {state.get('frame_id')}, "
                    f"판정 시 프레임 나이 {state.get('frame_age_ms')} ms)")
        return None

    def clear_for(self):
        with self._lock:
            ok = self._clear_since is not None and time.monotonic() - self._last_msg <= self.stale_s
            return time.monotonic() - self._clear_since if ok else 0.0

    def wait_clear(self, timeout_s=10.0, clear_s=1.0):
        """Block until the guard has reported "no hand" for clear_s; raise with the reason if not."""
        deadline = time.monotonic() + timeout_s
        while self.clear_for() < clear_s:
            if time.monotonic() > deadline:
                raise RuntimeError(f"손 감시 준비 안 됨: {self.problem() or '맑은 상태가 짧음'}")
            time.sleep(0.05)

    # --- rollout hooks -------------------------------------------------------------------------
    def arm(self, robot_wrapper, shutdown_event, engine=None):
        self._engine = engine
        self._armed = robot_wrapper, shutdown_event
        problem = self.problem()
        if problem:
            self.trip(problem)

    def trip(self, reason):
        with self._lock:
            if self.tripped.is_set():
                return
            self.tripped.set()
            self.reason, self.trip_time = reason, time.monotonic()
        robot, shutdown = self._armed
        try:
            self.freeze(robot)
            log.warning(f"■ 정지: {reason} (정지 명령까지 {(time.monotonic() - self.trip_time) * 1e3:.0f} ms)")
        except Exception as exc:  # the control loop still stops through the shutdown event
            log.error(f"■ 정지 명령 실패({exc!r}) — 제어 루프 종료로 정지: {reason}")
        self.flushed = self.clear_queue()
        if self._engine is not None:
            log.warning(f"ACT 큐 {self.flushed}개 비움")
        shutdown.set()

    def clear_queue(self):
        """Empty the policy's queued actions (atomic deque.clear, safe from this thread); returns how many."""
        queue = getattr(getattr(self._engine, "_policy", None), "_action_queue", None)
        if queue is None:
            return 0
        n = len(queue)
        queue.clear()
        return n

    @staticmethod
    def freeze(robot_wrapper):
        """Goal := Present on the arm and gripper open, in one write serialised with the control loop."""
        with robot_wrapper._lock:
            bus = robot_wrapper.inner.bus
            goal = bus.sync_read("Present_Position", normalize=False)
            opened = gripper_open(robot_wrapper.inner)
            if opened and "gripper" in goal:
                goal["gripper"] = opened[0]
            bus.sync_write("Goal_Position", goal, normalize=False)

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1)


def gripper_open(robot):
    """(raw ticks, normalized %) of the open gripper, GRIPPER_INSET_TICKS short of the end; None if unknown."""
    cal = (getattr(robot, "calibration", None) or {}).get("gripper")
    if cal is None:
        return None
    span = cal.range_max - cal.range_min
    raw = cal.range_min + GRIPPER_INSET_TICKS if cal.drive_mode else cal.range_max - GRIPPER_INSET_TICKS
    return raw, 100.0 * (1 - GRIPPER_INSET_TICKS / span)


def return_home(interlock, hw, deg_s=RETURN_DEG_S, hz=RETURN_HZ, clear_s=CLEAR_S, max_pause_s=MAX_PAUSE_S,
                hold_s=HOLD_S):
    """Walk to hw.initial_position at deg_s; hold (stop advancing the goal) while the guard objects.
    After a trip (before or during the walk): stand still until hold_s after it, keep the gripper open."""
    robot, home = hw.robot_wrapper, hw.initial_position
    # initial_position holds every "*.pos" observation; with the seam state (weldbot/seam_endpoint.py,
    # B) that includes seam_right_u.pos etc., which are not motors (11-11 14:50: KeyError, no return).
    motors = robot.inner.bus.motors
    home = {k: v for k, v in (home or {}).items() if k.removesuffix(".pos") in motors}
    if not home:
        return

    def present():
        with robot._lock:
            pos = robot.inner.bus.sync_read("Present_Position")
        return {k: float(pos[k.removesuffix(".pos")]) for k in home}

    goal, target = present(), dict(home)
    step = deg_s / hz
    paused_at, handled_trip = None, False
    interlock.returning = True
    log.info(f"시작 자세로 복귀 ({deg_s:.0f}°/s, 손이 보이면 멈춤)")
    try:
        while True:
            if interlock.tripped.is_set() and not handled_trip:
                handled_trip = True
                HandInterlock.freeze(robot)  # again: a walk step sent just after the trip may have closed it
                wait = interlock.trip_time + hold_s - time.monotonic()
                if wait > 0:
                    log.info(f"그리퍼 열고 {wait:.1f}초 정지")
                    time.sleep(wait)
                goal = present()  # continue from where the freeze left the arm
                opened = gripper_open(robot.inner)
                if opened and "gripper.pos" in goal:
                    goal["gripper.pos"] = target["gripper.pos"] = opened[1]
            if max(abs(target[k] - goal[k]) for k in goal) <= 0.2:
                break
            if interlock.problem() or interlock.clear_for() < clear_s:
                if paused_at is None:
                    paused_at = time.monotonic()
                    log.warning(f"복귀 일시정지: {interlock.problem() or '손이 사라진 지 얼마 안 됨'}")
                elif time.monotonic() - paused_at > max_pause_s:
                    log.error(f"{max_pause_s:.0f}초 동안 복귀 못 함 — 현재 자세로 토크 유지, 수동 확인 필요")
                    return
                time.sleep(1 / hz)
                continue
            if paused_at is not None:
                log.info("복귀 재개")
                paused_at = None
            for k in goal:
                goal[k] += max(-step, min(step, target[k] - goal[k]))
            robot.send_action(dict(goal))
            time.sleep(1 / hz)
        log.info("시작 자세 도착" + (" (그리퍼 열린 채)" if handled_trip else ""))
    finally:
        interlock.returning = False


def install(interlock):
    """Patch lerobot 0.6's rollout: arm on strategy setup, gate actions, hand-aware return."""
    from lerobot.rollout.robot_wrapper import ThreadSafeRobot
    from lerobot.rollout.strategies.core import RolloutStrategy

    original_send = ThreadSafeRobot.send_action

    def gated_send(self, action):
        if interlock.tripped.is_set() and not interlock.returning:
            return action  # dropped: the policy must not move the arm after a trip
        return original_send(self, action)

    ThreadSafeRobot.send_action = gated_send

    original_init_engine = RolloutStrategy._init_engine

    def init_engine(self, ctx):
        original_init_engine(self, ctx)
        engine, strategy = self._engine, self
        policy_action = engine.get_action

        def get_action(obs_frame):
            # Control-loop thread: after a trip, reset instead of predicting or popping a queued action.
            if interlock.tripped.is_set():
                interlock.flushed += interlock.clear_queue()
                engine.reset()
                strategy._interpolator.reset()
                return None
            return policy_action(obs_frame)

        engine.get_action = get_action
        interlock.arm(ctx.hardware.robot_wrapper, ctx.runtime.shutdown_event, engine)
        log.info("손 인터록 작동 중")

    RolloutStrategy._init_engine = init_engine
    RolloutStrategy._return_to_initial_position = staticmethod(lambda hw, *_, **__: return_home(interlock, hw))
