"""weldbot/hand_interlock.py against a fake guard publisher and a fake servo bus (no hardware)."""
import json
import threading
import time
from types import SimpleNamespace

import pytest
import zmq

from lerobot.rollout.robot_wrapper import ThreadSafeRobot
from lerobot.rollout.strategies.core import RolloutStrategy
from weldbot import hand_interlock
from weldbot.hand_interlock import HandInterlock, install, return_home

ENDPOINT = "tcp://127.0.0.1:59561"
GRIPPER = SimpleNamespace(range_min=1555, range_max=2000, drive_mode=0)  # real follower calibration
OPEN_RAW, OPEN_PCT = 1990, 100 * (1 - 10 / 445)


class FakeBus:
    def __init__(self):
        self.pos = {"shoulder_pan": 10.0, "gripper": 50.0}
        self.writes = []

    def sync_read(self, item, normalize=True):
        return dict(self.pos)

    def sync_write(self, item, values, normalize=True):
        self.writes.append(dict(values))
        if not normalize:  # instant servo; raw ticks -> the % the fake reports for the gripper
            values = {**values, "gripper": (values["gripper"] - GRIPPER.range_min) / 445 * 100}
        self.pos.update(values)


class FakeRobot:
    def __init__(self):
        self.bus = FakeBus()
        self.calibration = {"gripper": GRIPPER}
        self.sent, self.sent_at = [], []

    def send_action(self, action):
        self.sent.append(dict(action))
        self.sent_at.append(time.monotonic())
        self.bus.pos = {k.removesuffix(".pos"): v for k, v in action.items()}
        return action


class Guard:
    """Publishes guard states at 30 Hz from a thread; .hand is what it reports."""
    def __init__(self):
        self.hand, self.running = False, True
        self.sock = zmq.Context.instance().socket(zmq.PUB)
        self.sock.setsockopt(zmq.LINGER, 0)
        self.sock.bind(ENDPOINT)
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def loop(self):
        while self.running:
            if self.hand is not ...:  # ... = silent (guard process died)
                self.sock.send_string(json.dumps({"hand": self.hand, "n": int(bool(self.hand)), "score": 0.9,
                                                  "error": None if self.hand is not None else "camera"}))
            time.sleep(1 / 30)

    def close(self):
        self.running = False
        self.thread.join()
        self.sock.close()


@pytest.fixture
def setup(monkeypatch):
    monkeypatch.setattr(ThreadSafeRobot, "send_action", ThreadSafeRobot.send_action)
    monkeypatch.setattr(RolloutStrategy, "_init_engine", RolloutStrategy._init_engine)
    monkeypatch.setattr(RolloutStrategy, "_return_to_initial_position", RolloutStrategy._return_to_initial_position)
    guard = Guard()
    interlock = HandInterlock(ENDPOINT)
    interlock.wait_clear(timeout_s=5, clear_s=0.2)
    install(interlock)
    robot = ThreadSafeRobot(FakeRobot())
    shutdown = threading.Event()
    yield guard, interlock, robot, shutdown
    interlock.close()
    guard.close()


def wait(cond, timeout=1.0):
    deadline = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.005)


def test_hand_freezes_and_blocks_policy(setup):
    guard, interlock, robot, shutdown = setup
    interlock.arm(robot, shutdown)
    robot.send_action({"shoulder_pan.pos": 11.0, "gripper.pos": 50.0})
    assert len(robot.inner.sent) == 1
    t = time.monotonic()
    guard.hand = True
    wait(shutdown.is_set)
    assert time.monotonic() - t < 0.2
    assert interlock.tripped.is_set() and "손 감지" in interlock.reason
    assert robot.inner.bus.writes[-1] == {"shoulder_pan": 11.0, "gripper": OPEN_RAW}  # arm stays, gripper opens
    robot.send_action({"shoulder_pan.pos": 40.0, "gripper.pos": 50.0})
    assert len(robot.inner.sent) == 1  # policy action dropped


@pytest.mark.parametrize("state, word", [(None, "카메라"), (..., "끊김")])
def test_blind_or_silent_guard_trips(setup, state, word):
    guard, interlock, robot, shutdown = setup
    interlock.arm(robot, shutdown)
    guard.hand = state
    wait(shutdown.is_set)
    assert word in interlock.reason


def test_refuses_to_arm_while_hand_visible(setup):
    guard, interlock, robot, shutdown = setup
    guard.hand = True
    wait(lambda: interlock.problem() is not None)
    interlock.arm(robot, shutdown)
    assert shutdown.is_set()


def test_trip_opens_gripper_holds_3s_then_returns_with_hand_pause(setup):
    guard, interlock, robot, shutdown = setup
    hw = SimpleNamespace(robot_wrapper=robot, initial_position={"shoulder_pan.pos": 0.0, "gripper.pos": 30.0})
    interlock.arm(robot, shutdown)
    guard.hand = True
    wait(interlock.tripped.is_set)
    done = threading.Thread(target=RolloutStrategy._return_to_initial_position, args=(hw,))
    done.start()
    time.sleep(0.3)
    assert robot.inner.sent == []  # holding
    guard.hand = False  # hand gone early: the walk still waits for the 3 s hold
    done.join(timeout=8)
    assert not done.is_alive()
    assert robot.inner.sent_at[0] - interlock.trip_time >= hand_interlock.HOLD_S
    assert robot.inner.bus.pos["shoulder_pan"] == pytest.approx(0.0)
    assert robot.inner.bus.pos["gripper"] == pytest.approx(OPEN_PCT)  # stays open, not back to 30
    steps = [a["shoulder_pan.pos"] for a in robot.inner.sent]
    assert max(abs(b - a) for a, b in zip([10.0] + steps, steps)) <= hand_interlock.RETURN_DEG_S / 50 + 1e-9


def test_hand_still_visible_after_hold_keeps_arm_still(setup):
    guard, interlock, robot, shutdown = setup
    hw = SimpleNamespace(robot_wrapper=robot, initial_position={"shoulder_pan.pos": 0.0, "gripper.pos": 30.0})
    interlock.arm(robot, shutdown)
    guard.hand = True
    wait(interlock.tripped.is_set)
    done = threading.Thread(target=RolloutStrategy._return_to_initial_position, args=(hw,))
    done.start()
    time.sleep(hand_interlock.HOLD_S + 0.5)
    assert robot.inner.sent == []  # hold over, hand still there: no walk
    guard.hand = False
    done.join(timeout=5)
    assert robot.inner.bus.pos["shoulder_pan"] == pytest.approx(0.0)


def test_normal_end_returns_gripper_to_start(setup):
    guard, interlock, robot, shutdown = setup
    hw = SimpleNamespace(robot_wrapper=robot, initial_position={"shoulder_pan.pos": 0.0, "gripper.pos": 30.0})
    interlock.arm(robot, shutdown)
    t = time.monotonic()
    RolloutStrategy._return_to_initial_position(hw)
    assert time.monotonic() - t < 2  # no 3 s hold without a trip
    assert robot.inner.bus.pos == {"shoulder_pan": pytest.approx(0.0), "gripper": pytest.approx(30.0)}


class FakeEngine:
    """lerobot SyncInferenceEngine stand-in: an ACT-like policy with a 100-action queue."""
    def __init__(self):
        from collections import deque
        self._policy = SimpleNamespace(_action_queue=deque(range(100)))
        self.resets = 0

    def reset(self):
        self.resets += 1
        self._policy._action_queue.clear()

    def start(self):
        pass

    def get_action(self, obs):
        import torch
        return torch.tensor([float(self._policy._action_queue.popleft())])


def test_trip_empties_act_queue_and_stops_policy_calls(setup):
    from lerobot.rollout.strategies.base import BaseStrategy
    guard, interlock, robot, shutdown = setup
    engine = FakeEngine()
    ctx = SimpleNamespace(policy=SimpleNamespace(inference=engine),
                          runtime=SimpleNamespace(cfg=SimpleNamespace(interpolation_multiplier=1),
                                                  shutdown_event=shutdown),
                          hardware=SimpleNamespace(robot_wrapper=robot))
    strategy = BaseStrategy(None)
    strategy.setup(ctx)  # patched _init_engine arms the interlock with this engine (and resets it)
    engine._policy._action_queue.extend(range(100))  # one ACT chunk
    assert engine.get_action({}) is not None
    strategy._interpolator.add(engine.get_action({}))
    assert len(engine._policy._action_queue) == 98
    guard.hand = True
    wait(shutdown.is_set)
    assert len(engine._policy._action_queue) == 0 and interlock.flushed == 98  # emptied by the listener
    engine._policy._action_queue.extend(range(100))  # a chunk predicted during the trip refills it
    assert engine.get_action({}) is None  # control loop: no action, engine + interpolator reset
    assert engine.resets >= 1 and len(engine._policy._action_queue) == 0
    assert strategy._interpolator.get() is None
