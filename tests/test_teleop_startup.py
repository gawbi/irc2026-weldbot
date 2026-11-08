"""Avoid a stale goal at torque-on and refuse mismatched calibration first."""
from types import SimpleNamespace
import time
import pytest
from weldbot import teleop_setup
from weldbot.teleop_setup import connect_teleop


def device(name, events, calibrated=True, complete=True):
    motors = {f"joint{i}": i for i in range(7)}
    current = {k: 2000 + v for k, v in motors.items()}
    if not complete:
        current.pop("joint6")
    bus = SimpleNamespace(
        motors=motors,
        connect=lambda: events.append((name, "open")),
        sync_read=lambda *a, **kw: current,
        sync_write=lambda reg, value, **kw: events.append((name, "goal", dict(value), kw)),
        port_handler=SimpleNamespace(closePort=lambda: events.append((name, "close"))),
    )
    return SimpleNamespace(bus=bus, is_calibrated=calibrated, calibration={},
                           configure=lambda: events.append((name, "configure")))


def test_current_goal_precedes_torque_configuration():
    events = []
    connect_teleop(device("leader", events), device("follower", events))
    assert [e[:2] for e in events] == [("leader", "open"), ("follower", "open"),
        ("follower", "goal"), ("leader", "configure"), ("follower", "configure")]
    assert events[2][2]["joint6"] == 2006
    assert events[2][3] == {"normalize": False}


def test_bad_calibration_never_writes_or_configures():
    events = []
    with pytest.raises(RuntimeError, match="보정"):
        connect_teleop(device("leader", events), device("follower", events, calibrated=False))
    assert not any(e[1] in ("goal", "configure") for e in events)
    assert events[-2:] == [("follower", "close"), ("leader", "close")]


def test_incomplete_position_read_never_enables_torque():
    events = []
    with pytest.raises(RuntimeError, match="현재 위치"):
        connect_teleop(device("leader", events), device("follower", events, complete=False))
    assert not any(e[1] in ("goal", "configure") for e in events)


@pytest.mark.parametrize("position", [997, 1805, 3680, float("nan")])
def test_gripper_far_outside_calibrated_range_never_writes_or_enables_torque(position):
    events = []
    leader, follower = device("leader", events), device("follower", events)
    follower.bus.motors = {"gripper": 7}
    follower.bus.sync_read = lambda *a, **kw: {"gripper": position}
    follower.calibration = {"gripper": SimpleNamespace(range_min=2006, range_max=3479)}
    with pytest.raises(RuntimeError, match="gripper.*보정"):
        connect_teleop(leader, follower)
    assert not any(e[1] in ("goal", "configure") for e in events)
    assert events[-2:] == [("follower", "close"), ("leader", "close")]


@pytest.mark.parametrize("position", [2006, 2539, 3479])
def test_gripper_inside_calibrated_range_allows_startup(position):
    events = []
    leader, follower = device("leader", events), device("follower", events)
    follower.bus.motors = {"gripper": 7}
    follower.bus.sync_read = lambda *a, **kw: {"gripper": position}
    follower.calibration = {"gripper": SimpleNamespace(range_min=2006, range_max=3479)}
    connect_teleop(leader, follower)
    goal = next(e for e in events if e[1] == "goal")
    assert goal[2] == {"gripper": position}


@pytest.mark.parametrize("position,target", [(1999, 2016), (1806, 2016), (3480, 3469), (3679, 3469)])
def test_gripper_just_outside_range_is_moved_inside_at_startup(position, target):
    events = []
    leader, follower = device("leader", events), device("follower", events)
    follower.bus.motors = {"gripper": 7}
    follower.bus.sync_read = lambda *a, **kw: {"gripper": position}
    follower.bus.read = lambda *a, **kw: target  # servo has reached the inset goal
    follower.calibration = {"gripper": SimpleNamespace(range_min=2006, range_max=3479)}
    connect_teleop(leader, follower)
    goal = next(e for e in events if e[1] == "goal")
    assert goal[2] == {"gripper": target}
    assert [e[:2] for e in events][-2:] == [("leader", "configure"), ("follower", "configure")]


def test_gripper_that_never_reaches_range_aborts(monkeypatch):
    events = []
    leader, follower = device("leader", events), device("follower", events)
    follower.bus.motors = {"gripper": 7}
    follower.bus.sync_read = lambda *a, **kw: {"gripper": 1999}
    follower.bus.read = lambda *a, **kw: 1999  # stuck against something
    follower.calibration = {"gripper": SimpleNamespace(range_min=2006, range_max=3479)}
    clock = iter(range(0, 100))
    monkeypatch.setattr(teleop_setup.time, "monotonic", lambda: next(clock))
    monkeypatch.setattr(teleop_setup.time, "sleep", lambda s: None)
    with pytest.raises(RuntimeError, match="들어오지 않음"):
        connect_teleop(leader, follower)
    assert events[-2:] == [("follower", "close"), ("leader", "close")]


def test_stale_stop_does_not_cancel_a_new_teleop_session(tmp_path, monkeypatch):
    monkeypatch.setattr(teleop_setup, "STOP_FILE", tmp_path / "teleop.stop")
    assert not teleop_setup.stop_requested(time.time_ns())
    teleop_setup.request_stop()
    old = teleop_setup.STOP_FILE.stat().st_mtime_ns
    assert not teleop_setup.stop_requested(old + 1)
    assert teleop_setup.stop_requested(old - 1)


def test_slew_limits_arm_and_gripper_in_their_own_units():
    limiter = teleop_setup.CommandSlew({"shoulder_lift.pos": 0., "gripper.pos": 50.}, 20., 40., .1)
    sent = limiter.limit({"shoulder_lift.pos": 90., "gripper.pos": 0.}, .05)
    assert sent == {"shoulder_lift.pos": 1., "gripper.pos": 48.}
    limiter.accept(sent)
    assert limiter.limit({"shoulder_lift.pos": 90., "gripper.pos": 0.}, 100.) == {
        "shoulder_lift.pos": 3., "gripper.pos": 44.}


def test_slew_uses_clipped_sent_goal_to_prevent_target_windup():
    limiter = teleop_setup.CommandSlew({"shoulder_lift.pos": 0.}, 20., 40., .1)
    request = {"shoulder_lift.pos": 90.}
    for _ in range(100):
        assert limiter.limit(request, .1)["shoulder_lift.pos"] == 2.
        limiter.accept({"shoulder_lift.pos": 0.})  # lower-level cap returned zero
    assert limiter.limit(request, .05)["shoulder_lift.pos"] == 1.


@pytest.mark.parametrize("bad", [float("nan"), float("inf")])
def test_slew_rejects_invalid_commands(bad):
    limiter = teleop_setup.CommandSlew({"shoulder_lift.pos": 0.}, 20., 40., .1)
    with pytest.raises(ValueError):
        limiter.limit({"shoulder_lift.pos": bad}, .05)


def test_per_joint_cap_only_changes_the_requested_motor():
    joints = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll", "gripper"]
    limits = teleop_setup.relative_target_limits(2., ["shoulder_lift=5"], joints)
    assert limits["shoulder_lift"] == 5.
    assert {v for k, v in limits.items() if k != "shoulder_lift"} == {2.}
    assert set(limits) == set(joints)


@pytest.mark.parametrize("overrides", [["typo=5"], ["shoulder_lift=nan"],
    ["shoulder_lift=-5"], ["shoulder_lift=5", "shoulder_lift=10"]])
def test_invalid_joint_caps_are_rejected_before_motor_connection(overrides):
    with pytest.raises(ValueError):
        teleop_setup.relative_target_limits(2., overrides, ["shoulder_lift", "gripper"])


def test_relative_teleop_has_no_startup_jump_and_follows_all_joint_deltas():
    from types import SimpleNamespace
    from weldbot.teleop_setup import relative_teleop_action
    initial_l={'shoulder_pan.pos':40.,'wrist_roll.pos':90.,'gripper.pos':0.}
    initial_f={'shoulder_pan.pos':-10.,'wrist_roll.pos':-6.,'gripper.pos':1.}
    cal={name:SimpleNamespace(range_min=0,range_max=4095) for name in ('shoulder_pan','wrist_roll','gripper')}
    assert relative_teleop_action(initial_l,initial_l,initial_f,cal)==initial_f
    changed={'shoulder_pan.pos':42.,'wrist_roll.pos':93.,'gripper.pos':10.}
    assert relative_teleop_action(changed,initial_l,initial_f,cal)=={'shoulder_pan.pos':-8.,'wrist_roll.pos':-3.,'gripper.pos':11.}
    assert relative_teleop_action(changed,initial_l,initial_f,cal,True)=={'shoulder_pan.pos':-10.,'wrist_roll.pos':-6.,'gripper.pos':11.}
    assert relative_teleop_action({**changed,'wrist_roll.pos':1000},initial_l,initial_f,cal)['wrist_roll.pos']==180
    with pytest.raises(ValueError):relative_teleop_action({**changed,'gripper.pos':float('nan')},initial_l,initial_f,cal)
