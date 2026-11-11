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
    return SimpleNamespace(bus=bus, is_calibrated=calibrated,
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
