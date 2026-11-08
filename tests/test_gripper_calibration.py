"""Follower gripper calibration must preserve arm EEPROM and recover on failure."""
from copy import deepcopy
from dataclasses import dataclass
import json
import sys
from types import SimpleNamespace

import pytest

from scripts import calibrate_follower_gripper as calibration


@dataclass
class Cal:
    id: int
    drive_mode: int = 0
    homing_offset: int = 50
    range_min: int = 1000
    range_max: int = 2000


def setup_fake(monkeypatch, tmp_path, fail_write=False, argv=(), endpoints=(900, 2500), actual=None):
    config = tmp_path / "config"
    config.mkdir()
    (config / "serial_ports.json").write_text('{"follower":"FOLLOWER"}')
    values = {"shoulder_pan": Cal(1), "gripper": Cal(7)}
    from dataclasses import asdict
    raw = {name: asdict(cal) for name, cal in values.items()}
    source = tmp_path / "so102_follower.json"
    source.write_text(json.dumps(raw))
    arm = {"joints": [{"name": name, "id": cal.id, "homing_offset": 50,
                      "zero_tick": 1000, "min_tick": 1000, "max_tick": 2000,
                      "sign": 1, "scale": 0.28, "zero_verified": True}
                     for name, cal in values.items()]}
    arm_path = config / "arm_calibration.json"
    arm_path.write_text(json.dumps(arm))
    originals = (source.read_bytes(), arm_path.read_bytes())
    events = []
    hardware = deepcopy(values)
    failed = False

    def write(register, motor, value, **kwargs):
        nonlocal failed
        events.append(("write", register, motor, value))
        assert motor == "gripper"
        if fail_write and not failed and register == "Max_Position_Limit":
            failed = True
            raise OSError("injected failure")
        field = {"Min_Position_Limit": "range_min", "Max_Position_Limit": "range_max",
                 "Homing_Offset": "homing_offset"}.get(register)
        if field:
            setattr(hardware[motor], field, value)

    def read(register, motor, **kwargs):
        # Feetech: Present = Actual - Homing_Offset; `actual` is where the hand left the jaw.
        if register == "Present_Position":
            return (actual - hardware[motor].homing_offset) % 4096
        return 1

    bus = SimpleNamespace(
        connect=lambda: events.append(("connect",)),
        read_calibration=lambda: deepcopy(hardware),
        read=read,
        disable_torque=lambda motor: events.append(("disable", motor)),
        write=write,
        disconnect=lambda **kwargs: events.append(("disconnect", kwargs)),
    )
    robot = SimpleNamespace(bus=bus, calibration=values, calibration_fpath=source)
    monkeypatch.setitem(sys.modules, "lerobot_robot_so102", SimpleNamespace(
        SO102Follower=lambda config: robot, SO102FollowerConfig=lambda **kwargs: kwargs))
    from serial.tools import list_ports
    monkeypatch.setattr(list_ports, "comports", lambda: [SimpleNamespace(serial_number="FOLLOWER", device="/dev/fake")])
    monkeypatch.setattr(calibration, "ROOT", tmp_path)
    monkeypatch.setattr(sys, "argv", ["calibrate_follower_gripper.py", *argv])
    monkeypatch.setattr(sys, "stdin", SimpleNamespace(isatty=lambda: True))
    monkeypatch.setattr(calibration.shutil, "which", lambda name: "/usr/bin/fuser")
    monkeypatch.setattr(calibration.subprocess, "run", lambda *args, **kwargs: SimpleNamespace(returncode=1, stdout="", stderr=""))
    monkeypatch.setattr("builtins.input", lambda prompt: "")
    readings = iter(endpoints)
    monkeypatch.setattr(calibration, "endpoint", lambda *args: next(readings))
    return source, arm_path, originals, events, hardware, values, arm


def test_only_gripper_limits_change(monkeypatch, tmp_path):
    source, arm_path, _, events, hardware, old, arm = setup_fake(monkeypatch, tmp_path)
    calibration.main()
    assert hardware["shoulder_pan"] == old["shoulder_pan"]
    assert hardware["gripper"].homing_offset == old["gripper"].homing_offset
    assert (hardware["gripper"].range_min, hardware["gripper"].range_max) == (900, 2500)
    assert json.loads(source.read_text())["shoulder_pan"] == vars(old["shoulder_pan"])
    saved = json.loads(arm_path.read_text())
    assert saved["joints"][0] == arm["joints"][0]
    assert saved["joints"][1]["zero_tick"] == 900
    assert saved["joints"][1]["scale"] == 0.28
    assert ("disable", "gripper") in events
    assert events[-1] == ("disconnect", {"disable_torque": False})
    assert len(list((tmp_path / "backups/calibration").glob("*/manifest.json"))) == 1


def test_partial_eeprom_failure_restores_files_and_hardware(monkeypatch, tmp_path):
    source, arm_path, originals, events, hardware, old, _ = setup_fake(monkeypatch, tmp_path, True)
    with pytest.raises(OSError, match="injected"):
        calibration.main()
    assert hardware == old
    assert (source.read_bytes(), arm_path.read_bytes()) == originals
    assert events[-1] == ("disconnect", {"disable_torque": False})


@pytest.mark.parametrize("closed,opened", [(2000, 1000), (1000, 1000), (-1, 2000), (1000, 4096)])
def test_invalid_endpoints_rejected(closed, opened):
    with pytest.raises(ValueError):
        calibration.updated_files({}, {}, closed, opened)


def test_rehome_plan_unwraps_and_centres():
    # 2026-11-06 measurement: closed wrapped to 4079 under Homing_Offset -1925.
    assert calibration.rehome_plan(-1925, 4079, 1128) == (679, 1475, 2620)


@pytest.mark.parametrize("closed,opened", [(1128, 4079), (1000, 1010)])
def test_rehome_plan_rejects_reversed_or_tiny_span(closed, opened):
    with pytest.raises(ValueError):
        calibration.rehome_plan(-1925, closed, opened)


def test_wrapped_endpoints_without_rehome_change_nothing(monkeypatch, tmp_path):
    source, arm_path, originals, events, hardware, old, _ = setup_fake(
        monkeypatch, tmp_path, endpoints=(4079, 1128))
    with pytest.raises(ValueError, match="--rehome"):
        calibration.main()
    assert hardware == old
    assert (source.read_bytes(), arm_path.read_bytes()) == originals
    assert not [e for e in events if e[0] == "write" and e[1] != "Lock"]


def test_rehome_moves_only_gripper_homing_and_limits(monkeypatch, tmp_path):
    # Homing 50: closed reads 4079 (actual 33), open reads 1128 (actual 1178); the hand rests open.
    source, arm_path, _, events, hardware, old, arm = setup_fake(
        monkeypatch, tmp_path, argv=("--rehome",), endpoints=(4079, 1128), actual=1178)
    calibration.main()
    assert hardware["shoulder_pan"] == old["shoulder_pan"]
    assert (hardware["gripper"].homing_offset, hardware["gripper"].range_min,
            hardware["gripper"].range_max) == (-1442, 1475, 2620)
    saved_follower = json.loads(source.read_text())
    assert saved_follower["shoulder_pan"] == vars(old["shoulder_pan"])
    assert saved_follower["gripper"]["homing_offset"] == -1442
    saved = json.loads(arm_path.read_text())
    assert saved["joints"][0] == arm["joints"][0]
    assert (saved["joints"][1]["homing_offset"], saved["joints"][1]["zero_tick"],
            saved["joints"][1]["max_tick"]) == (-1442, 1475, 2620)
    assert events[-1] == ("disconnect", {"disable_torque": False})


def test_rehome_failure_restores_homing_and_files(monkeypatch, tmp_path):
    source, arm_path, originals, _, hardware, old, _ = setup_fake(
        monkeypatch, tmp_path, fail_write=True, argv=("--rehome",), endpoints=(4079, 1128), actual=1178)
    with pytest.raises(OSError, match="injected"):
        calibration.main()
    assert hardware == old
    assert (source.read_bytes(), arm_path.read_bytes()) == originals
