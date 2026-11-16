"""ActionSmoother (scripts/rollout_lerobot.py): laser-on moving average on the ACT goals."""
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
R = pytest.importorskip("rollout_lerobot")

ON, OFF = 10.0, 60.0   # gripper % (laser button pressed below 17)


def act(x, grip):
    return {"shoulder_pan.pos": x, "elbow_flex.pos": -x, "gripper.pos": grip}


def test_off_passes_through_and_gripper_never_filtered():
    sm = R.ActionSmoother("ma", window=10, scope="laser")
    assert sm(act(5.0, OFF)) == act(5.0, OFF)
    out = sm(act(5.0, ON))
    assert out == act(5.0, ON)                       # starts from the raw goal: no step at laser on
    out = sm(act(15.0, ON))
    assert out["gripper.pos"] == ON


def test_ma_spreads_a_chunk_step_over_the_window():
    sm = R.ActionSmoother("ma", window=10, ramp_s=0.0)
    for _ in range(10):
        sm(act(0.0, ON))
    outs = [sm(act(8.0, ON))["shoulder_pan.pos"] for _ in range(10)]
    steps = [b - a for a, b in zip([0.0] + outs, outs)]
    assert max(steps) == pytest.approx(0.8) and outs[-1] == pytest.approx(8.0)
    assert outs[0] == pytest.approx(0.8)             # elbow is filtered the same way (sign flipped)


def test_ema_and_fade_out_after_laser_off():
    sm = R.ActionSmoother("ema", tau_s=0.15, ramp_s=0.1, scope="laser")   # fade 3 steps at 30 fps
    sm(act(0.0, ON))
    for _ in range(3):
        sm(act(0.0, ON))
    first = sm(act(10.0, ON))["shoulder_pan.pos"]
    assert first == pytest.approx(10.0 * sm.alpha, rel=1e-6) and 0.15 < sm.alpha < 0.25
    outs = [sm(act(10.0, OFF))["shoulder_pan.pos"] for _ in range(4)]
    assert outs[-1] == 10.0 and sm.f is None          # back to raw, filter reset
    assert all(a <= b for a, b in zip(outs, outs[1:]))  # fades in one direction, no step back


def test_scope_all_filters_with_laser_off_and_bypass_fades_out():
    returning = [False]
    sm = R.ActionSmoother("ma", window=10, ramp_s=0.0, scope="all", bypass=lambda: returning[0])
    for _ in range(10):
        sm(act(0.0, OFF))
    assert sm(act(10.0, OFF))["shoulder_pan.pos"] == pytest.approx(1.0)   # filtered without the laser
    returning[0] = True                                                     # walking home: no lag
    assert sm(act(20.0, OFF))["shoulder_pan.pos"] == 20.0 and sm.f is None


def test_scope_laser_keeps_old_behaviour():
    sm = R.ActionSmoother("ma", window=10, scope="laser")
    assert sm(act(5.0, OFF)) == act(5.0, OFF) and sm.f is None
