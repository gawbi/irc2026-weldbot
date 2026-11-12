"""rollout_lerobot.install_laser_stop: end the run 1 s after the N-th laser release (11-12)."""
import sys
import threading
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
R = pytest.importorskip("rollout_lerobot")
from lerobot.rollout.strategies.core import RolloutStrategy  # noqa: E402
from lerobot_robot_so102 import SO102Follower  # noqa: E402


class _NS:
    pass


@pytest.fixture
def run(monkeypatch):
    clock = {"t": 0.0}
    monkeypatch.setattr(R.time, "monotonic", lambda: clock["t"])
    monkeypatch.setattr(SO102Follower, "send_action", lambda robot, action: action)
    monkeypatch.setattr(RolloutStrategy, "_init_engine", lambda self, ctx: None)

    def go(presses, gripper, after_s=1.0, fps=30):
        report, event = {}, threading.Event()
        R.install_laser_stop(presses, after_s, report)
        ctx = _NS()
        ctx.runtime = _NS()
        ctx.runtime.shutdown_event = event
        RolloutStrategy._init_engine(None, ctx)
        for i, g in enumerate(gripper):
            clock["t"] = i / fps
            SO102Follower.send_action(None, {"gripper.pos": g})
            if event.is_set():
                return i / fps, report
        return None, report
    return go


def seq(*parts, fps=30):
    """parts: (seconds, gripper %) ..."""
    return [g for s, g in parts for _ in range(round(s * fps))]


def test_tplate_stops_one_second_after_release(run):
    stop, rep = run(1, seq((5, 60), (20, 0), (10, 60)))
    assert stop == pytest.approx(26.0, abs=0.05)
    assert len(rep["presses"]) == 1


def test_corner3_waits_for_second_release(run):
    stop, rep = run(2, seq((5, 60), (14, 0), (8, 60), (15, 0), (10, 60)))
    assert stop == pytest.approx(43.0, abs=0.05)
    assert [p["length_s"] for p in rep["presses"]] == pytest.approx([14, 15], abs=0.05)


def test_short_blip_and_short_gap_are_not_extra_presses(run):
    # 0.5 s blip, 0.1 s open, real press with a 0.2 s opening in the middle, then a second press
    g = seq((5, 60), (0.5, 0), (0.1, 60), (7, 0), (0.2, 60), (7, 0), (8, 60), (15, 0), (10, 60))
    stop, rep = run(2, g)
    assert len(rep["presses"]) == 2
    assert stop == pytest.approx(5 + 0.5 + 0.1 + 7 + 0.2 + 7 + 8 + 15 + 1, abs=0.05)


def test_no_release_never_stops(run):
    stop, rep = run(1, seq((5, 60), (30, 0)))
    assert stop is None and "presses" not in rep


def test_presses_from_dataset_name():
    assert R.laser_presses_for("real_tplate_v4_mark") == 1
    assert R.laser_presses_for("real_corner3_v4_cut") == 2
    assert R.laser_presses_for("mtest") == 0
