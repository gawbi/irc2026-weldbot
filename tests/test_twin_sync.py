"""E55c: 인식 → 트윈 동기화 — 검출 용접선(잡음 0.5 mm)에서 공작물 종류·위치·각도 복원."""
import numpy as np
import pytest

from weldbot.scene import make_workpiece
from weldbot.twin_sync import estimate_workpiece, needs_sync


@pytest.mark.parametrize("kind", ["fillet", "butt", "lap", "circle"])
def test_estimate_recovers_pose(kind):
    rng = np.random.default_rng(1)
    for _ in range(5):
        x0, y0 = 0.27 + rng.uniform(-0.02, 0.02), rng.uniform(-0.02, 0.02)
        yaw = 0.0 if kind == "circle" else rng.uniform(-15, 15)
        wp = make_workpiece(kind, x0, y0, yaw)
        s = wp.seams[0]
        P = np.asarray(s.points) + rng.normal(0, 0.0005, (len(s.points), 3))
        # 검출 직선은 CAD 용접선보다 길게 나온다(판 모서리 전체) — 끝점을 15 mm 늘려도 동기화돼야 함
        if len(P) == 2:
            d = (P[1] - P[0]) / np.linalg.norm(P[1] - P[0])
            P = np.array([P[0] - 0.0075 * d, P[1] + 0.0075 * d])
        e = estimate_workpiece(s.joint_type, P, circular=(kind == "circle"))
        assert e["kind"] == kind
        assert np.hypot(e["x0"] - x0, e["y0"] - y0) < 0.002
        assert abs(e["yaw_deg"] - yaw) < 1.5
        assert e["resid_mm"] < 1.0
        assert not needs_sync(wp, e)


def test_needs_sync_on_kind_or_pose_change():
    wp = make_workpiece("fillet")
    assert needs_sync(wp, {"kind": "lap", "x0": 0.27, "y0": 0.0, "yaw_deg": 0.0})
    assert needs_sync(wp, {"kind": "fillet", "x0": 0.275, "y0": 0.0, "yaw_deg": 0.0})
    assert needs_sync(wp, {"kind": "fillet", "x0": 0.27, "y0": 0.0, "yaw_deg": 4.0})


def test_implausible_pose_is_not_synced():
    """리뷰 #7: 직선 resid 는 구조상 ≈0 → 지그 범위라는 독립 기준으로 오검출(먼 곳의 선·90° 회전)을 거른다."""
    from weldbot.twin_sync import plausible
    ok, _ = plausible({"kind": "fillet", "x0": 0.27, "y0": 0.0, "yaw_deg": 5.0, "resid_mm": 0.0})
    assert ok
    assert not plausible({"kind": "fillet", "x0": 0.45, "y0": 0.0, "yaw_deg": 0.0, "resid_mm": 0.0})[0]
    assert not plausible({"kind": "lap", "x0": 0.27, "y0": 0.0, "yaw_deg": 88.0, "resid_mm": 0.0})[0]
