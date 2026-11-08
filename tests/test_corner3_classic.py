"""seamdet.corner3_classic: 실물 상단 프레임 1장과 그 변형으로 3점 검출을 확인한다."""
from pathlib import Path

import cv2
import numpy as np
import pytest

from seamdet import corner3_classic as c3

FRAME = Path(__file__).parent / "data/corner3_top_real_20261107.jpg"
# 같은 프레임에서 확대 이미지로 확인한 바닥 안쪽 꼭짓점 [P1, P2, P3] (px)
REF = np.array([[182.6, 251.7], [288.6, 361.1], [413.2, 234.3]])


@pytest.fixture(scope="module")
def frame():
    im = cv2.imread(str(FRAME))
    assert im is not None
    return im


def _match(points, expected):
    return min(np.linalg.norm(points - expected, axis=1).max(),
               np.linalg.norm(points[::-1] - expected, axis=1).max())


def test_real_frame(frame):
    r = c3.detect(frame)
    assert r is not None and r.checks["ok"]
    assert _match(r.points, REF) < 1.5
    assert 80 < r.checks["corner_angle_deg"] < 100


@pytest.mark.parametrize("ang,shift,scale,gain", [
    (-60, (0, 0), 1.0, 1.0), (30, (-80, 40), 0.8, 0.75), (90, (90, -30), 1.15, 1.25), (-10, (60, 20), 1.0, 0.8)])
def test_moved_frame(frame, ang, shift, scale, gain):
    H, W = frame.shape[:2]
    M = cv2.getRotationMatrix2D((W / 2, H / 2), ang, scale)
    M[:, 2] += shift
    w = cv2.warpAffine(frame, M, (W, H), borderValue=(20, 20, 20))
    w = np.clip(w.astype(float) * gain, 0, 255).astype(np.uint8)
    r = c3.detect(w)
    assert r is not None
    assert _match(r.points, np.c_[REF, np.ones(3)] @ M.T) < 2.5


def test_no_jig_returns_none(frame):
    assert c3.detect(np.full_like(frame, 30)) is None
    # 지그를 가린 장면: 추측값을 내면 안 된다
    hidden = frame.copy()
    hidden[100:420, 100:500] = 25
    assert c3.detect(hidden) is None


def test_robot_occluding_endpoint_is_rejected():
    """그리퍼가 P3 를 가린 실물 장면: 모양 검사는 통과하지만 끝점이 약 15 px 틀리므로 거부해야 한다."""
    im = cv2.imread(str(Path(__file__).parent / "data/corner3_top_occluded_20261107.jpg"))
    assert c3.detect(im) is None
    r = c3.detect(im, debug=True)
    assert r is not None and r.checks["robot_clearance_px"] < 10


def test_thin_wall_side():
    """아래 용접선이 화면 중심 가까이 지나 벽이 약 9 px 띠로만 보이는 실물 장면(pos05)."""
    im = cv2.imread(str(Path(__file__).parent / "data/corner3_top_thinwall_20261107.jpg"))
    r = c3.detect(im)
    assert r is not None and r.checks["thin_wall_side"]
    # 10배 확대로 확인: x=320 에서 바닥(약 248) → 벽 띠(약 230) 경계 y≈266, 띠 → 배경 y≈276.
    # 검출 용접선은 x=320 에서 y≈268.8 (약 3 px 안). 기준점은 그 확인 뒤의 검출값.
    assert _match(r.points, np.array([[247.1, 251.1], [394.8, 287.0], [435.7, 126.0]])) < 1.0
    P1, P2 = r.points[0], r.points[1]
    y320 = P1[1] + (320 - P1[0]) * (P2[1] - P1[1]) / (P2[0] - P1[0])
    assert 264 <= y320 <= 270
