"""SeamLineYolo 가림 래치: 한 번 빨강이 된 점은 다시 보여도 빨강 유지, reset/판 이동이면 새로 시작."""
import numpy as np

from weldbot.seam_yolo import LineState, SeamLineYolo

PTS = np.stack([np.linspace(0, 100, 5), np.zeros(5)], 1)


def make(latch):
    m = SeamLineYolo.__new__(SeamLineYolo)   # 모델 로드 없이 상태 로직만
    m.alpha, m.pos_alpha, m.hold_s, m.jump_px, m.vis_hi, m.vis_lo, m.latch = 0.25, 0.35, 1.5, 30.0, 0.85, 0.35, latch
    m.state = LineState()
    return m


def feed(m, vis, t, ok=True, pts=PTS):
    m.predict = lambda rgb: {"ok": ok, "ms": 1.0, "conf": 0.9, "pts": pts, "vis": np.asarray(vis, float)}
    return m.update(None, now=t / 30).occ


def run(m):
    for t in range(40):
        o = feed(m, [1, 1, 0.1, 1, 1] if 5 <= t < 20 else [1] * 5, t)
    return o


def test_latch_keeps_red():
    m = make(True)
    o = run(m)
    assert o[2] > 0.9 and o[[0, 1, 3, 4]].max() < 0.01
    # 검출이 한 프레임 끊겨도 래치엔 안 쌓인다
    feed(m, [1] * 5, 40, ok=False)
    assert m.state.latched[[0, 1, 3, 4]].max() < 0.01
    m.reset()
    assert feed(m, [1] * 5, 41).max() < 0.01


def test_plate_moved_resets_latch():
    m = make(True)
    run(m)
    assert feed(m, [1] * 5, 40, pts=PTS + 100).max() < 0.01


def test_no_latch_recovers():
    assert run(make(False)).max() < 0.01
