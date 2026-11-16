"""weldbot.light_match: 위치별 조명 차를 배율 지도로 되돌리는지 (11-12)."""
import numpy as np

from weldbot import light_match as L


def _scene(seed=0):
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:480, 0:640]
    base = 90 + 40 * np.sin(xx / 37.0) * np.cos(yy / 53.0) + rng.normal(0, 3, (480, 640))  # 질감
    return np.repeat(np.clip(base, 0, 255)[..., None], 3, 2).astype(np.uint8)


def test_smooth_lighting_change_is_undone():
    ref = _scene()
    xx = np.mgrid[0:480, 0:640][1]
    light = 0.95 - 0.25 * xx / 640.0  # 오른쪽으로 갈수록 최대 30% 어두움
    cur = np.clip(ref * light[..., None], 0, 255).astype(np.uint8)
    static = np.ones((480, 640), bool)
    gain, info = L.fit_gain(ref, static, cur)
    assert info["ok"]
    before = np.abs(L.luma(cur) - L.luma(ref)).mean()
    after = np.abs(L.luma(L.apply(cur, gain)) - L.luma(ref)).mean()
    assert before > 15 and after < 4


def test_new_object_does_not_bend_the_gain():
    ref = _scene(1)
    cur = (ref * 0.9).astype(np.uint8)
    cur[200:260, 300:360] = 250  # 새로 놓인 밝은 물체
    gain, _ = L.fit_gain(ref, np.ones((480, 640), bool), cur)
    assert abs(float(np.median(gain[200:260, 300:360])) - 1 / 0.9) < 0.06


def test_too_little_background_keeps_image():
    ref = _scene(2)
    gain, info = L.fit_gain(ref, np.zeros((480, 640), bool), ref)
    assert not info["ok"] and np.allclose(gain, 1.0)


def test_raw_dataset_strips_mark_and_cut(tmp_path, monkeypatch):
    for name in ("real_x", "real_x_mark", "real_x_cut"):
        (tmp_path / "datasets" / name / "meta").mkdir(parents=True)
        (tmp_path / "datasets" / name / "meta/info.json").write_text("{}")
    monkeypatch.setattr(L, "ROOT", tmp_path)
    assert L.raw_dataset("real_x_mark") == "real_x"
    assert L.raw_dataset("real_x_cut") == "real_x"
    assert L.raw_dataset("real_y_mark") == "real_y_mark"


def test_color_cast_is_undone_top_and_wrist():
    ref = _scene(3)
    cur = np.clip(ref * np.array([0.9, 1.0, 1.1]), 0, 255).astype(np.uint8)  # 붉은기 빠지고 푸르게
    static = np.ones((480, 640), bool)
    for spatial in (True, False):
        gain, info = L.fit(ref, static, cur, spatial)
        assert info["ok"]
        out = L.apply(cur, gain).astype(np.float32).mean((0, 1))
        assert np.abs(out - ref.astype(np.float32).mean((0, 1))).max() < 2.0


def test_wrist_without_shared_background_is_left_alone():
    ref, other = _scene(4), _scene(5)[::-1]
    static = np.zeros((480, 640), bool)
    static[:10] = True  # 배경 2% < MIN_VALID
    gain, info = L.fit(ref, static, other, spatial=False)
    assert not info["ok"]
