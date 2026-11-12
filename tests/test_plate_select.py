from weldbot.plate_select import decide


def d(plate, score=0.95):
    return {"ok": plate is not None, "plate": plate, "score": score}


def test_clear_tplate():
    out = decide([d("tplate_seam")] * 8, 8, 6, 0.8)
    assert out["plate"] == "tplate_seam" and out["conf"] == 0.95


def test_corner_with_two_missed_frames():
    out = decide([d("corner3_seam")] * 6 + [d(None)] * 2, 8, 6, 0.8)
    assert out["plate"] == "corner3_seam"


def test_occluded_refuses():
    out = decide([d("tplate_seam")] * 5 + [d(None)] * 3, 8, 6, 0.8)
    assert out["plate"] is None and "가리" in out["reason"]


def test_mixed_refuses():
    out = decide([d("tplate_seam")] * 7 + [d("corner3_seam")], 8, 6, 0.8)
    assert out["plate"] is None and "섞여" in out["reason"]


def test_low_conf_refuses():
    out = decide([d("corner3_seam", 0.6)] * 8, 8, 6, 0.8)
    assert out["plate"] is None and "신뢰도" in out["reason"]
