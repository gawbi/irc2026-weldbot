"""weldbot.seam_endpoint: YOLO 끝점 검출기(좌표 변환·클래스 선택)와 seam_features.json 호환(GPU·모델 없이)."""
import json

import numpy as np
import pytest

from weldbot import seam_endpoint as se


class FakeTracker:
    def __init__(self, name, det):
        self.name, self.det = name, det

    def infer(self, rgb):
        return {"r": None, "ms": 1.0}

    def predict(self, rgb, result=None):
        return self.det


def fake_yolo(dets):
    d = se.YoloSeamDetector.__new__(se.YoloSeamDetector)
    d.weights_pt = se.ROOT / "outputs/seamdet/seam2b_top/weights/last.pt"
    d.weights = d.weights_pt.with_suffix(".engine")
    d.trackers = [FakeTracker(n, x) for n, x in dets]
    d.size, d.cfg = (640, 480), {"min_score": 0.5}
    return d


def line(p0, p1, conf):
    return {"ok": True, "conf": conf, "pts": np.linspace(p0, p1, 11)}


def test_yolo_ends_mapped_to_640x480_and_best_class_wins():
    d = fake_yolo([("tplate_seam", line((856, 642), (400, 642), 0.9)),
                   ("corner3_seam", line((100, 100), (50, 50), 0.6))])
    det = d.detect(np.zeros((960, 1280, 3), np.uint8))   # 2x the 640x480 frame
    assert det["ok"] and det["plate"] == "tplate_seam" and det["score"] == 0.9
    assert det["right"] == pytest.approx((428, 321)) and det["left"] == pytest.approx((200, 321))
    assert d.features(det) == pytest.approx([428 / 640, 321 / 480, 200 / 640, 321 / 480])


def test_yolo_miss_is_not_ok():
    det = fake_yolo([("tplate_seam", {"ok": False, "ms": 1.0})]).detect(np.zeros((480, 640, 3), np.uint8))
    assert not det["ok"] and det["plate"] is None


def test_tracker_keeps_last_yolo_detection_on_miss():
    good = line((428, 321), (200, 321), 0.98)
    d = fake_yolo([("tplate_seam", good)])
    t = se.SeamTracker(d, every_s=0.0)
    img = np.zeros((480, 640, 3), np.uint8)
    first = t.update(img)
    d.trackers[0].det = {"ok": False, "ms": 1.0}   # arm hides the plate
    assert t.update(img) is first


def test_sidecar_round_trip_and_old_files_mean_template(tmp_path):
    y = se.sidecar(True, False, fake_yolo([]))
    assert y == {"marker": True, "state": False, "detector": "yolo",
                 "weights": "outputs/seamdet/seam2b_top/weights/last.pt"}
    t = se.SeamDetector.__new__(se.SeamDetector)
    assert se.sidecar(True, True, t) == {"marker": True, "state": True, "detector": "template"}
    old = tmp_path / "seam_features.json"
    old.write_text(json.dumps({"marker": True, "state": False}))   # recorded before 2026-11-11
    assert se.read_sidecar(old)["detector"] == "template"


def test_make_detector_rejects_unknown():
    with pytest.raises(ValueError):
        se.make_detector("sift")
