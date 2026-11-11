"""T-plate seam endpoints from the top camera, and the two policy inputs built from them.

Detection: the T-plate seen from the fixed top camera is a bright bar (top edge of the vertical
plate) on a light rectangle (base plate); the pin jig only allows one orientation, so a template
match gives the plate position and the bar ends follow from fixed template offsets
(config/seam_tplate.json). On real_tplate_v1 frame 0 of all 29 demos it matched with score
0.78-1.0, and the laser-on point sat 15-35 px left of / 8 px above the detected right end.

Policy inputs (both added in SO102Follower.get_observation, so recording and rollout match):
  A. marker: draw the two ends on the top image (start = right end, filled; end = left end, ring)
  B. state: append [right_u, right_v, left_u, left_v] (pixels / image size, 0..1) to the joint
     state as four extra float features seam_right_u.pos ... -> observation.state is 11-dim.
A tracker keeps the last good detection while the arm hides the plate (score drop) and accepts a
new plate position only after it is seen in 3 consecutive checks, so a moved plate is picked up
during the reset but a passing arm does not shift the features.
"""
from __future__ import annotations

import json
from pathlib import Path
import threading
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config/seam_tplate.json"
STATE_KEYS = ("seam_right_u", "seam_right_v", "seam_left_u", "seam_left_v")
START_COLOR = (255, 0, 255)  # RGB magenta
END_COLOR = (0, 255, 255)    # RGB cyan


class SeamDetector:
    def __init__(self, config=CONFIG):
        self.cfg = json.loads(Path(config).read_text())
        tpl = cv2.imread(str(ROOT / self.cfg["template"]), cv2.IMREAD_GRAYSCALE)
        if tpl is None:
            raise FileNotFoundError(self.cfg["template"])
        self.template = tpl
        self.size = tuple(self.cfg["image_size"])

    def detect(self, rgb):
        """rgb: HxWx3 uint8 top-camera frame (640x480). Returns dict(right, left, score, ok)."""
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY) if rgb.ndim == 3 else rgb
        if (gray.shape[1], gray.shape[0]) != self.size:
            gray = cv2.resize(gray, self.size, interpolation=cv2.INTER_AREA)
        result = cv2.matchTemplate(gray, self.template, cv2.TM_CCOEFF_NORMED)
        _, score, _, (x, y) = cv2.minMaxLoc(result)
        right = (x + self.cfg["right"][0], y + self.cfg["right"][1])
        left = (x + self.cfg["left"][0], y + self.cfg["left"][1])
        return {"right": right, "left": left, "score": float(score), "ok": score >= self.cfg["min_score"]}

    def features(self, det):
        w, h = self.size
        return [det["right"][0] / w, det["right"][1] / h, det["left"][0] / w, det["left"][1] / h]


def draw_marker(rgb, det, size=(640, 480)):
    """Draw seam ends onto a copy of the top image (A). Coordinates are in the 640x480 frame."""
    out = rgb.copy()
    sx, sy = out.shape[1] / size[0], out.shape[0] / size[1]
    r = (int(round(det["right"][0] * sx)), int(round(det["right"][1] * sy)))
    l = (int(round(det["left"][0] * sx)), int(round(det["left"][1] * sy)))
    cv2.circle(out, r, 6, START_COLOR, -1, cv2.LINE_AA)
    cv2.circle(out, l, 6, END_COLOR, 2, cv2.LINE_AA)
    return out


class SeamTracker:
    """Hold the last trusted detection; re-detect at most every `every_s`."""

    def __init__(self, detector=None, every_s=0.5, confirm=3, move_px=6.0):
        self.detector = detector or SeamDetector()
        self.every_s, self.confirm, self.move_px = every_s, confirm, move_px
        self.current, self.pending, self.count, self.last_check = None, None, 0, 0.0
        self.lock = threading.Lock()

    def update(self, rgb, force=False):
        now = time.monotonic()
        with self.lock:
            if not force and self.current is not None and now - self.last_check < self.every_s:
                return self.current
            self.last_check = now
            det = self.detector.detect(rgb)
            if not det["ok"]:
                return self.current
            if self.current is None or force:
                self.current = det
                return det
            moved = np.hypot(det["right"][0] - self.current["right"][0], det["right"][1] - self.current["right"][1])
            if moved < self.move_px:
                self.current = {**det, "right": self.current["right"], "left": self.current["left"]}
                self.pending, self.count = None, 0
            elif self.pending is not None and np.hypot(det["right"][0] - self.pending["right"][0],
                                                       det["right"][1] - self.pending["right"][1]) < self.move_px:
                self.count += 1
                if self.count >= self.confirm:
                    self.current, self.pending, self.count = det, None, 0
            else:
                self.pending, self.count = det, 1
            return self.current


def install(marker=True, state=True, role="top"):
    """Patch SO102Follower so its observation carries the seam inputs (A marker / B state).
    Must be installed identically for recording and for rollout of a policy trained on that data."""
    from lerobot_robot_so102 import SO102Follower
    if not (marker or state):
        return None
    tracker = SeamTracker()
    import functools
    descriptor = next(c.__dict__["observation_features"] for c in SO102Follower.__mro__
                      if "observation_features" in c.__dict__)
    base_features = descriptor.func if isinstance(descriptor, functools.cached_property) else descriptor.fget
    original_get = SO102Follower.get_observation

    def observation_features(self):
        feats = dict(base_features(self))
        if state:
            feats.update({f"{k}.pos": float for k in STATE_KEYS})
        return feats

    def get_observation(self):
        obs = original_get(self)
        image = obs.get(role)
        det = tracker.update(image) if image is not None else tracker.current
        if det is None:
            raise RuntimeError("상단 카메라에서 T판 용접선을 찾지 못함 — 판 위치·조명·카메라 확인")
        if marker and image is not None:
            obs[role] = draw_marker(image, det)
        if state:
            obs.update({f"{k}.pos": v for k, v in zip(STATE_KEYS, tracker.detector.features(det))})
        return obs

    SO102Follower.observation_features = property(observation_features)
    SO102Follower.get_observation = get_observation
    return tracker
