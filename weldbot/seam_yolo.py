"""T판 용접선 YOLO-pose 추론 → 끊기지 않는 직선 + 가림 정도(파랑 → 빨강) 표시.

모델(seamdet/tplate_data.py 로 만든 데이터, seamdet/train_tplate.py 로 학습)은 객체 1개(tplate_seam)에
키포인트 2N 개를 낸다.
  - 앞 N 개: 선 위 등간격 위치(k=0 시작=오른쪽 끝 … k=N-1 끝=왼쪽 끝). 가려도 위치를 학습했다.
  - 뒤 N 개: 같은 위치. 그 점의 신뢰도 = '보임 확률'(가린 점은 v=0 으로 학습).
위치는 k 에 대한 1차식 p(k) = a + b·k 로 맞춰서 항상 한 직선으로 잇는다(가린 구간도 이어짐).
가림 정도는 시간 EMA 로 부드럽게 바꿔서, 서서히 가려지면 파랑 → 보라 → 빨강으로 변한다.
검출이 끊기면(판 전체가 가려짐) 마지막 선을 hold_s 동안 유지하면서 전부 빨강 쪽으로 간다.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import os
from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RUNTIME = ROOT / "outputs/yolo_runtime"   # Ultralytics 는 여기에 --target 설치(ACT 환경은 건드리지 않음)
DEFAULT_WEIGHTS = {"top": ROOT / "outputs/seamdet/tplate_top_kobj4/weights/best.pt",
                   "wrist": ROOT / "outputs/seamdet/tplate_wrist/weights/best.pt"}
BLUE = np.array([40, 110, 255], np.float32)   # RGB: 보임
RED = np.array([255, 40, 40], np.float32)     # RGB: 가림


def load_yolo(weights):
    if str(RUNTIME) not in sys.path and RUNTIME.exists():
        sys.path.insert(0, str(RUNTIME))
    os.environ.setdefault("YOLO_OFFLINE", "1")
    from ultralytics import YOLO
    return YOLO(str(weights), task="pose")


def fit_line(xy, w):
    """xy: (N,2) 키포인트, w: (N,) 가중치 → 같은 k 위치의 직선 위 점 (N,2)."""
    n = len(xy)
    k = np.arange(n, dtype=np.float64)
    A = np.stack([np.ones(n), k], 1) * np.sqrt(w)[:, None]
    coef, *_ = np.linalg.lstsq(A, xy * np.sqrt(w)[:, None], rcond=None)
    return np.stack([np.ones(n), k], 1) @ coef


@dataclass
class LineState:
    pts: np.ndarray | None = None       # (N,2) 표시용 직선 위 점(원본 영상 좌표)
    occ: np.ndarray | None = None       # (N,) 0 = 보임 … 1 = 가림 (EMA)
    raw_vis: np.ndarray | None = None   # (N,) 이번 프레임 모델 보임 확률
    conf: float = 0.0
    detected: bool = False
    last_seen: float = 0.0
    infer_ms: float = 0.0
    history: list = field(default_factory=list)


class SeamLineYolo:
    def __init__(self, weights, imgsz=640, conf=0.25, device=None, alpha=0.25, pos_alpha=0.35,
                 hold_s=1.5, jump_px=30.0, vis_hi=0.85, vis_lo=0.35):
        self.model = load_yolo(weights)
        self.imgsz, self.conf = imgsz, conf
        if device is None:
            import torch
            device = 0 if torch.cuda.is_available() else "cpu"
        self.device = device
        self.alpha, self.pos_alpha, self.hold_s, self.jump_px = alpha, pos_alpha, hold_s, jump_px
        # 보임 신뢰도 → 가림 정도 0..1(vis_hi → 0, vis_lo → 1, 가운데 0.6 = 가림 판정). kobj 4 모델 검증: 보이는 점 중앙값 1.0,
        # 가린 점 0.08~0.23. kobj 1 모델은 둘이 0.5~0.99 에 몰려 있었음(가림 경계 1~3점 번짐).
        self.vis_hi, self.vis_lo = vis_hi, vis_lo
        self.n = self.model.model.yaml["kpt_shape"][0] // 2
        self.state = LineState()

    def predict(self, rgb):
        """한 프레임 원시 결과: dict(ok, conf, pts(N,2), vis(N,)) — 상태는 바꾸지 않음."""
        t0 = time.perf_counter()
        r = self.model.predict(rgb[..., ::-1], imgsz=self.imgsz, conf=self.conf, device=self.device,
                               verbose=False, max_det=1)[0]
        ms = (time.perf_counter() - t0) * 1e3
        if r.keypoints is None or len(r.boxes) == 0:
            return {"ok": False, "ms": ms}
        i = int(r.boxes.conf.argmax())
        kp = r.keypoints.data[i].cpu().numpy()          # (2N, 3)
        pos, vis = kp[:self.n], kp[self.n:]
        pts = fit_line(pos[:, :2].astype(np.float64), np.clip(pos[:, 2], 0.05, 1.0))
        return {"ok": True, "conf": float(r.boxes.conf[i]), "pts": pts, "vis": vis[:, 2].astype(np.float64),
                "box": r.boxes.xyxy[i].cpu().numpy(), "ms": ms}

    def occlusion(self, vis):
        return np.clip((self.vis_hi - np.asarray(vis)) / (self.vis_hi - self.vis_lo), 0.0, 1.0)

    def update(self, rgb, now=None):
        now = time.monotonic() if now is None else now
        d = self.predict(rgb)
        s = self.state
        s.infer_ms = d["ms"]
        if d["ok"]:
            occ_now = self.occlusion(d["vis"])
            if s.pts is None or np.abs(d["pts"] - s.pts).max() > self.jump_px:
                s.pts, s.occ = d["pts"], occ_now        # 처음이거나 판이 옮겨짐 → 바로 맞춤
            else:
                s.pts = (1 - self.pos_alpha) * s.pts + self.pos_alpha * d["pts"]
                s.occ = (1 - self.alpha) * s.occ + self.alpha * occ_now
            s.raw_vis, s.conf, s.detected, s.last_seen = d["vis"], d["conf"], True, now
        else:
            s.detected = False
            if s.pts is not None and now - s.last_seen <= self.hold_s:
                s.occ = (1 - self.alpha) * s.occ + self.alpha * 1.0   # 판 전체가 안 보임 → 서서히 빨강
            elif s.pts is not None and now - s.last_seen > self.hold_s:
                s.pts = s.occ = None
        return s


def occ_color(o):
    o = float(np.clip(o, 0, 1))
    return tuple(int(v) for v in (1 - o) * BLUE + o * RED)


def draw(rgb, state, label="", samples=120, thick=5):
    """원본 RGB 복사본에 직선(구간마다 파랑→빨강) + 끝점 + 간단 표시. state.pts 가 없으면 '검출 없음'."""
    out = rgb.copy()
    h, w = out.shape[:2]
    if state.pts is None:
        cv2.putText(out, f"{label} no seam", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2, cv2.LINE_AA)
        return out
    n = len(state.pts)
    t = np.linspace(0, n - 1, samples)
    k0 = np.clip(np.floor(t).astype(int), 0, n - 2)
    f = (t - k0)[:, None]
    p = state.pts[k0] * (1 - f) + state.pts[k0 + 1] * f
    o = state.occ[k0] * (1 - f[:, 0]) + state.occ[k0 + 1] * f[:, 0]
    scale = max(1.0, w / 640)
    tk = int(round(thick * scale))
    poly = np.round(p).astype(np.int32)
    cv2.polylines(out, [poly], False, (0, 0, 0), tk + 4, cv2.LINE_AA)
    for j in range(samples - 1):
        cv2.line(out, tuple(poly[j]), tuple(poly[j + 1]), occ_color((o[j] + o[j + 1]) / 2), tk, cv2.LINE_AA)
    r = int(round(7 * scale))
    cv2.circle(out, tuple(poly[0]), r, occ_color(o[0]), -1, cv2.LINE_AA)        # 시작(오른쪽 끝) = 채운 원
    cv2.circle(out, tuple(poly[0]), r, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.circle(out, tuple(poly[-1]), r, occ_color(o[-1]), 2, cv2.LINE_AA)       # 끝 = 고리
    frac = float(np.mean(o > 0.5))
    txt = f"{label} occluded {frac * 100:3.0f}%  conf {state.conf:.2f}  {state.infer_ms:4.0f} ms"
    if not state.detected:
        txt += "  (hold)"
    cv2.putText(out, txt, (10, int(28 * scale)), cv2.FONT_HERSHEY_SIMPLEX, 0.6 * scale, (0, 0, 0), int(4 * scale), cv2.LINE_AA)
    cv2.putText(out, txt, (10, int(28 * scale)), cv2.FONT_HERSHEY_SIMPLEX, 0.6 * scale, (255, 255, 255), max(1, int(1.5 * scale)), cv2.LINE_AA)
    # 범례: 파랑(보임) → 빨강(가림)
    bw, bh, x0, y0 = int(140 * scale), int(10 * scale), w - int(160 * scale), int(16 * scale)
    for x in range(bw):
        cv2.line(out, (x0 + x, y0), (x0 + x, y0 + bh), occ_color(x / (bw - 1)), 1)
    cv2.rectangle(out, (x0, y0), (x0 + bw, y0 + bh), (255, 255, 255), 1)
    return out
