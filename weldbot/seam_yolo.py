"""T판 용접선 YOLO-pose 추론 → 끊기지 않는 직선 + 가림 정도(파랑 → 빨강) 표시.

모델(seamdet/tplate_data.py 로 만든 데이터, seamdet/train_tplate.py 로 학습)은 객체 1개(tplate_seam)에
키포인트 2N 개를 낸다.
  - 앞 N 개: 선 위 등간격 위치(k=0 시작=오른쪽 끝 … k=N-1 끝=왼쪽 끝). 가려도 위치를 학습했다.
  - 뒤 N 개: 같은 위치. 그 점의 신뢰도 = '보임 확률'(가린 점은 v=0 으로 학습).
위치는 k 에 대한 1차식 p(k) = a + b·k 로 맞춰서 항상 한 직선으로 잇는다(가린 구간도 이어짐).
가림 정도는 시간 EMA 로 부드럽게 바꿔서, 서서히 가려지면 파랑 → 보라 → 빨강으로 변한다.
검출이 끊기면(판 전체가 가려짐) 마지막 선을 hold_s 동안 유지하면서 전부 빨강 쪽으로 간다.
latch=True 면 점마다 '지금까지 가장 많이 가려진 정도'를 유지한다(한 번 빨강이 되면 계속 빨강).
래치는 검출된 프레임으로만 올라가고(검출이 잠깐 끊긴 프레임은 안 쌓임), 판이 옮겨지거나(jump_px)
hold_s 넘게 안 보이거나 reset() 을 부르면 처음(파랑)부터 다시 시작한다.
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
TRT_RUNTIME = ROOT / "outputs/trt_runtime"   # TensorRT 11 + onnx, --target 설치(docs/YOLO_TENSORRT.md)
# 상단: 선의 양 끝 = 바닥판 옆변과 만나는 점(seamdet.tplate_data.clip_to_plate, 데이터 datasets/tplate_yolo_clip).
# best.pt 가 아니라 last.pt: 검증 mAP 가 0.995 로 붙어 있어 best 는 초반 에포크가 잡힌다(검증은 last 가 더 좋음).
# 이전 모델(선 끝 = 세로판 윗변 끝, 판 밖으로 9~19 px): outputs/seamdet/tplate_top_kobj4/weights/best.pt
DEFAULT_WEIGHTS = {"top": ROOT / "outputs/seamdet/tplate_top_clip2/weights/last.pt",
                   "wrist": ROOT / "outputs/seamdet/tplate_wrist/weights/best.pt"}
BLUE = np.array([40, 110, 255], np.float32)   # RGB: 보임
RED = np.array([255, 40, 40], np.float32)     # RGB: 가림


def prefer_engine(weights):
    """.pt 옆에 TensorRT 엔진(같은 이름 .engine, scripts/export_seam_trt.py)이 있고 .pt 보다 새것이면 엔진 경로, 아니면 그대로.
    .pt 를 다시 학습했는데 엔진을 안 만들었으면(엔진이 더 오래됨) .pt 를 쓴다. WELDBOT_SEAM_ENGINE=0 이면 항상 .pt."""
    p = Path(weights)
    e = p.with_suffix(".engine")
    if (p.suffix == ".pt" and os.environ.get("WELDBOT_SEAM_ENGINE", "1") != "0" and e.exists()
            and (TRT_RUNTIME / "tensorrt").exists() and (not p.exists() or e.stat().st_mtime >= p.stat().st_mtime)):
        return e
    return p


def load_yolo(weights):
    if str(RUNTIME) not in sys.path and RUNTIME.exists():
        sys.path.insert(0, str(RUNTIME))
    if Path(weights).suffix == ".engine" and str(TRT_RUNTIME) not in sys.path:
        sys.path.append(str(TRT_RUNTIME))  # 맨 뒤: 여기 있는 onnx·protobuf 등이 .venv 패키지를 가리지 않게
    os.environ.setdefault("YOLO_OFFLINE", "1")
    from ultralytics import YOLO
    return YOLO(str(weights), task="pose")


def kpt_count(model, device=None):
    """선 하나의 키포인트 수 N(모델 kpt_shape[0] = 위치 N + 보임 N). .pt 는 모델 yaml, .engine/.onnx 는 내보낼 때 넣은 메타데이터.
    내보낸 모델은 predict 전까지 predictor 가 없어(names 는 임시 predictor 를 만들고 버림) 빈 영상으로 한 번 돌려 만든다(워밍업 겸)."""
    y = getattr(getattr(model, "model", None), "yaml", None)
    if isinstance(y, dict) and "kpt_shape" in y:
        return y["kpt_shape"][0] // 2
    if model.predictor is None:
        model.predict(np.zeros((64, 64, 3), np.uint8), device=device, verbose=False)
    return model.predictor.model.kpt_shape[0] // 2


def fit_line(xy, w):
    """xy: (N,2) 키포인트, w: (N,) 가중치 → 같은 k 위치의 직선 위 점 (N,2)."""
    n = len(xy)
    k = np.arange(n, dtype=np.float64)
    A = np.stack([np.ones(n), k], 1) * np.sqrt(w)[:, None]
    coef, *_ = np.linalg.lstsq(A, xy * np.sqrt(w)[:, None], rcond=None)
    return np.stack([np.ones(n), k], 1) @ coef


def fit_v(xy, w):
    """corner3 안쪽 V: k=0..m 은 왼쪽 선(왼쪽 끝→모서리), k=m..2m 은 오른쪽 선(모서리→오른쪽 끝), m = N//2.
    두 직선을 따로 맞추고 모서리 = 두 직선의 교점(평행에 가까우면 두 선의 모서리 평균) → 같은 k 위치의 점들."""
    n = len(xy)
    m = n // 2
    a = fit_line(xy[:m + 1], w[:m + 1])
    b = fit_line(xy[m:], w[m:])
    d1, d2 = a[-1] - a[0], b[-1] - b[0]
    M = np.array([d1, -d2]).T
    if abs(np.linalg.det(M)) > 1e-6 * (np.linalg.norm(d1) * np.linalg.norm(d2) + 1e-9):
        t = np.linalg.solve(M, b[0] - a[0])
        corner = a[0] + d1 * t[0]
    else:
        corner = (a[-1] + b[0]) / 2
    left, right = a[0], b[-1]
    return np.array([left + (corner - left) * k / m for k in range(m)] +
                    [corner + (right - corner) * k / (n - 1 - m) for k in range(n - m)])


@dataclass
class LineState:
    pts: np.ndarray | None = None       # (N,2) 표시용 직선 위 점(원본 영상 좌표)
    occ: np.ndarray | None = None       # (N,) 0 = 보임 … 1 = 가림 (표시값: EMA, 래치면 max(래치, EMA))
    ema: np.ndarray | None = None       # (N,) 가림 EMA(래치 없이 지금 상태)
    latched: np.ndarray | None = None   # (N,) 검출 프레임 EMA 의 누적 최댓값(latch=True 일 때)
    raw_vis: np.ndarray | None = None   # (N,) 이번 프레임 모델 보임 확률
    conf: float = 0.0
    detected: bool = False
    last_seen: float = 0.0
    infer_ms: float = 0.0
    history: list = field(default_factory=list)


class SeamLineYolo:
    def __init__(self, weights, imgsz=640, conf=0.25, device=None, alpha=0.25, pos_alpha=0.35,
                 hold_s=1.5, jump_px=30.0, vis_hi=0.85, vis_lo=0.35, latch=False, cls=None, model=None):
        # cls: 클래스 여러 개인 통합 모델(T판 직선 + corner3 V)에서 이 객체가 따라갈 클래스. model: 이미 읽은 YOLO 공유
        self.model = model if model is not None else load_yolo(weights)
        self.cls = cls
        self.imgsz, self.conf = imgsz, conf
        if device is None:
            import torch
            device = 0 if torch.cuda.is_available() else "cpu"
        self.device = device
        self.alpha, self.pos_alpha, self.hold_s, self.jump_px = alpha, pos_alpha, hold_s, jump_px
        self.latch = latch
        # 보임 신뢰도 → 가림 정도 0..1(vis_hi → 0, vis_lo → 1, 가운데 0.6 = 가림 판정). kobj 4 모델 검증: 보이는 점 중앙값 1.0,
        # 가린 점 0.08~0.23. kobj 1 모델은 둘이 0.5~0.99 에 몰려 있었음(가림 경계 1~3점 번짐).
        self.vis_hi, self.vis_lo = vis_hi, vis_lo
        self.n = kpt_count(self.model, self.device)
        # 모양: 클래스 이름이 corner3_seam 이면 V(두 직선 + 교점), 아니면 한 직선(T판)
        self.name = str(self.model.names.get(0 if cls is None else cls, ""))
        self.shape = "v" if "corner3" in self.name else "line"
        self.state = LineState()

    def infer(self, rgb):
        """YOLO 한 번. 통합 모델이면 클래스가 달라도 겹치는 상자는 높은 쪽만(agnostic NMS, YOLO 기본 기능)."""
        t0 = time.perf_counter()
        multi = len(self.model.names) > 1
        r = self.model.predict(rgb[..., ::-1], imgsz=self.imgsz, conf=self.conf, device=self.device, verbose=False,
                               max_det=8 if multi else 1, agnostic_nms=multi)[0]
        return {"r": r, "ms": (time.perf_counter() - t0) * 1e3}

    def predict(self, rgb, result=None):
        """한 프레임 원시 결과: dict(ok, conf, pts(N,2), vis(N,)) — 상태는 바꾸지 않음.
        result: infer() 결과를 여러 클래스 객체가 나눠 쓸 때(추론 한 번)."""
        res = result if result is not None else self.infer(rgb)
        r, ms = res["r"], res["ms"]
        if r.keypoints is None or len(r.boxes) == 0:
            return {"ok": False, "ms": ms}
        conf = r.boxes.conf.cpu().numpy()
        if self.cls is not None:
            conf = np.where(r.boxes.cls.cpu().numpy().astype(int) == self.cls, conf, -1.0)
        i = int(conf.argmax())
        if conf[i] < 0:
            return {"ok": False, "ms": ms}
        kp = r.keypoints.data[i].cpu().numpy()          # (2N, 3)
        pos, vis = kp[:self.n], kp[self.n:]
        fit = fit_v if self.shape == "v" else fit_line
        pts = fit(pos[:, :2].astype(np.float64), np.clip(pos[:, 2], 0.05, 1.0))
        return {"ok": True, "conf": float(conf[i]), "pts": pts, "vis": vis[:, 2].astype(np.float64),
                "box": r.boxes.xyxy[i].cpu().numpy(), "ms": ms}

    def occlusion(self, vis):
        return np.clip((self.vis_hi - np.asarray(vis)) / (self.vis_hi - self.vis_lo), 0.0, 1.0)

    def reset(self):
        """래치·선 상태를 지운다(다음 검출부터 다시 파랑으로 시작)."""
        self.state = LineState()

    def update(self, rgb, now=None, result=None):
        now = time.monotonic() if now is None else now
        d = self.predict(rgb) if result is None else self.predict(rgb, result)   # 한 인자 호출도 유지(테스트가 predict 를 바꿔 끼움)
        s = self.state
        s.infer_ms = d["ms"]
        if d["ok"]:
            occ_now = self.occlusion(d["vis"])
            if s.pts is None or np.abs(d["pts"] - s.pts).max() > self.jump_px:
                s.pts, s.ema, s.latched = d["pts"], occ_now, None   # 처음이거나 판이 옮겨짐 → 바로 맞춤, 래치도 새로
            else:
                s.pts = (1 - self.pos_alpha) * s.pts + self.pos_alpha * d["pts"]
                s.ema = (1 - self.alpha) * s.ema + self.alpha * occ_now
            if self.latch:
                s.latched = s.ema.copy() if s.latched is None else np.maximum(s.latched, s.ema)
            s.raw_vis, s.conf, s.detected, s.last_seen = d["vis"], d["conf"], True, now
        else:
            s.detected = False
            if s.pts is not None and now - s.last_seen <= self.hold_s:
                s.ema = (1 - self.alpha) * s.ema + self.alpha * 1.0   # 판 전체가 안 보임 → 서서히 빨강(래치엔 안 쌓음)
            elif s.pts is not None and now - s.last_seen > self.hold_s:
                s.pts = s.ema = s.latched = None
        if s.ema is None:
            s.occ = None
        else:
            s.occ = s.ema if s.latched is None else np.maximum(s.latched, s.ema)
        return s


def trackers(weights, **kw):
    """가중치 하나 → 따라갈 객체 목록. 클래스 1개면 [SeamLineYolo], 통합 모델이면 클래스마다 하나씩(YOLO 는 공유).
    여러 개일 때는 trackers[0].infer(rgb) 한 번 한 결과를 각 객체의 update(rgb, result=...) 에 넘긴다."""
    first = SeamLineYolo(weights, cls=None, **kw)
    if len(first.model.names) == 1:
        return [first]
    return [SeamLineYolo(weights, cls=c, model=first.model, **kw) for c in sorted(first.model.names)]


def occ_color(o):
    o = float(np.clip(o, 0, 1))
    return tuple(int(v) for v in (1 - o) * BLUE + o * RED)


def draw(rgb, state, label="", samples=120, thick=5, row=0, word="occluded"):
    """원본 RGB 복사본에 직선(구간마다 파랑→빨강) + 끝점 + 간단 표시. state.pts 가 없으면 '검출 없음'.
    row: 글자 줄 번호(모델 여러 개를 한 영상에 겹쳐 그릴 때 글자가 안 겹치게)."""
    out = rgb.copy()
    h, w = out.shape[:2]
    dy = int(row * 26 * max(1.0, w / 640))
    if state.pts is None:
        cv2.putText(out, f"{label} no seam", (10, 28 + dy), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2, cv2.LINE_AA)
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
    txt = f"{label} {word} {frac * 100:3.0f}%  conf {state.conf:.2f}  {state.infer_ms:4.0f} ms"
    if not state.detected:
        txt += "  (hold)"
    cv2.putText(out, txt, (10, int(28 * scale) + dy), cv2.FONT_HERSHEY_SIMPLEX, 0.6 * scale, (0, 0, 0), int(4 * scale), cv2.LINE_AA)
    cv2.putText(out, txt, (10, int(28 * scale) + dy), cv2.FONT_HERSHEY_SIMPLEX, 0.6 * scale, (255, 255, 255), max(1, int(1.5 * scale)), cv2.LINE_AA)
    # 범례: 파랑(보임) → 빨강(가림)
    bw, bh, x0, y0 = int(140 * scale), int(10 * scale), w - int(160 * scale), int(16 * scale)
    for x in range(bw):
        cv2.line(out, (x0 + x, y0), (x0 + x, y0 + bh), occ_color(x / (bw - 1)), 1)
    cv2.rectangle(out, (x0, y0), (x0 + bw, y0 + bh), (255, 255, 255), 1)
    return out

# ---- 레이저 용접 진행(밝아짐 기준): 가림 대신 '레이저 점이 선 위를 지나간 시간'을 쌓아 파랑 → 빨강 ----
# 가림 기준은 공구 몸체가 카메라와 선 사이에 올 때만 빨개져서 corner3 의 한쪽 선(공구가 판 안쪽 위)에선 안 바뀜.
# 레이저 점 = 선 주변 띠(±band px) 안에서 초록 초과량(G - max(R,B), 가우시안 3 px)이 가장 큰 곳(바닥 반사 무시).
def laser_spot(rgb, pts, thr=45.0, band=22):
    f = rgb.astype(np.int16)
    ge = np.clip(f[..., 1] - np.maximum(f[..., 0], f[..., 2]), 0, 255).astype(np.float32)
    ge = cv2.GaussianBlur(ge, (0, 0), 3)
    mask = np.zeros(ge.shape, np.uint8)
    cv2.polylines(mask, [np.round(pts).astype(np.int32)], False, 1, 2 * band)
    ge *= mask
    y, x = np.unravel_index(int(ge.argmax()), ge.shape)
    return (np.array([x, y], float), float(ge[y, x])) if ge[y, x] > thr else (None, float(ge[y, x]))


def resample(P, n=41):
    """꺾인 선(직선·V) 위 등간격 n 점과 누적 길이."""
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    c = np.r_[0, np.cumsum(seg)]
    t = np.linspace(0, c[-1], n)
    return np.stack([np.interp(t, c, P[:, 0]), np.interp(t, c, P[:, 1])], 1), t


class LaserProgress:
    """선 위 점마다 레이저 노출 시간(초)을 시간 기준으로 쌓음(녹화 30 Hz·실행 19~26 Hz 에서 같게).
    level = 노출 / full_s (0 파랑 … 1 빨강). 판이 옮겨지면(점이 jump_px 넘게 이동) 새로 시작."""

    def __init__(self, full_s=0.35, sigma_px=10.0, max_dist=22.0, thr=45.0, n=41, jump_px=30.0):
        self.full_s, self.sigma, self.max_dist, self.thr, self.n, self.jump = full_s, sigma_px, max_dist, thr, n, jump_px
        self.reset()

    def reset(self):
        self.P = self.E = self.last = None

    def update(self, rgb, line_pts, now):
        """→ (점 n×2, level n, 레이저 점 또는 None). 선이 없으면 마지막 값 유지(점 None 이면 None)."""
        dt = 0.0 if self.last is None else float(np.clip(now - self.last, 0.0, 0.2))
        self.last = now
        if line_pts is None:
            # 선 위치는 SeamLineYolo 가 hold_s(1.5 s) 동안 유지하다 버린다 → 여기 오면 판이 없어진 것: 쌓인 색도 지움.
            # (예전엔 마지막 선을 계속 들고 있어서 판을 치운 바닥에도 직선·V 가 남았음, 11-11)
            self.reset()
            self.last = now
            return None, None, None
        P, arc = resample(np.asarray(line_pts, float), self.n)
        if self.P is None or np.abs(P - self.P).max() > self.jump:
            self.E = np.zeros(self.n)
        self.P, self.arc = P, arc
        spot, _ = laser_spot(rgb, P, self.thr)
        if spot is not None:
            d = np.linalg.norm(P - spot, axis=1)
            j = int(d.argmin())
            if d[j] < self.max_dist:
                self.E += dt * np.exp(-0.5 * ((arc - arc[j]) / self.sigma) ** 2)
            else:
                spot = None
        return P, np.clip(self.E / self.full_s, 0, 1), spot
