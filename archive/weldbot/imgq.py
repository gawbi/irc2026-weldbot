"""카메라 영상 품질 진단 + 잡음 제거 (E49c).

E49: 잡음 σ16 에서 용접선 오검출(평균 37 mm), 과노출·흐림에서도 오검출.
- 잡음: 추정 σ 가 임계 이상이면 Non-local means 로 제거한 뒤 검출(정보 손실 없이 복구 가능)
- 과노출·흐림: 잃은 정보는 복구할 수 없으므로 '경고'로 보고 → 카메라 노출/초점 조정 유도
"""
from __future__ import annotations

import cv2
import numpy as np


def noise_sigma(img_rgb) -> float:
    """Immerkær 방식 잡음 표준편차 추정(라플라시안 MAD, 회색조)."""
    g = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2GRAY).astype(np.float32)
    k = np.array([[1, -2, 1], [-2, 4, -2], [1, -2, 1]], np.float32)
    conv = cv2.filter2D(g, -1, k)
    h, w = g.shape
    return float(np.sqrt(np.pi / 2) * np.abs(conv[1:-1, 1:-1]).sum() / (6 * (w - 2) * (h - 2)))


def edge_width_px(img_rgb, corners: dict | None) -> float | None:
    """ArUco 마커(흑/백 대비가 알려진 경계)의 10→90% 상승 폭(px) 중앙값. 장면 내용과 무관한 흐림 지표.
    선명 ≈ 1~2 px, 흐림이 커질수록 증가. 마커가 없으면 None."""
    if not corners:
        return None
    g = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2GRAY).astype(np.float32)
    h, w = g.shape
    widths = []
    for quad in corners.values():
        c = quad.mean(axis=0)
        for a, b in zip(quad, np.roll(quad, -1, axis=0)):
            mid = (a + b) / 2
            n = mid - c; n /= max(np.linalg.norm(n), 1e-6)          # 바깥 방향(검은 마커 → 흰 테두리)
            ts = np.linspace(-8, 8, 161)
            pts = mid[None, :] + ts[:, None] * n[None, :]
            xs, ys = pts[:, 0], pts[:, 1]
            if xs.min() < 1 or ys.min() < 1 or xs.max() > w - 2 or ys.max() > h - 2:
                continue
            prof = cv2.remap(g, xs.reshape(1, -1).astype(np.float32), ys.reshape(1, -1).astype(np.float32),
                             cv2.INTER_LINEAR).ravel()
            lo, hi = np.percentile(prof, 5), np.percentile(prof, 95)
            if hi - lo < 40:
                continue
            p = (prof - lo) / (hi - lo)
            i10 = np.argmax(p > 0.1); i90 = np.argmax(p > 0.9)
            if i90 > i10:
                widths.append(ts[i90] - ts[i10])
    return float(np.median(widths)) if widths else None


def quality(img_rgb, corners: dict | None = None) -> dict:
    g = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2GRAY)
    sharp = float(cv2.Laplacian(g, cv2.CV_64F).var())
    ew = edge_width_px(img_rgb, corners)
    sat = float((img_rgb.max(axis=2) >= 250).mean() * 100)
    q = {"noise_sigma": round(noise_sigma(img_rgb), 2), "saturated_pct": round(sat, 2),
         "sharpness": round(sharp, 1), "edge_width_px": None if ew is None else round(ew, 2),
         "mean": round(float(g.mean()), 1)}
    warn = []
    if q["noise_sigma"] > 6:
        warn.append(f"잡음 큼(σ≈{q['noise_sigma']}) — 조명 밝게/게인 낮게")
    if sat > 4.0:            # 정상 시뮬 영상 2.3%(흰 로봇 부품), +30% 과노출 4.9~6.7%
        warn.append(f"과노출 {sat:.1f}% 화소 포화 — 노출(셔터)을 수동으로 낮출 것")
    if ew is not None and ew > 3.5:   # 마커 경계 10→90% 폭(px). 선명 ≈1~2
        warn.append(f"초점 흐림(마커 경계 폭 {ew:.1f}px) — 카메라 초점 조정")
    if q["mean"] < 45:
        warn.append("영상이 너무 어두움 — 조명 보강")
    q["warnings"] = warn
    return q


def denoise_if_needed(img_rgb, q: dict | None = None, thresh: float = 6.0):
    """잡음이 임계 이상이면 NL-means 로 제거. → (영상, 적용 여부)"""
    q = q or quality(img_rgb)
    s = q["noise_sigma"]
    if s < thresh:
        return img_rgb, False
    h = float(min(max(0.9 * s, 5), 25))
    out = cv2.fastNlMeansDenoisingColored(img_rgb, None, h, h, 7, 21)
    return out, True
