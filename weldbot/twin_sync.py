"""인식 → 디지털 트윈 동기화 (E55c).

실물 카메라로 본 용접선(종류 + 위치)에 맞춰 트윈의 공작물(kind, x0, y0, yaw)을 다시 세운다.
그래야 계획의 충돌 검사·시뮬 검증·용접 후 검사가 '지그 CAD'가 아니라 실제 놓인 공작물 기준이 된다
(E55c: 트윈은 필릿인데 카메라는 겹치기 → 충돌 계획·피복 0% 판정).

가정: 지그가 공작물 방향을 정한다(필릿 수직판·겹치기 윗판은 로봇 반대쪽) → yaw ∈ [-90°, 90°].
"""
from __future__ import annotations

import math

import numpy as np

from .scene import make_workpiece

# 공작물 원점(x0,y0) → 용접선 중점의 국소 x 오프셋 (scene.make_workpiece 와 일치)
SEAM_OFFSET_X = {"butt": 0.0, "lap": 0.0, "fillet": 0.002}


def _fit_circle(P):
    x, y = P[:, 0], P[:, 1]
    A = np.c_[2 * x, 2 * y, np.ones(len(P))]
    c, *_ = np.linalg.lstsq(A, x ** 2 + y ** 2, rcond=None)
    return c[0], c[1], math.sqrt(max(c[2] + c[0] ** 2 + c[1] ** 2, 0.0))


def _residual_mm(wp, P):
    """검출 점들 → 트윈 용접선 폴리라인까지 평균 거리(mm, xy)."""
    G = np.asarray(wp.seams[0].points, float)[:, :2]
    if len(G) == 2:
        # 직선: 무한 직선까지 횡거리(검출 길이는 판 모서리 길이라 CAD 용접선 100 mm 와 다를 수 있음)
        u = (G[1] - G[0]) / max(np.linalg.norm(G[1] - G[0]), 1e-12)
        v = P[:, :2] - G[0]
        return float(np.mean(np.abs(v[:, 0] * u[1] - v[:, 1] * u[0]))) * 1000
    d = []
    for p in P[:, :2]:
        best = np.inf
        for a, b in zip(G[:-1], G[1:]):
            ab = b - a
            u = np.clip((p - a) @ ab / max(ab @ ab, 1e-12), 0, 1)
            best = min(best, np.linalg.norm(p - (a + u * ab)))
        d.append(best)
    return float(np.mean(d)) * 1000


def estimate_workpiece(joint_type: str, seam_pts, circular: bool = False) -> dict:
    """검출 용접선 → 트윈 공작물 매개변수 dict(kind, x0, y0, yaw_deg, resid_mm)."""
    P = np.asarray(seam_pts, float)
    if circular or (joint_type == "fillet" and len(P) > 4 and _is_arc(P)):
        cx, cy, r = _fit_circle(P[:, :2])
        kind, x0, y0, yaw = "circle", cx, cy, 0.0
    else:
        kind = joint_type if joint_type in SEAM_OFFSET_X else "fillet"
        d = P[-1, :2] - P[0, :2]
        if d[1] < 0:
            d = -d
        d /= max(np.linalg.norm(d), 1e-9)
        yaw = math.atan2(-d[0], d[1])                      # 국소 +y 방향이 d 가 되는 회전
        mid = (P[0, :2] + P[-1, :2]) / 2
        off = SEAM_OFFSET_X[kind]
        x0 = mid[0] - off * math.cos(yaw)
        y0 = mid[1] - off * math.sin(yaw)
        yaw = math.degrees(yaw)
    wp = make_workpiece(kind, x0=x0, y0=y0, yaw_deg=yaw)
    return {"kind": kind, "x0": round(float(x0), 4), "y0": round(float(y0), 4), "yaw_deg": round(float(yaw), 2),
            "resid_mm": round(_residual_mm(wp, P), 2)}


def _is_arc(P) -> bool:
    """점들이 직선보다 원에 잘 맞으면 원호."""
    c = P[:, :2] - P[:, :2].mean(0)
    _, s, _ = np.linalg.svd(c, full_matrices=False)
    return s[1] / max(s[0], 1e-9) > 0.15


# 지그 허용 범위(테이블 지그 중심 x=0.27 m 기준). 직선 용접선의 resid 는 검출 끝점으로 트윈을 세우므로 구조상 ≈0 이라
# 오검출을 걸러내지 못한다(리뷰 #7) → 지그와 무관한 독립 기준으로 터무니없는 자세는 동기화하지 않는다.
JIG = {"x0": (0.20, 0.34), "y0": (-0.08, 0.08), "yaw_deg": (-45.0, 45.0)}


def plausible(est: dict) -> tuple[bool, str]:
    for k, (lo, hi) in JIG.items():
        if not lo <= est[k] <= hi:
            return False, f"{k}={est[k]} 가 지그 범위 [{lo}, {hi}] 밖 — 오검출 가능성, 트윈 유지"
    if est["resid_mm"] >= 3.0:
        return False, f"검출 점이 추정 공작물과 {est['resid_mm']} mm 어긋남"
    return True, ""


def needs_sync(wp, est: dict, pos_tol_mm: float = 2.0, yaw_tol_deg: float = 2.0) -> bool:
    """현재 트윈 공작물과 추정치가 종류·위치·각도 중 하나라도 다르면 True."""
    if wp.name != est["kind"]:
        return True
    ref = estimate_workpiece(wp.seams[0].joint_type, wp.seams[0].points, circular=(wp.name == "circle"))
    dpos = math.hypot(ref["x0"] - est["x0"], ref["y0"] - est["y0"]) * 1000
    dyaw = abs((ref["yaw_deg"] - est["yaw_deg"] + 90) % 180 - 90)
    return dpos > pos_tol_mm or dyaw > yaw_tol_deg
