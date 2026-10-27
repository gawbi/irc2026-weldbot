"""여러 판 배치(레이아웃) + 용접 순서(변형 제어).

- 배치: 공작물 여러 개를 한 트윈 장면에 — 판·용접선 이름에 P{i}- 접두. 계획기는 용접선 목록을 순서대로 용접한다.
- 순서(sequence):
    as_is   : 지정 순서
    nearest : 현재 토치 위치에서 가장 가까운 용접선 끝부터(필요하면 방향 반전) — 공중 이동 최소
- 분할(segment_mode, segments=n): TWI Job Knowledge 36 "Distortion control – prevention by fabrication techniques"
  (https://www.twi-global.com/technical-knowledge/job-knowledge/distortion-control-prevention-by-fabrication-techniques-036)
    backstep: 전체 진행은 앞으로, 각 조각은 진행 반대 방향으로("short adjacent weld lengths in the opposite direction
              to the general progression")
    skip    : 간격을 둔 조각을 먼저, 사이를 나중에("short weld lengths in a predetermined, evenly spaced sequence")
"""
from __future__ import annotations

import copy
import json
import os

import numpy as np

from .scene import ROOT, Seam, Workpiece, make_workpiece

LAYOUT_PATH = os.path.join(ROOT, "config", "layout.json")
# 기본 예시 배치(E74 탐색: 판끼리 겹치지 않고 4개 용접선을 한 계획으로 충돌 없이 용접 — 4판 후보 240 중 71 통과 중 하나)
DEFAULT_LAYOUT = [
    {"kind": "lap", "x0": 0.32, "y0": -0.07, "yaw_deg": 0},
    {"kind": "butt", "x0": 0.24, "y0": 0.07, "yaw_deg": 0},
    {"kind": "fillet", "x0": 0.35, "y0": 0.10, "yaw_deg": 0},
    {"kind": "circle", "x0": 0.20, "y0": -0.10, "yaw_deg": 0},
]


def load_layout() -> list:
    try:
        return json.load(open(LAYOUT_PATH, encoding="utf-8"))["items"]
    except Exception:
        return DEFAULT_LAYOUT


def make_layout(items: list) -> Workpiece:
    boxes, cyls, seams = [], [], []
    for i, it in enumerate(items, 1):
        wp = make_workpiece(it["kind"], float(it.get("x0", 0.27)), float(it.get("y0", 0.0)), float(it.get("yaw_deg", 0.0)))
        for b in wp.boxes:
            b2 = copy.copy(b); b2.name = f"P{i}_{b.name}"; boxes.append(b2)
        for c in wp.cyls:
            c2 = copy.copy(c); c2.name = f"P{i}_{c.name}"; cyls.append(c2)
        for s in wp.seams:
            s2 = copy.copy(s); s2.id = f"P{i}-{s.id}"; s2.note = f"판 {i}: {s.note}"; seams.append(s2)
    return Workpiece("layout", f"여러 판 배치 {len(items)}개 (" + ", ".join(it["kind"] for it in items) + ")", boxes, cyls, seams)


# ---------------------------------------------------------------------------------------------- 순서·분할
def _resample(seam: Seam, n=120):
    """용접선을 n 점으로 고르게 다시 뽑기(점마다 법선 포함)."""
    P = np.asarray(seam.points, float)
    na, nb = np.asarray(seam.na, float), np.asarray(seam.nb, float)
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.r_[0, np.cumsum(seg)]
    ss = np.linspace(0, s[-1], n)
    pts = np.stack([np.interp(ss, s, P[:, k]) for k in range(3)], 1)

    def nrm(N):
        if N.ndim == 1:
            return np.repeat(N[None], n, 0)
        M = np.stack([np.interp(ss, s, N[:, k]) for k in range(3)], 1)
        return M / np.linalg.norm(M, axis=1, keepdims=True)
    return pts, nrm(na), nrm(nb), s[-1]


def _sub(seam, pts, na, nb, i0, i1, tag, reverse=False):
    sl = slice(i0, i1 + 1)
    p, a, b = pts[sl], na[sl], nb[sl]
    if reverse:
        p, a, b = p[::-1], a[::-1], b[::-1]
    return Seam(f"{seam.id}{tag}", seam.joint_type, p.tolist(), a.tolist(), b.tolist(), False, seam.note)


def split(seam: Seam, n: int, mode: str) -> list:
    """용접선 하나를 n 조각으로(backstep | skip). 조각 = 독립 용접(접근·아크·크레이터·후퇴)."""
    if n < 2 or mode not in ("backstep", "skip"):
        return [seam]
    pts, na, nb, L = _resample(seam, 24 * n + 1)
    b = np.linspace(0, len(pts) - 1, n + 1).round().astype(int)
    pieces = [(b[i], b[i + 1]) for i in range(n)]
    if mode == "backstep":
        return [_sub(seam, pts, na, nb, i0, i1, f"#{k+1}", reverse=True) for k, (i0, i1) in enumerate(pieces)]
    order = list(range(0, n, 2)) + list(range(1, n, 2))          # skip: 1,3,5… 다음 2,4,6…
    return [_sub(seam, pts, na, nb, *pieces[k], f"#{k+1}") for k in order]


def _reverse(seam: Seam) -> Seam:
    s = copy.copy(seam)
    s.points = list(np.asarray(seam.points, float)[::-1].tolist())
    na, nb = np.asarray(seam.na, float), np.asarray(seam.nb, float)
    s.na = na[::-1].tolist() if na.ndim == 2 else seam.na
    s.nb = nb[::-1].tolist() if nb.ndim == 2 else seam.nb
    s.id = seam.id + "↺"
    return s


def order(seams: list, start_xyz, mode: str = "as_is") -> list:
    """nearest: 현재 위치에서 가장 가까운 '용접선 끝'으로 가는 탐욕 순서(가까운 끝이 끝점이면 방향 반전)."""
    if mode != "nearest" or len(seams) < 2:
        return list(seams)
    left = list(seams); out = []; cur = np.asarray(start_xyz, float)
    while left:
        best = None
        for s in left:
            P = np.asarray(s.points, float)
            for rev, end in ((False, P[0]), (True, P[-1])):
                if rev and s.closed:
                    continue
                d = np.linalg.norm(end[:2] - cur[:2])
                if best is None or d < best[0]:
                    best = (d, s, rev)
        _, s, rev = best
        left.remove(s)
        s2 = _reverse(s) if rev else s
        out.append(s2)
        cur = np.asarray(s2.points[-1], float)
    return out


def air_travel_mm(seams: list, start_xyz) -> float:
    """용접선 사이 공중 이동 거리 합(수평, mm) — 순서 비교 지표."""
    cur = np.asarray(start_xyz, float); tot = 0.0
    for s in seams:
        P = np.asarray(s.points, float)
        tot += np.linalg.norm(P[0][:2] - cur[:2]); cur = P[-1]
    return round(float(tot) * 1000, 1)
