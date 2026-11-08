"""상단 카메라에서 3면 코너 지그의 바닥 안쪽 꼭짓점 3개를 학습 없이 찾는다.

  python -m seamdet.corner3_classic --zmq --out /tmp/c3.png      # 실시간 상단 프레임 1장
  python -m seamdet.corner3_classic --image frame.jpg --out c3.png
  python -m seamdet.corner3_classic --live                       # 실시간: http://127.0.0.1:8771

출력 순서는 corner3 YOLO 키포인트와 같다: [선1 끝, 코너, 선2 끝] (P1, P2, P3).
P1→P2, P2→P3 가 바닥과 벽이 만나는 ㄱ자 용접선이다.

방법
1. 밝고 채도 낮은(금속) 화소의 가장 큰 덩어리 = 지그. 벽 끝은 그늘져 빠질 수 있어 외곽은 대략 마름모다.
2. 그 볼록 껍질을 사각형으로 근사하고, 변마다 법선 방향 밝기 프로파일에서 '안쪽이 밝은' 계단을 찾는다.
   바닥 자유변 = 배경→바닥 계단 하나. 용접선 쪽 변 = 그보다 안쪽에 벽→바닥 계단이 하나 더 있다.
   안쪽 계단이 꾸준히 보이는 변(벽이 넓게 보임)과, 그 이웃 중 안쪽 계단이 있는 변을 용접선 쪽으로 정한다.
   얇은 벽: 용접선이 화면 중심(카메라 바로 아래) 가까이 지나면 벽이 몇 px 띠로만 보인다. 이때는 원근으로 예상한
   벽 폭(WALL_LEAN × 중심 거리)이 작은 이웃 하나에서, 외곽 바로 안쪽 약한 계단(바닥→벽 띠)이 실제로 보여야만
   받아들이고, 방향은 맞은편 자유변에서 가져온다.
3. 자유변 두 개(외곽 계단)와 용접선 두 개(안쪽 계단)를 부화소 점들로 직선 맞춤 → 교점으로 P1·P2·P3.
4. 모양 검사(코너 각도, 평행사변형 오차, 계단 대비, 맞춤 잔차)와 로봇 가림 검사(용접선·끝점 근처 10 px 안에
   빨강·보라 화소가 있으면 실패)를 하나라도 통과 못 하면 None — 추측값을 내지 않는다.

한계: 바닥이 벽보다 밝다는 가정(현재 조명)과, 지그가 상단 화면 안에 통째로 보인다는 가정에 기댄다.
로봇이 지그 위를 가리면 거부되므로, 검출은 팔을 화면 밖 자세로 둔 뒤에 한다.
실측(2026-11-07): 지그 위치 4곳 중 3곳 검출, 1곳은 그리퍼가 끝점을 가려 거부.
  pos01 손으로 맞춘 교점과 2~3 px. pos05(얇은 벽) 10배 확대로 본 용접선과 약 3 px, 띠 계단 점 8개로 검사 하한에 걸침.
합성 변형(회전·이동·배율·밝기 189가지): pos01 전부 1 px 이내, pos05 29개 검출(최대 2.2 px)·나머지 거부, 틀린 답 0.
합성 변형은 원근(벽 기울기)을 바꾸지 못하므로 얇은 벽 장면에서 거부가 많은 것은 예상된 결과다.

모터·카메라 설정을 바꾸지 않는다.
"""
from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass, field

import cv2
import numpy as np


@dataclass
class Corner3:
    points: np.ndarray            # (3, 2) 픽셀 [P1, P2, P3]
    far_vertex: np.ndarray        # (2,) 바닥의 먼 꼭짓점 T
    checks: dict = field(default_factory=dict)

    def to_json(self):
        return {"points": np.round(self.points, 2).tolist(),
                "far_vertex": np.round(self.far_vertex, 2).tolist(),
                "checks": {k: (round(v, 3) if isinstance(v, float) else v) for k, v in self.checks.items()}}


# 보이는 벽 폭 / (용접선과 화면 중심 거리). 실측 pos01: 중심에서 107 px 떨어진 용접선의 벽 폭 약 30 px.
WALL_LEAN = 0.28
# 이 폭 이하로 보일 벽만 '얇은 벽'으로 받아 준다(보정 오차 = 폭 × 계수 오차, 약 ±3 px).
THIN_WALL_PX = 12.0


def _unit(v):
    return v / np.linalg.norm(v)


def _intersect(p, d, q, e):
    A = np.array([d, -e]).T
    if abs(np.linalg.det(A)) < 1e-6:
        return None
    t = np.linalg.solve(A, q - p)
    return p + t[0] * d


def jig_mask(bgr, min_area_frac=0.02):
    """밝고 채도 낮은 가장 큰 연결 영역. 로봇 팔(빨강·보라)과 검은 배경을 뺀다."""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    sat = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)[..., 1]
    t, _ = cv2.threshold(cv2.GaussianBlur(gray, (5, 5), 0), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    m = ((gray > t) & (sat < 70)).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[i, cv2.CC_STAT_AREA] < min_area_frac * m.size:
        return None
    m = (lab == i).astype(np.uint8) * 255
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))


def robot_distance(bgr, min_area=150):
    """로봇 팔(빨강·보라, 채도 높음) 화소까지의 거리 지도(px). 로봇이 안 보이면 None."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    rob = ((hsv[..., 1] > 90) & (hsv[..., 2] > 50)).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(rob)
    keep = np.isin(lab, 1 + np.flatnonzero(st[1:, cv2.CC_STAT_AREA] >= min_area))
    if not keep.any():
        return None
    return cv2.distanceTransform((~keep).astype(np.uint8), cv2.DIST_L2, 5)


def _min_dist_along(dist, a, b, n=40):
    H, W = dist.shape
    pts = a[None, :] + np.linspace(0, 1, n)[:, None] * (b - a)[None, :]
    pts = np.round(pts).astype(int)
    pts[:, 0] = np.clip(pts[:, 0], 0, W - 1)
    pts[:, 1] = np.clip(pts[:, 1], 0, H - 1)
    return float(dist[pts[:, 1], pts[:, 0]].min())


def mask_quad(mask):
    """지그 덩어리의 볼록 껍질을 사각형으로 근사(시계 방향 4점)."""
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    hull = cv2.convexHull(max(cs, key=cv2.contourArea))
    peri = cv2.arcLength(hull, True)
    for eps in np.linspace(0.02, 0.12, 21):
        q = cv2.approxPolyDP(hull, eps * peri, True)
        if len(q) == 4:
            q = q[:, 0].astype(float)
            c = q.mean(0)
            order = np.argsort(np.arctan2(q[:, 1] - c[1], q[:, 0] - c[0]))
            return q[order]
    return None


def _profile(gray, c, nrm, off):
    xy = c[None, :] + off[:, None] * nrm[None, :]
    H, W = gray.shape
    if (xy < 1).any() or (xy[:, 0] > W - 2).any() or (xy[:, 1] > H - 2).any():
        return None
    return cv2.remap(gray, xy[:, 0].astype(np.float32)[None], xy[:, 1].astype(np.float32)[None],
                     cv2.INTER_LINEAR)[0].astype(float)


def edge_steps(gray, p, q, centre, inner=70.0, outer=40.0, n=36, trim=0.15, min_outer=25.0, min_inner=15.0):
    """변 p-q 를 따라 법선 방향(안쪽→바깥) 밝기 프로파일에서 '안쪽이 밝은' 날카로운 계단을 찾는다.

    기울기는 2 px 간격 차이(prof[i-1]-prof[i+1])라 반사광의 완만한 밝기 변화는 거의 걸리지 않는다.
    반환: dict(outer=[(점, 대비)], inner=[(점, 대비)])
      outer: [-15, +outer] 안의 가장 큰 계단 — 지그 외곽(바닥/벽 → 배경)
      inner: 외곽보다 6 px 이상 안쪽의 가장 큰 계단 — 벽→바닥(용접선) 후보
    """
    d = _unit(q - p)
    nrm = np.array([-d[1], d[0]])
    if np.dot(centre - p, nrm) > 0:
        nrm = -nrm                       # 바깥 방향
    off = np.arange(-inner, outer + 1, 1.0)
    res = {"outer": [], "inner": [], "ramp": [], "near_inner": []}

    def peak(g, go, i):
        a, b, cc = g[i - 1], g[i], g[i + 1]
        den = a - 2 * b + cc
        return go[i] + (0.5 * (a - cc) / den if abs(den) > 1e-9 else 0.0)

    for s in np.linspace(trim, 1 - trim, n):
        c = p + s * (q - p)
        prof = _profile(gray, c, nrm, off)
        if prof is None:
            continue
        g = prof[:-2] - prof[2:]                  # off[k+1] 에서 (안쪽 - 바깥), 2 px 간격
        go = off[1:-1]
        loc = np.r_[False, (g[1:-1] >= g[:-2]) & (g[1:-1] >= g[2:]), False]
        win = loc & (go >= -15) & (g >= min_outer)
        o_edge = outer
        if win.any():
            k = np.flatnonzero(win)[np.argmax(g[win])]
            res["outer"].append((c + peak(g, go, k) * nrm, float(g[k])))
            o_edge = go[k]
            w = _ramp_width(prof, off, o_edge)
            if w is not None:
                res["ramp"].append(w[0])
        if win.any():
            # 얇은 벽 띠: 외곽 바로 안쪽(3~16 px)의 약한 계단(바닥→벽 띠, 실측 약 -18). 4 px 간격 기울기로 찾는다.
            g4 = prof[:-4] - prof[4:]
            go4 = off[2:-2]
            loc4 = np.r_[False, (g4[1:-1] >= g4[:-2]) & (g4[1:-1] >= g4[2:]), False]
            w4 = loc4 & (go4 >= o_edge - 16) & (go4 <= o_edge - 3) & (g4 >= 8)
            if w4.any():
                j = np.flatnonzero(w4)[np.argmax(g4[w4])]
                res["near_inner"].append((c + peak(g4, go4, j) * nrm, float(g4[j]), float(o_edge - go4[j])))
        cand = loc & (go < o_edge - 6) & (g >= min_inner)
        if cand.any():
            i = np.flatnonzero(cand)[np.argmax(g[cand])]
            res["inner"].append((c + peak(g, go, i) * nrm, float(g[i])))
    return res


def _ramp_width(prof, off, o, near=4, far=14):
    """외곽 계단의 80 %→20 % 밝기 전이 (폭 px, 80 % 지점 offset). 얇은 벽 띠가 끼면 전이가 넓어지고,
    80 % 지점은 바닥 밝기가 떨어지기 시작하는 곳 = 얇은 벽의 용접선에 가깝다."""
    inside = (off >= o - far) & (off <= o - near)
    outside = (off >= o + near) & (off <= o + far)
    if inside.sum() < 3 or outside.sum() < 3:
        return None
    hi, lo = float(np.median(prof[inside])), float(np.median(prof[outside]))
    if hi - lo < 40:
        return None
    seg = (off >= o - far) & (off <= o + far)
    x, y = off[seg], prof[seg]

    def cross(level):
        for j in range(len(y) - 1):
            if y[j] >= level > y[j + 1]:
                return x[j] + (y[j] - level) / (y[j] - y[j + 1])
        return None
    a, b = cross(lo + 0.8 * (hi - lo)), cross(lo + 0.2 * (hi - lo))
    return None if a is None or b is None else (float(b - a), float(a))


def _fit(points):
    if len(points) < 6:
        return None
    P = np.array([p for p, _ in points], np.float32)
    line = cv2.fitLine(P, cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
    d, p0 = np.array(line[:2], float), np.array(line[2:], float)
    n = np.array([-d[1], d[0]])
    r = np.abs((P - p0) @ n)
    keep = r < max(2.0, 3 * np.median(r))
    if keep.sum() >= 6 and not keep.all():
        line = cv2.fitLine(P[keep], cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        d, p0 = np.array(line[:2], float), np.array(line[2:], float)
        r = np.abs((P[keep] - p0) @ np.array([-d[1], d[0]]))
    return p0, d, float(np.median([c for _, c in points])), float(np.median(r)), float(keep.mean())


def detect(bgr, *, min_seam_contrast=10.0, max_corner_dev_deg=35.0, max_parallelogram_px=40.0,
           min_robot_clearance_px=10.0, debug=False):
    """debug=True 면 검사에 떨어진 결과도 checks['ok']=False 로 돌려준다(원인 확인용)."""
    gray = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (3, 3), 0).astype(np.float32)
    mask = jig_mask(bgr)
    if mask is None:
        return None
    quad = mask_quad(mask)
    if quad is None:
        return None
    centre = quad.mean(0)
    edges = []
    for i in range(4):
        p, q = quad[i], quad[(i + 1) % 4]
        # 안쪽 탐색 깊이: 변에서 사각형 중심까지 거리의 80 % (벽이 넓게 보여도 용접선이 범위 안에 들도록)
        d = _unit(q - p)
        depth = abs(np.dot(centre - p, np.array([-d[1], d[0]])))
        st = edge_steps(gray, p, q, centre, inner=max(40.0, 0.8 * depth))
        n_tot = 36
        edges.append({"i": i, "p": p, "q": q, "st": st, "inner_frac": len(st["inner"]) / n_tot})
    # 용접선 쪽 고르기.
    # 벽은 높이가 있어 위에서 보면 화면 중심(카메라 바로 아래)에서 먼 쪽으로 기울어 보인다. 보이는 벽 폭은
    # 대략 WALL_LEAN × (용접선과 화면 중심 거리). 용접선이 화면 중심 가까이 지나면 벽이 몇 px 띠로만 보여
    # 벽→바닥 계단이 외곽 계단과 붙어 버린다(실측 2026-11-07 pos05: 중심에서 30 px, 안쪽 계단 17 %).
    H, W = gray.shape
    pp = np.array([W / 2.0, H / 2.0])
    for e in edges:
        d = _unit(e["q"] - e["p"])
        e["centre_dist"] = abs(np.dot(pp - e["p"], np.array([-d[1], d[0]])))
        e["wall_px"] = WALL_LEAN * e["centre_dist"]
        e["ramp_px"] = float(np.median(e["st"]["ramp"])) if len(e["st"]["ramp"]) >= 6 else None
    strong = max(edges, key=lambda e: e["inner_frac"])
    if strong["inner_frac"] < 0.6:
        return None
    nb = [e for e in edges if (e["i"] - strong["i"]) % 4 in (1, 3)]
    clear = [e for e in nb if e["inner_frac"] >= 0.5]
    weak = [e for e in nb if e["inner_frac"] < 0.3]
    thin = None
    if len(clear) == 1 and len(weak) == 1:
        other = clear[0]
    elif len(weak) == 2:
        # 둘 다 안쪽 계단이 거의 없다: 벽이 얇게 보일 수밖에 없는 쪽(화면 중심 가까이)만 용접선 후보.
        # 다른 쪽은 벽이었다면 넓게 보였어야 하므로 자유변이다.
        # 단, 사전 가정만으로 고르지 않는다: 그 변에서 외곽 바로 안쪽의 약한 계단(벽 띠)이 꾸준히 보이고,
        # 띠 폭이 예상 벽 폭과 맞으며, 다른 이웃(자유변)에는 그런 계단이 없어야 받아들인다.
        thin_ok = [e for e in nb if e["wall_px"] <= THIN_WALL_PX]
        if len(thin_ok) != 1:
            return None
        cand_t = thin_ok[0]
        rest = [e for e in nb if e is not cand_t][0]
        n_tot = 36
        ni = cand_t["st"]["near_inner"]
        # 실측 pos05: 얇은 벽 변 14/36(변 한쪽 끝은 옆 벽 위를 지나 띠가 안 보임), 대비 중앙값 17.9.
        #             자유변 6/36, 대비 8.7(잡음 수준).
        f_t, f_r = len(ni) / n_tot, len(rest["st"]["near_inner"]) / n_tot
        if f_t < 0.3 or f_t < 2 * f_r or len(ni) < 8 or float(np.median([c_ for _, c_, _ in ni])) < 12:
            return None
        band = float(np.median([w for *_, w in ni]))
        if not 0.4 * cand_t["wall_px"] <= band <= 2.5 * cand_t["wall_px"]:
            return None
        cand_t["band_px"] = band
        other = thin = thin_ok[0]
    else:
        return None
    a, b = strong, other
    free = [e for e in edges if e is not a and e is not b]
    seam_a = _fit(a["st"]["inner"])
    if thin is None:
        seam_b = _fit(b["st"]["inner"])
    else:
        # 얇은 벽: 외곽 바로 안쪽 약한 계단(바닥→벽 띠) 점들로 위치만 정하고, 방향은 맞은편 자유변(대비 강함)에서 가져온다.
        # 바닥은 직사각형이고 카메라가 거의 수직이라 마주 보는 변은 화면에서도 거의 평행하다(pos05 평행사변형 오차 4.6 px).
        # 약한 계단만으로 기울기까지 맞추면 먼 끝점이 6~12 px 흔들렸다(합성 변형 시험).
        opp = [e for e in edges if (e["i"] - b["i"]) % 4 == 2][0]
        opp_fit = _fit(opp["st"]["outer"])
        seam_b = None
        if opp_fit is not None:
            d0 = opp_fit[1]
            n0 = np.array([-d0[1], d0[0]])
            P = np.array([pt for pt, _, _ in b["st"]["near_inner"]])
            dist = P @ n0
            med = float(np.median(dist))
            keep = np.abs(dist - med) <= max(1.5, 3 * float(np.median(np.abs(dist - med))))
            off0 = float(np.median(dist[keep]))
            p0 = P[keep].mean(0)
            p0 = p0 - (p0 @ n0 - off0) * n0
            # 변 한쪽 끝이 옆 벽 위를 지나 띠가 없는 구간은 이상치로 빠진다 → 비율 대신 개수로 검사(아래 thin_inliers).
            thin["thin_inliers"] = int(keep.sum())
            seam_b = (p0, d0, float(np.median([c_ for _, c_, _ in b["st"]["near_inner"]])),
                      float(np.median(np.abs(dist[keep] - off0))), 1.0)
    free_a, free_b = (_fit(e["st"]["outer"]) for e in free)
    if None in (seam_a, seam_b, free_a, free_b):
        return None
    P2 = _intersect(seam_a[0], seam_a[1], seam_b[0], seam_b[1])
    T = _intersect(free_a[0], free_a[1], free_b[0], free_b[1])
    if P2 is None or T is None:
        return None
    # 각 용접선의 다른 끝 = 그 선과, 그 선에 이웃한 자유변의 교점
    ends = []
    for seam, e in ((seam_a, a), (seam_b, b)):
        best = None
        for fl, fe in zip((free_a, free_b), free):
            if (fe["i"] - e["i"]) % 4 in (1, 3):
                x = _intersect(seam[0], seam[1], fl[0], fl[1])
                if x is not None and (best is None or np.linalg.norm(x - P2) < np.linalg.norm(best - P2)):
                    best = x
        ends.append(best)
    if any(x is None for x in ends):
        return None
    P1, P3 = ends
    ang = np.degrees(np.arccos(np.clip(np.dot(_unit(P1 - P2), _unit(P3 - P2)), -1, 1)))
    para = float(np.linalg.norm(P1 + P3 - T - P2))
    fits = (seam_a, seam_b, free_a, free_b)
    checks = {
        "corner_angle_deg": float(ang),
        "parallelogram_err_px": para,
        "seam_contrast": float(min(seam_a[2], seam_b[2])),
        "free_contrast": float(min(free_a[2], free_b[2])),
        "max_fit_resid_px": float(max(f[3] for f in fits)),
        "min_inlier_frac": float(min(f[4] for f in fits)),
        "seam_side_inner_frac": [round(a["inner_frac"], 2), round(b["inner_frac"], 2)],
        "free_side_inner_frac": [round(e["inner_frac"], 2) for e in free],
        "thin_wall_side": thin is not None,
        "thin_wall_px": round(float(thin["wall_px"]), 1) if thin is not None else 0.0,
        "thin_band_px": round(thin["band_px"], 1) if thin is not None else 0.0,
        "thin_inliers": thin["thin_inliers"] if thin is not None else 0,
        "ramp_px": [None if e["ramp_px"] is None else round(e["ramp_px"], 2) for e in edges],
    }
    # 로봇 팔이 용접선이나 끝점 근처를 가리면, 가려진 경계를 잘못 맞춰도 모양 검사를 통과할 수 있다(실측 15 px 오차).
    # 용접선 두 개와, 각 끝점에서 먼 꼭짓점 쪽 자유변 40 px 구간이 로봇에서 떨어져 있어야 한다.
    rd = robot_distance(bgr)
    if rd is None:
        clearance = float("inf")
    else:
        segs = [(P1, P2), (P2, P3)]
        for e in (P1, P3):
            segs.append((e, e + 40 * _unit(T - e)))
        clearance = min(_min_dist_along(rd, a_, b_) for a_, b_ in segs)
    checks["robot_clearance_px"] = clearance
    ok = (clearance >= min_robot_clearance_px and abs(ang - 90) <= max_corner_dev_deg and para <= max_parallelogram_px
          and checks["seam_contrast"] >= min_seam_contrast and checks["max_fit_resid_px"] <= 2.5
          and checks["min_inlier_frac"] >= 0.6 and (thin is None or checks["thin_inliers"] >= 8)
          and max(e["inner_frac"] for e in free) < 0.3)
    checks["ok"] = bool(ok)
    if not ok and not debug:
        return None
    # 순서 고정: 이미지 좌표(y 아래)에서 P1→P2→P3 가 같은 회전 방향이 되게
    u, v = P1 - P2, P3 - P2
    if u[0] * v[1] - u[1] * v[0] < 0:
        P1, P3 = P3, P1
    return Corner3(np.array([P1, P2, P3]), T, checks)


def draw(bgr, res: Corner3 | None):
    im = bgr.copy()
    if res is None:
        cv2.putText(im, "corner3: not found", (10, 24), 0, 0.7, (0, 0, 255), 2)
        return im
    P = res.points
    cv2.line(im, tuple(np.round(P[0]).astype(int)), tuple(np.round(P[1]).astype(int)), (0, 255, 0), 2, cv2.LINE_AA)
    cv2.line(im, tuple(np.round(P[1]).astype(int)), tuple(np.round(P[2]).astype(int)), (0, 200, 255), 2, cv2.LINE_AA)
    for i, p in enumerate(P):
        c = tuple(np.round(p).astype(int))
        cv2.circle(im, c, 5, (0, 0, 255), -1)
        cv2.circle(im, c, 8, (255, 255, 255), 1)
        cv2.putText(im, f"P{i + 1} ({c[0]},{c[1]})", (c[0] + 10, c[1] + (22 if i == 1 else -8)), 0, 0.5, (0, 0, 255), 2)
    return im


def grab_zmq(role="top", endpoint=None, timeout_ms=3000):
    import zmq
    from weldbot import camera_zmq
    s = zmq.Context.instance().socket(zmq.SUB)
    s.connect(endpoint or camera_zmq.ENDPOINT)
    s.setsockopt_string(zmq.SUBSCRIBE, role)
    s.RCVTIMEO = timeout_ms
    try:
        while True:
            _, _, jpeg = s.recv_multipart()
            if jpeg:
                return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    finally:
        s.close(0)


def live(role="top", endpoint=None, host="127.0.0.1", port=8771):
    """상단 프레임을 계속 검출해 http://host:port 에 MJPEG 로 보여 준다(Ctrl+C 종료).

    가장 최근 프레임만 검출한다(밀린 프레임은 버림). 검출 실패 시 이유를 화면 왼쪽 위에 적는다.
    결과 JSON 은 http://host:port/latest.json
    """
    import threading
    import time
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    import zmq
    from weldbot import camera_zmq

    state = {"jpeg": None, "json": b"null", "seq": 0}
    cond = threading.Condition()
    stop = threading.Event()

    def worker():
        s = zmq.Context.instance().socket(zmq.SUB)
        s.connect(endpoint or camera_zmq.ENDPOINT)
        s.setsockopt_string(zmq.SUBSCRIBE, role)
        s.RCVTIMEO = 1000
        times, found, total = [], 0, 0
        while not stop.is_set():
            try:
                parts = s.recv_multipart()
                while True:                       # 밀린 프레임 버리고 최신 것만
                    try:
                        parts = s.recv_multipart(zmq.NOBLOCK)
                    except zmq.Again:
                        break
            except zmq.Again:
                continue
            if not parts[-1]:
                continue
            bgr = cv2.imdecode(np.frombuffer(parts[-1], np.uint8), cv2.IMREAD_COLOR)
            t = time.perf_counter()
            res = detect(bgr, debug=True)
            times = (times + [time.perf_counter() - t])[-30:]
            ok = res is not None and bool(res.checks.get("ok"))
            total += 1
            found += ok
            im = draw(bgr, res if ok else None)
            if res is not None and not ok:
                c = res.checks
                why = []
                if c.get("robot_clearance_px", 1e9) < 10:
                    why.append("robot occludes")
                if abs(c.get("corner_angle_deg", 90) - 90) > 35:
                    why.append("corner angle")
                if c.get("parallelogram_err_px", 0) > 40:
                    why.append("shape")
                cv2.putText(im, "rejected: " + (", ".join(why) or "weak evidence"), (10, 46), 0, 0.5, (0, 0, 255), 1)
            cv2.putText(im, f"detect {1000 * np.mean(times):.0f} ms | found {found}/{total}",
                        (10, im.shape[0] - 12), 0, 0.5, (0, 255, 255), 1)
            jpg = cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            with cond:
                state["jpeg"] = jpg
                state["json"] = json.dumps(res.to_json() if ok else None).encode()
                state["seq"] += 1
                cond.notify_all()
        s.close(0)

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path == "/latest.json":
                body = state["json"]
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                seq = -1
                try:
                    while not stop.is_set():
                        with cond:
                            cond.wait_for(lambda: state["seq"] != seq or stop.is_set(), timeout=2)
                            seq, jpg = state["seq"], state["jpeg"]
                        if jpg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            body = ("<!doctype html><meta charset=utf-8><title>corner3 live</title>"
                    "<body style='margin:0;background:#111;color:#ddd;font:14px system-ui'>"
                    "<p style='margin:8px'>corner3 실시간 검출 · <a style='color:#8cf' href='/latest.json'>latest.json</a></p>"
                    "<img src='/stream' style='width:min(100vw,960px)'></body>").encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    th = threading.Thread(target=worker, daemon=True)
    th.start()
    srv = ThreadingHTTPServer((host, port), H)
    srv.daemon_threads = True
    print(f"http://{host}:{port}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        with cond:
            cond.notify_all()
        srv.server_close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--image")
    src.add_argument("--zmq", action="store_true", help="카메라 ZMQ(pub)에서 상단 프레임 1장")
    src.add_argument("--live", action="store_true",
                     help="카메라 ZMQ 상단 프레임을 계속 검출해 http://127.0.0.1:8771 에 표시(Ctrl+C 종료)")
    ap.add_argument("--out", help="점을 그린 이미지 저장 경로")
    ap.add_argument("--save-frame", help="원본 프레임 저장 경로(데이터 수집용)")
    a = ap.parse_args()
    if a.live:
        live()
        return
    bgr = grab_zmq() if a.zmq else cv2.imread(a.image)
    if bgr is None:
        sys.exit("프레임을 읽지 못함")
    if a.save_frame:
        cv2.imwrite(a.save_frame, bgr)
    res = detect(bgr)
    if a.out:
        cv2.imwrite(a.out, draw(bgr, res))
    print(json.dumps(res.to_json() if res else None, ensure_ascii=False))
    sys.exit(0 if res else 2)


if __name__ == "__main__":
    main()
