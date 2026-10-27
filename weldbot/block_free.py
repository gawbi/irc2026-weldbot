"""E81: 블록 1개를 '어디에 어떤 각도로 놓아도' 밑동 필릿 용접 — 구멍 격자(타공판) 같은 위치 사전정보 없이.

공작물: 네모 블록(68 × 50 × 25 mm, 사용자 시연 블록) 이 (x0, y0, yaw) 연속 자세로 놓임. 용접선 = 로봇 쪽을 향한 면의 밑동
(블록 옆면 ↔ 받침면) 필릿. kind = "block"(테이블 위, 기존 환경) | "block_pac"(PAC 타공판 위, 지그 환경 — 구멍은 쓰지 않음).

인식(상단 고정 카메라 + 손목 카메라 두 개만):
  1. 상단: ArUco 로 카메라 외부보정(서버 scan 과 같음) → 작업 영역 ROI 안에서 배경과 색·밝기가 다른 덩어리 → 그 윤곽을
     블록 윗면 높이 평면에 내려 최소 외접 사각형 → (x0, y0, yaw) 초기값(수 mm·수 °).
  2. 상단 정밀: WristLocator(렌더-비교 정합, E65)를 상단 카메라 시점으로 — 초기값 둘레 연속 최적화.
  3. 손목: 추정 용접선이 잘 보이는 손목 자세(hover_scan_pose)로 이동해 근접 촬영 → 같은 정합기로 손목 시점 최종 추정.
블록 치수·높이(규격)는 알고 있다고 가정(시연 블록). 위치·각도는 연속값이라 격자에 맞추지 않는다.
"""
from __future__ import annotations

import math

import numpy as np

BLOCK_DIM = (0.0679, 0.0498, 0.025)            # m: 3×2 칸(22.7·3 - 0.2, 25·2 - 0.2), 높이 25 mm


def support_z(kind: str) -> float:
    if kind == "block_pac":
        from .pac_board import BOARD_T
        return BOARD_T / 1000
    return 0.0


def face_edges(x0, y0, yaw, z0, dim=BLOCK_DIM):
    """블록 네 옆면: [(바깥 법선(월드 xy), 밑동 끝점 2개(월드))]."""
    L, W, _ = dim
    c, s = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[c, -s], [s, c]])
    out = []
    for n, (p, q) in (((1, 0), ((L / 2, -W / 2), (L / 2, W / 2))), ((-1, 0), ((-L / 2, W / 2), (-L / 2, -W / 2))),
                      ((0, 1), ((L / 2, W / 2), (-L / 2, W / 2))), ((0, -1), ((-L / 2, -W / 2), (L / 2, -W / 2)))):
        nw = Rz @ np.array(n, float)
        P = [np.r_[np.array([x0, y0]) + Rz @ np.array(v), z0] for v in (p, q)]
        out.append((nw, P))
    return out


def dims_m(block_mm=None):
    """블록 치수(mm 3개: 길이·폭·높이) → m. 없으면 시연 기본 블록 68×50×25."""
    return tuple(v / 1000 for v in block_mm) if block_mm else BLOCK_DIM


def make_block(kind="block", x0=0.27, y0=0.0, yaw_deg=0.0, face="robot", block_mm=None):
    """블록 + 밑동 필릿 용접선. face="robot": 바깥 법선이 로봇(원점)을 가장 정면으로 향하는 면. block_mm: 블록 치수(mm)."""
    from .scene import Box, Seam, Workpiece
    L, W, H = dims_m(block_mm)
    z0 = support_z(kind); yaw = math.radians(yaw_deg)
    box = Box("block", [x0, y0, z0 + H / 2], [L / 2, W / 2, H / 2], [0.62, 0.64, 0.68, 1])
    box.yaw = yaw  # type: ignore[attr-defined]
    faces = face_edges(x0, y0, yaw, z0, (L, W, H))
    to_robot = -np.array([x0, y0]) / max(math.hypot(x0, y0), 1e-9)
    nw, P = max(faces, key=lambda f: float(f[0] @ to_robot))
    seam = Seam("S1", "fillet", [np.round(p, 5).tolist() for p in P], [0, 0, 1], [float(nw[0]), float(nw[1]), 0.0],
                note=f"블록 밑동 필릿(로봇 쪽 면 ↔ 받침면), 블록 {L*1000:.0f}×{W*1000:.0f}×{H*1000:.0f} mm")
    where = "타공판 위" if kind == "block_pac" else "테이블 위"
    wp = Workpiece(kind, f"블록 밑동 필릿 - {where}(어디에 놓아도)", [box], [], [seam])
    wp.block_mm = [round(L * 1000, 1), round(W * 1000, 1), round(H * 1000, 1)]  # type: ignore[attr-defined]
    return wp


def coarse_pose(img_rgb, K, R, t, kind, roi_xy, height_m=None):
    """상단 영상 → (x0, y0, yaw_deg) 초기값. roi_xy: 작업 영역 다각형(월드 xy, 받침면 높이)."""
    import cv2
    from .camcal import detect_corners, mask_markers
    from .render import pixel_to_plane
    H_, W_ = img_rgb.shape[:2]
    corners = detect_corners(img_rgb)
    if corners:
        img_rgb, _ = mask_markers(img_rgb, corners)
    Kc, Rc, tc = np.asarray(K, float), np.asarray(R, float), np.asarray(t, float)
    z0 = support_z(kind); ztop = z0 + (height_m if height_m is not None else BLOCK_DIM[2])   # 높이는 알고 있다고 가정(지정 블록)
    P = np.array([[x, y, z0] for x, y in roi_xy]); pc = (P - tc) @ Rc; zz = -pc[:, 2]
    uv = np.stack([Kc[0, 2] + Kc[0, 0] * pc[:, 0] / zz, Kc[1, 2] - Kc[1, 1] * pc[:, 1] / zz], 1)
    roi = np.zeros((H_, W_), np.uint8); cv2.fillPoly(roi, [np.round(uv).astype(np.int32)], 1)
    lab = cv2.cvtColor(cv2.GaussianBlur(img_rgb, (5, 5), 0), cv2.COLOR_RGB2LAB).astype(np.float32)
    ref = np.median(lab[roi > 0], axis=0)                       # 배경(작업 영역의 대부분) 기준색
    dE = np.linalg.norm(lab[:, :, 1:] - ref[1:], axis=2) + 0.6 * np.abs(lab[:, :, 0] - ref[0])
    v = dE[roi > 0]
    thr, _ = cv2.threshold(np.clip(v, 0, 255).astype(np.uint8).reshape(-1, 1), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    m = ((dE > max(float(thr), 12.0)) & (roi > 0)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, lab_, st, _ = cv2.connectedComponentsWithStats(m)
    if n <= 1:
        return None, {"error": "블록 후보 덩어리 없음"}
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    cnts, _ = cv2.findContours((lab_ == k).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    pts = max(cnts, key=cv2.contourArea)[:, 0, :].astype(float)
    Wp = np.array([pixel_to_plane(u, v_, Kc, Rc, tc, ztop)[:2] for u, v_ in pts]) * 1000   # mm, 윗면 높이 평면
    (cx, cy), (a, b), ang = cv2.minAreaRect(Wp.astype(np.float32))
    yaw = ang if a >= b else ang + 90.0                          # 긴 변 방향
    yaw = (yaw + 90) % 180 - 90
    return (cx / 1000, cy / 1000, yaw), {"blob_px": int(st[k, cv2.CC_STAT_AREA]), "rect_mm": [round(max(a, b), 1), round(min(a, b), 1)]}


def seam_error_mm(est_seam, truth_wp):
    """추정 용접선 ↔ 같은 물리 면(바깥 법선이 가장 가까운 참 블록 면)의 밑동 선: 끝점 기준 최대 거리(mm)."""
    b = truth_wp.boxes[0]
    faces = face_edges(b.center[0], b.center[1], getattr(b, "yaw", 0.0), b.center[2] - b.half[2],
                       (2 * b.half[0], 2 * b.half[1], 2 * b.half[2]))     # 참 블록의 실제 치수(10-26 수정: 기본 치수를 쓰던 버그)
    n_est = np.asarray(est_seam.nb[:2], float)
    nw, P = max(faces, key=lambda f: float(f[0] @ n_est))
    A, B = np.asarray(P[0]), np.asarray(P[1]); ab = B - A
    d = []
    for p in np.asarray(est_seam.points, float):
        tt = np.clip((p - A) @ ab / (ab @ ab), 0, 1); d.append(np.linalg.norm((p - (A + tt * ab))[:2]))
    return float(max(d) * 1000)


def work_roi(kind):
    """상단 카메라에서 블록을 찾을 작업 영역(월드 xy 다각형, 받침면 높이)."""
    if kind == "block_pac":
        from . import pac_board as P
        lo, hi = P._bbox("pegboard"); wlo, _ = P._bbox("pegboard", zmin=P.BOARD_T + 5)
        return [P.to_irc([x, y, 0])[:2].tolist() for x, y in ((lo[0] + 3, lo[1] + 3), (hi[0] - 3, lo[1] + 3),
                                                              (hi[0] - 3, wlo[1] - 3), (lo[0] + 3, wlo[1] - 3))]
    return [(0.10, -0.25), (0.45, -0.25), (0.45, 0.25), (0.10, 0.25)]


def scan_block(img, K, R, t, kind, block_mm=None):
    """서버 scan 용: 상단 영상 → (seams, info). E81 에서 가장 좋았던 상단 전역 추정(coarse_pose)만 사용.
    블록 높이는 지정값(block_mm[2])을 쓰고, 길이·폭은 영상에서 잰 값(rect_mm)을 쓴다(블록이 바뀌어도, E83)."""
    from .scene import make_workpiece
    H = dims_m(block_mm)[2]
    c0, ci = coarse_pose(img, K, R, t, kind, work_roi(kind), height_m=H)
    if c0 is None:
        return [], {**ci, "error": ci.get("error", "블록을 찾지 못함")}
    meas = [ci["rect_mm"][0], ci["rect_mm"][1], round(H * 1000, 1)]
    wp = make_workpiece(kind, *c0, block_mm=meas)
    return [wp.seams[0]], {**ci, "joint_type": "fillet", "pose": {"kind": kind, "x0": round(c0[0], 4), "y0": round(c0[1], 4),
                                                                   "yaw_deg": round(c0[2], 2), "block_mm": meas}, "method": "block_coarse(E81)"}


FACE_NAMES = {"front": "로봇 쪽", "back": "먼 쪽", "left": "왼쪽", "right": "오른쪽"}


def face_seams(kind, x0, y0, yaw_deg, faces, block_mm=None):
    """블록 자세 + 면 목록(front=로봇 쪽, back=먼 쪽, left/right=로봇에서 블록을 볼 때 왼쪽/오른쪽) → 밑동 필릿 용접선들."""
    from .scene import Seam
    if isinstance(faces, str):
        faces = [f.strip() for f in faces.replace("+", ",").split(",") if f.strip()]
    al = {"앞": "front", "로봇쪽": "front", "뒤": "back", "왼쪽": "left", "좌측": "left", "좌": "left", "오른쪽": "right", "우측": "right", "우": "right"}
    faces = [al.get(f, f) for f in faces]
    bad = [f for f in faces if f not in FACE_NAMES]
    if bad:
        raise ValueError(f"알 수 없는 면 {bad} — front|back|left|right")
    F = face_edges(x0, y0, math.radians(yaw_deg), support_z(kind), dims_m(block_mm))
    d = np.array([x0, y0]) / max(math.hypot(x0, y0), 1e-9)
    dirs = {"front": -d, "back": d, "left": np.array([-d[1], d[0]]), "right": np.array([d[1], -d[0]])}
    out, used = [], set()
    for f in dict.fromkeys(faces):
        k = max(range(4), key=lambda i: float(F[i][0] @ dirs[f]))
        if k in used:
            continue
        used.add(k); nw, P = F[k]
        sm = Seam(f"S{len(out) + 1}", "fillet", [np.round(p, 5).tolist() for p in P], [0, 0, 1], [float(nw[0]), float(nw[1]), 0.0],
                  note=f"블록 밑동 필릿({FACE_NAMES[f]} 면 ↔ 받침면)")
        sm.face = f  # type: ignore[attr-defined]
        out.append(sm)
    return out


def placement_issues(kind, x0, y0, yaw_deg, block_mm=None):
    """블록이 받침 밖으로 나가거나(타공판 가장자리·세로 벽) 마커를 덮는지 → 경고 문장 목록(빈 목록이면 정상)."""
    L, W, _ = dims_m(block_mm)
    a = math.radians(yaw_deg); c, s_ = math.cos(a), math.sin(a)
    corners = [np.array([x0, y0]) + np.array([[c, -s_], [s_, c]]) @ np.array([sx * L / 2, sy * W / 2]) for sx in (-1, 1) for sy in (-1, 1)]
    out = []
    if kind == "block_pac":
        poly = np.array(work_roi(kind))                         # 타공판 윗면(세로 벽 앞까지, 3 mm 안쪽)
        xlo, xhi, ylo, yhi = poly[:, 0].min(), poly[:, 0].max(), poly[:, 1].min(), poly[:, 1].max()
        over = max(max(xlo - p[0], p[0] - xhi, ylo - p[1], p[1] - yhi) for p in corners)
        if over > 0:
            out.append(f"블록이 타공판(세로 벽 앞까지) 밖으로 {over * 1000:.0f} mm 나감 — 실물에선 놓을 수 없는 자리")
    from .scene import ARUCO_LAYOUT, ARUCO_SIZE
    for mid, (mx, my) in ARUCO_LAYOUT.items():
        r = ARUCO_SIZE * 320 / 240 / 2 + 0.005
        if any(abs(p[0] - mx) < r and abs(p[1] - my) < r for p in corners):
            out.append(f"블록이 ArUco 마커 {mid} 를 덮을 수 있음(카메라 보정 실패 위험)")
    return out
