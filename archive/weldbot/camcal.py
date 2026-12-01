"""스캔마다 같은 영상 속 ArUco 마커로 카메라 외부보정(R, t)을 다시 추정 (E49b).

카메라가 조금만 밀려도(1° ≈ 55 cm 높이에서 9.6 mm) 용접선 위치가 cm 단위로 틀어지므로,
고정 보정값을 초기값으로 두고 마커 모서리 16점으로 LM 정제한다.
- 마커: DICT_4X4_50, ID 0~3, 테이블 위 알려진 중심(ARUCO_LAYOUT), 한 변 ARUCO_SIZE(m)
- 붙인 방향(0/90/180/270°)은 재투영 오차가 가장 작은 쪽으로 자동 추정
반환 R, t 는 MuJoCo 카메라 규약(R = 카메라→월드, -z 전방, +y 위) — vision.pixel_to_plane 과 호환.
"""
from __future__ import annotations

import math

import cv2
import numpy as np

from .scene import ARUCO_LAYOUT, ARUCO_SIZE

_CV2MJ = np.diag([1.0, -1.0, -1.0])


def detect_corners(img_rgb):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det = cv2.aruco.ArucoDetector(d, p)
    corners, ids, _ = det.detectMarkers(cv2.cvtColor(img_rgb, cv2.COLOR_RGB2GRAY))
    out = {}
    if ids is not None:
        for c, i in zip(corners, ids.ravel()):
            if int(i) in ARUCO_LAYOUT:
                out[int(i)] = c[0].astype(np.float64)       # TL, TR, BR, BL (마커 이미지 기준)
    return out


def _world_corners(mid, rot_k):
    """마커 이미지 모서리(TL,TR,BR,BL)의 월드 좌표. rot_k: 마커 '위'가 가리키는 방향(+x 기준 90°×k)."""
    cx, cy = ARUCO_LAYOUT[mid]
    h = ARUCO_SIZE / 2
    a = rot_k * math.pi / 2
    up = np.array([math.cos(a), math.sin(a)])
    right = np.array([up[1], -up[0]])                       # 위에서 볼 때 위쪽의 오른쪽
    pts = [(-1, 1), (1, 1), (1, -1), (-1, -1)]              # (오른쪽, 위) 부호: TL TR BR BL
    return np.array([[*(np.array([cx, cy]) + h * (sx * right + sy * up)), 0.0] for sx, sy in pts])


def _to_cv(R_mj, t):
    R_cw = np.asarray(R_mj) @ _CV2MJ                       # 카메라(OpenCV)→월드
    R_wc = R_cw.T
    rvec, _ = cv2.Rodrigues(R_wc)
    tvec = -R_wc @ np.asarray(t, float)
    return rvec, tvec.reshape(3, 1)


def _from_cv(rvec, tvec):
    R_wc, _ = cv2.Rodrigues(rvec)
    R_cw = R_wc.T
    return R_cw @ _CV2MJ, (-R_cw @ tvec).ravel()


def refine_extrinsics(img_rgb, K, R0, t0, min_markers=3):
    """→ (R, t, info). 마커 부족·실패 시 (R0, t0, info{ok: False})."""
    K = np.asarray(K, float)
    found = detect_corners(img_rgb)
    info = {"markers": sorted(found), "ok": False}
    if len(found) < min_markers:
        info["reason"] = f"마커 {len(found)}개(<{min_markers})"
        return np.asarray(R0), np.asarray(t0), info
    rvec0, tvec0 = _to_cv(R0, t0)
    pix = np.concatenate([found[k] for k in sorted(found)])
    best = None
    for rk in range(4):                                     # 붙인 방향 자동 추정
        obj = np.concatenate([_world_corners(k, rk) for k in sorted(found)])
        ok, rvec, tvec = cv2.solvePnP(obj, pix, K, None, rvec0.copy(), tvec0.copy(), useExtrinsicGuess=True,
                                      flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        rvec, tvec = cv2.solvePnPRefineLM(obj, pix, K, None, rvec, tvec)
        proj, _ = cv2.projectPoints(obj, rvec, tvec, K, None)
        err = float(np.linalg.norm(proj[:, 0] - pix, axis=1).mean())
        if best is None or err < best[0]:
            best = (err, rk, rvec, tvec)
    if best is None:
        info["reason"] = "solvePnP 실패"
        return np.asarray(R0), np.asarray(t0), info
    err, rk, rvec, tvec = best
    R, t = _from_cv(rvec, tvec)
    dR = np.asarray(R0).T @ R
    info.update(ok=err < 2.0, reproj_px=round(err, 3), orientation_deg=90 * rk,
                shift_mm=round(float(np.linalg.norm(t - np.asarray(t0))) * 1000, 2),
                rot_deg=round(float(np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))), 3))
    if not info["ok"]:
        info["reason"] = f"재투영 오차 {err:.2f}px 과대"
        return np.asarray(R0), np.asarray(t0), info
    return R, t, info


def mask_markers(img_rgb, corners: dict | None = None, margin_px: int = 12):
    """검출된 ArUco 마커(+흰 테두리 여유)를 테이블 색으로 덮는다 — 용접선 CV 가 마커 테두리를
    직선으로 오인하지 않게(E49b: 마커 있는 장면에서 50~128 mm 오검출). → (마스킹된 영상, 마커 수)"""
    corners = detect_corners(img_rgb) if corners is None else corners
    if not corners:
        return img_rgb, 0
    out = img_rgb.copy()
    h, w = out.shape[:2]
    border = np.concatenate([out[:6].reshape(-1, 3), out[-6:].reshape(-1, 3),
                             out[:, :6].reshape(-1, 3), out[:, -6:].reshape(-1, 3)])
    fill = tuple(int(v) for v in np.median(border, axis=0))
    for quad in corners.values():
        c = quad.mean(axis=0)
        grown = c + (quad - c) * 1.0 + np.sign(quad - c) * margin_px   # 흰 테두리까지 덮도록 확장
        side = np.linalg.norm(quad[0] - quad[1])
        grown = c + (quad - c) * (1.0 + 2.0 * (side * 0.25 + margin_px) / max(side, 1.0))
        cv2.fillConvexPoly(out, np.round(grown).astype(np.int32), fill)
    return out, len(corners)


def solve_extrinsics(img_rgb, K, min_markers=3):
    """사전값 없이 외부보정 추정(설치 직후 1회 보정용). 모서리 16점 IPPE → LM, 붙인 방향 자동 추정.
    → (R, t, info) | 실패 시 RuntimeError"""
    K = np.asarray(K, float)
    found = detect_corners(img_rgb)
    if len(found) < min_markers:
        raise RuntimeError(f"마커 {len(found)}개 검출(≥{min_markers} 필요): {sorted(found)}")
    pix = np.concatenate([found[k] for k in sorted(found)])
    best = None
    for rk in range(4):
        obj = np.concatenate([_world_corners(k, rk) for k in sorted(found)])
        ok, rvec, tvec = cv2.solvePnP(obj, pix, K, None, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            continue
        rvec, tvec = cv2.solvePnPRefineLM(obj, pix, K, None, rvec, tvec)
        proj, _ = cv2.projectPoints(obj, rvec, tvec, K, None)
        err = float(np.linalg.norm(proj[:, 0] - pix, axis=1).mean())
        if best is None or err < best[0]:
            best = (err, rk, rvec, tvec)
    err, rk, rvec, tvec = best
    R, t = _from_cv(rvec, tvec)
    return R, t, {"markers": sorted(found), "reproj_px": round(err, 3), "orientation_deg": 90 * rk}
