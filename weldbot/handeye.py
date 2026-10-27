"""손목 카메라 손-눈(eye-in-hand) 캘리브레이션 (E63).

손목 카메라가 여러 자세에서 테이블 ArUco 마커(위치를 아는 4장)를 본다 → 자세마다 PnP 로 카메라의 월드 자세 T_wc,
엔코더 FK 로 장착 링크의 월드 자세 T_wl → 장착 변환 X = T_wl⁻¹·T_wc. 자세별 X 를 평균해 초기값을 잡고,
모든 자세의 마커 모서리 재투영 오차를 함께 최소화(LM)해 X 를 정밀화한다.
브래킷 치수·3D 프린트 공차·나사 유격을 몰라도 실제 장착 자세가 나온다 → config/wrist_camera_calibration.json.
"""
from __future__ import annotations

import json
import os

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

from .camcal import _from_cv, _to_cv, _world_corners, detect_corners, solve_extrinsics
from .wristcam import CAL_PATH


def observe(img_rgb, K, T_wl, min_markers=1):
    """한 자세의 관측: (T_wl, 물체점, 화소점, PnP 카메라 자세) | 마커 부족 시 None.
    손목 카메라는 테이블에 가까워 25 cm 간격 마커가 1~2개만 보인다 → 마커 1개(모서리 4점)도 받고,
    자세별 PnP 의 모호성(IPPE 뒤집힘)은 solve() 에서 설계값 기준 이상치 제거 + 전체 재투영 LM 으로 흡수."""
    try:
        R, t, info = solve_extrinsics(img_rgb, K, min_markers=min_markers)
    except RuntimeError:
        return None
    found = detect_corners(img_rgb)
    rk = info["orientation_deg"] // 90
    obj = np.concatenate([_world_corners(k, rk) for k in sorted(found)])
    pix = np.concatenate([found[k] for k in sorted(found)])
    return {"T_wl": T_wl, "obj": obj, "pix": pix, "R_wc": R, "t_wc": t, "reproj_px": info["reproj_px"], "markers": len(found)}


def _T(R, p):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p
    return T


def _rot_deg(Ra, Rb):
    return float(np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1))))


def solve(obs: list, K, X0=None, gate_mm=25.0, gate_deg=12.0) -> dict:
    """X = (R_link_cam, p_link_cam) 추정. R 은 MuJoCo 카메라 규약(열 = 카메라 x·y·z, z = 시선 반대).
    X0(설계 장착값)가 있으면 자세별 PnP 결과 중 설계값과 gate 이상 다른 것(뒤집힌 해 등)을 버리고 X0 에서 시작."""
    K = np.asarray(K, float)
    Xs = [np.linalg.inv(o["T_wl"]) @ _T(o["R_wc"], o["t_wc"]) for o in obs]
    if X0 is not None:
        keep = [i for i, X in enumerate(Xs) if np.linalg.norm(X[:3, 3] - X0[:3, 3]) * 1000 < gate_mm
                and _rot_deg(X[:3, :3], X0[:3, :3]) < gate_deg]
        obs = [obs[i] for i in keep]; Xs = [Xs[i] for i in keep]
        if len(obs) < 3:
            raise RuntimeError(f"유효 자세 {len(obs)}개(≥3 필요) — 마커가 보이는 자세를 늘리세요")
    p0 = np.mean([X[:3, 3] for X in Xs], axis=0)
    U, _, Vt = np.linalg.svd(sum(X[:3, :3] for X in Xs))      # 회전 평균(투영)
    R0 = U @ Vt
    x0 = np.r_[Rot.from_matrix(R0).as_rotvec(), p0]

    def resid(x):
        X = _T(Rot.from_rotvec(x[:3]).as_matrix(), x[3:])
        out = []
        for o in obs:
            Twc = o["T_wl"] @ X
            rvec, tvec = _to_cv(Twc[:3, :3], Twc[:3, 3])
            proj, _ = cv2.projectPoints(o["obj"], rvec, tvec, K, None)
            out.append((proj[:, 0] - o["pix"]).ravel())
        return np.concatenate(out)
    r = least_squares(resid, x0, method="lm")
    R = Rot.from_rotvec(r.x[:3]).as_matrix()
    rms = float(np.sqrt(np.mean(r.fun ** 2)))
    spread = float(np.mean([np.linalg.norm(X[:3, 3] - p0) for X in Xs]) * 1000)
    return {"R_link_cam": R, "p_link_cam": r.x[3:], "reproj_rms_px": rms, "n_poses": len(obs),
            "init_spread_mm": spread}


def save(result: dict, link: str, path: str = CAL_PATH):
    js = {"link": link, "R_link_cam": np.round(result["R_link_cam"], 8).tolist(),
          "p_link_cam": np.round(result["p_link_cam"], 6).tolist(),
          "reproj_rms_px": round(result["reproj_rms_px"], 3), "n_poses": result["n_poses"]}
    os.makedirs(os.path.dirname(path), exist_ok=True)
    json.dump(js, open(path, "w"), ensure_ascii=False, indent=1)
    return path
