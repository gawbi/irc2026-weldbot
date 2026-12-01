"""기구학 캘리브레이션(E54): 토치 ArUco 마커를 상단 카메라로 보며 관절 영점 오차 + 토치 장착 변환 추정.

실물 팔의 URDF 형상은 CAD 와 맞아도, (1) 서보 영점 캘리브레이션 잔여 오차(관절당 ~1~2°)와
(2) 토치를 그리퍼에 물린 위치·각도는 실측해야 한다. 팔 끝 30 cm 에서 1° ≈ 5 mm.

측정: 자세 q_i 마다 상단 카메라 영상에서 토치 마커(ID 10, 한 변 TOOL_MARKER.size)의 6D 자세를 solvePnP 로 구하고,
      테이블 마커로 재보정한 카메라 외부보정으로 월드 좌표로 바꾼다.
모델: 마커 월드자세 = FK_gripper(q_i + δq) ∘ T_mount(p, r) ∘ T_marker(토치 위 고정 위치)
추정: least_squares 로 δq(6) + T_mount(위치 3 + 회전 3) — 위치 잔차(mm) + 자세 잔차(rad, 가중 20 mm/rad) + 작은 사전(prior)
결과: config/tool_calibration.json (pos, quat, length) + 관절 영점 보정(δq) → 실기 캘리브레이션에 반영.
"""
from __future__ import annotations

import json
import math
import os

import cv2
import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

from .scene import ARM_JOINTS, ROOT, TOOL_MARKER, tool_mount

_CV2MJ = np.diag([1.0, -1.0, -1.0])


# ---------------------------------------------------------------- 측정
def marker_pose_world(img_rgb, K, R_cam, t_cam, marker_id=None, size=None):
    """→ (R_wm 3x3, p_wm 3) 마커 월드 자세(마커 좌표: x=이미지 오른쪽, y=위, z=바깥 법선). 없으면 None."""
    marker_id = TOOL_MARKER["id"] if marker_id is None else marker_id
    size = TOOL_MARKER["size"] if size is None else size
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    corners, ids, _ = cv2.aruco.ArucoDetector(d, p).detectMarkers(cv2.cvtColor(img_rgb, cv2.COLOR_RGB2GRAY))
    if ids is None or marker_id not in ids.ravel():
        return None
    c = corners[list(ids.ravel()).index(marker_id)][0].astype(np.float64)
    h = size / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)   # TL TR BR BL
    ok, rvec, tvec = cv2.solvePnP(obj, c, np.asarray(K, float), None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    R_cm, _ = cv2.Rodrigues(rvec)                     # 마커 → 카메라(OpenCV)
    R_wc_cv = np.asarray(R_cam) @ _CV2MJ               # 카메라(OpenCV) → 월드
    R_wm = R_wc_cv @ R_cm
    p_wm = R_wc_cv @ tvec.ravel() + np.asarray(t_cam)
    return R_wm, p_wm


# ---------------------------------------------------------------- 모델
class GripperFK:
    def __init__(self, model):
        self.m = model
        self.d = mujoco.MjData(model)
        self.qadr = [model.jnt_qposadr[model.joint(j).id] for j in ARM_JOINTS]
        self.gid = model.body("gripper_link").id

    def __call__(self, q6):
        self.d.qpos[self.qadr] = q6
        mujoco.mj_kinematics(self.m, self.d)
        return self.d.xmat[self.gid].reshape(3, 3).copy(), self.d.xpos[self.gid].copy()


def marker_in_torch():
    """토치 좌표에서 마커 자세: 위치 TOOL_MARKER.pos, 법선=토치 +z, 마커 이미지 '위'=토치 +x (scene 의 box 텍스처 방향)."""
    return np.eye(3), np.asarray(TOOL_MARKER["pos"], float)


def predict(fk, q6, dq, mount_p, mount_r, R_tm, p_tm):
    R_g, p_g = fk(np.asarray(q6) + dq)
    R_mount = Rot.from_rotvec(mount_r).as_matrix()
    R_t = R_g @ R_mount
    p_t = p_g + R_g @ mount_p
    return R_t @ R_tm, p_t + R_t @ p_tm, R_t, p_t


def solve(fk, qs, meas, mount0, w_rot=0.02, prior_dq=np.deg2rad(3.0), prior_mount=0.01):
    """qs: 명령(엔코더) 관절각 목록, meas: [(R_wm, p_wm)] → dict(dq, mount_pos, mount_rotvec, rms)"""
    R_tm0, p_tm = marker_in_torch()
    p0 = np.asarray(mount0["pos"], float)
    r0 = Rot.from_quat(np.r_[mount0["quat"][1:], mount0["quat"][0]]).as_rotvec()
    # 마커 자체의 이미지 방향(위/오른쪽)은 부착 시 90° 단위로 돌아갈 수 있음 → 4가지 중 최적
    best = None
    for k in range(4):
        R_tm = R_tm0 @ Rot.from_euler("z", k * math.pi / 2).as_matrix()

        def res(x):
            dq, mp, mr = x[:6], x[6:9], x[9:12]
            out = []
            for q, (Rm, pm) in zip(qs, meas):
                Rp, pp, _, _ = predict(fk, q, dq, mp, mr, R_tm, p_tm)
                out.extend((pp - pm) * 1000.0)
                out.extend(Rot.from_matrix(Rp.T @ Rm).as_rotvec() * w_rot * 1000.0)
            out.extend(dq / prior_dq * 0.3)                 # 약한 사전: 영점 오차는 수 도 이내
            out.extend((mp - p0) / prior_mount * 0.3)
            return np.asarray(out)

        x0 = np.r_[np.zeros(6), p0, r0]
        r = least_squares(res, x0, x_scale="jac", max_nfev=400)
        n = len(qs)
        pos_res = r.fun[:6 * n].reshape(n, 6)[:, :3]
        rms = float(np.sqrt((pos_res ** 2).sum(1).mean()))
        if best is None or rms < best["rms_mm"]:
            best = {"dq": r.x[:6], "mount_pos": r.x[6:9], "mount_rotvec": r.x[9:12], "rms_mm": rms,
                    "marker_rot_k": k}
    return best


def save_tool_calibration(result, path=None, length=None, tool_name=None):
    """공통 파일(관절 영점 + 보정 때 쓴 공구 장착값, "tool" 기록)과 공구별 파일(장착값)을 함께 저장(E60)."""
    from .tools import get_tool
    tool_name = tool_name or get_tool()["name"]
    path = path or os.path.join(ROOT, "config", "tool_calibration.json")
    q = Rot.from_rotvec(result["mount_rotvec"]).as_quat()       # x y z w
    out = {"tool": tool_name, "pos": np.round(result["mount_pos"], 6).tolist(), "quat": np.round([q[3], q[0], q[1], q[2]], 8).tolist(),
           "length": length or tool_mount(name=tool_name)["length"],
           "joint_zero_offset_rad": dict(zip(ARM_JOINTS, np.round(result["dq"], 6).tolist())),
           "fit_rms_mm": round(result["rms_mm"], 3)}
    os.makedirs(os.path.dirname(path), exist_ok=True)
    json.dump(out, open(path, "w"), ensure_ascii=False, indent=1)
    per = os.path.join(os.path.dirname(path), f"tool_calibration_{tool_name}.json")
    json.dump({k: out[k] for k in ("tool", "pos", "quat", "length", "fit_rms_mm")}, open(per, "w"), ensure_ascii=False, indent=1)
    return out
