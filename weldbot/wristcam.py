"""실물 손목 카메라(eye-in-hand) 장착 모델 (E62).

장착: wrist_yaw_link 의 구멍 2개(클레비스 뒤쪽 둥근 면, 바깥 법선 = 링크 −x) → 브래킷이 롤 축에서 up_mm 만큼
dir_deg 방향(0°=링크 +z, 90°=+y)으로 올려 카메라를 놓고, 토치 끝 너머 look_beyond_tip_mm 지점을 바라본다.
wrist_yaw_link 는 손목 롤을 따라 돌지 않고 토치 끝은 롤 축 위에 있으므로, 이 링크에서 본 토치 끝 위치는 롤과 무관하게
고정이다 → 카메라가 항상 토치 끝 주변(용접 지점)을 본다.
정확한 장착 자세는 손-눈 캘리브레이션(handeye.py) 결과가 있으면 그 값을 쓴다.
"""
from __future__ import annotations

import json
import math
import os

import numpy as np

from .scene import ROOT

CFG_PATH = os.path.join(ROOT, "config", "wrist_camera.json")
CAL_PATH = os.path.join(ROOT, "config", "wrist_camera_calibration.json")
# wrist_yaw_link → gripper_link 관절 원점(URDF), 롤 축 = +x
GRIPPER_ORIGIN = np.array([0.0561696629, 0.00050000725, -0.0183999937])
# 장착 링크별 '롤 축(+x) 위 원점' — 토치 끝은 이 점에서 +x 로 공구 길이만큼(롤 축 위)
AXIS_ORIGIN = {"wrist_yaw_link": GRIPPER_ORIGIN, "gripper_link": np.zeros(3)}


def load_config(overrides: dict | None = None) -> dict:
    cfg = json.load(open(CFG_PATH, encoding="utf-8")) if os.path.exists(CFG_PATH) else {"enabled": False}
    if overrides:
        cfg = {**cfg, **{k: v for k, v in overrides.items() if k != "bracket"}}
        if "bracket" in overrides:
            cfg["bracket"] = {**cfg.get("bracket", {}), **overrides["bracket"]}
    return cfg


def look_xyaxes(f, up_hint):
    """MuJoCo 카메라 xyaxes: 카메라는 −z 를 본다 → z = −f, y = up(f 에 직교화), x = y × z."""
    f = np.asarray(f, float) / np.linalg.norm(f)
    u = np.asarray(up_hint, float)
    y = u - (u @ f) * f
    if np.linalg.norm(y) < 1e-6:
        y = np.cross(f, [0, 1, 0])
    y /= np.linalg.norm(y)
    x = np.cross(y, -f)
    return x, y


def mount_pose(cfg: dict, tool_len: float):
    """링크 좌표의 (카메라 위치, x축, y축, 시선 f). 보정 파일이 있으면 그 값."""
    if cfg.get("calibration"):                              # 명시 보정값(시험·평가용)
        c = cfg["calibration"]; R = np.array(c["R_link_cam"]); p = np.array(c["p_link_cam"])
        return p, R[:, 0], R[:, 1], -R[:, 2]
    if os.path.exists(CAL_PATH) and not cfg.get("ignore_calibration"):
        c = json.load(open(CAL_PATH, encoding="utf-8"))
        if c.get("link") == cfg["link"]:
            R = np.array(c["R_link_cam"]); p = np.array(c["p_link_cam"])
            return p, R[:, 0], R[:, 1], -R[:, 2]
    mt = cfg.get("mount") or {}
    if mt.get("T_link_cam"):                                 # 실제 부품 배치(공식 SO-101 Hex-Nut 마운트 등, E62d)
        T = np.array(mt["T_link_cam"]); R = T[:3, :3]
        p = T[:3, 3] + R @ np.array([0.0, 0.0, mt.get("lens_front_m", 0.027)])   # 렌즈 앞면 바로 앞 = 광학 중심 근사
        f = R[:, 2]
        x, y = look_xyaxes(f, mt.get("up_hint", [0.0, 0.0, 1.0]))
        return p, x, y, f
    b = cfg.get("bracket", {})
    phi = math.radians(b.get("dir_deg", 0.0))
    radial = np.array([0.0, math.sin(phi), math.cos(phi)])         # 롤 축(x)에 수직, 0°=+z
    hole = np.array(cfg["hole_mid"])
    o = AXIS_ORIGIN.get(cfg["link"], GRIPPER_ORIGIN)
    axis_pt = np.array([hole[0], o[1], o[2]])                         # 구멍 위치의 롤 축 위 점
    p = axis_pt + radial * (b.get("up_mm", 40.0) / 1000) - np.array([b.get("back_mm", 0.0) / 1000, 0, 0])
    target = o + np.array([tool_len + cfg.get("look_beyond_tip_mm", 15.0) / 1000, 0, 0])
    f = target - p
    x, y = look_xyaxes(f, radial)
    return p, x, y, f / np.linalg.norm(f)


def add_to_mjcf(root, ET, cfg: dict, tool_len: float):
    """build_scene_xml 에서 호출: 링크 바디에 카메라·시선 사이트·카메라 몸체(충돌 포함)·브래킷을 붙인다."""
    if not cfg.get("enabled"):
        return
    body = next((b for b in root.iter("body") if b.get("name") == cfg["link"]), None)
    if body is None:
        return
    p, x, y, f = mount_pose(cfg, tool_len)
    ET.SubElement(body, "camera", name="wrist_cam_real", pos=" ".join(f"{v:.5f}" for v in p),
                  xyaxes=" ".join(f"{v:.5f}" for v in np.r_[x, y]), fovy=f"{cfg.get('fovy_deg', 70.0)}")
    # 시선 방향을 x축으로 하는 사이트(카메라 자세 IK 용: Kinematics(site=...) 가 사이트 x축을 '축'으로 씀)
    from scipy.spatial.transform import Rotation as Rot
    q = Rot.from_matrix(np.column_stack([f, y, np.cross(f, y)])).as_quat()
    ET.SubElement(body, "site", name="wrist_cam_view", pos=" ".join(f"{v:.5f}" for v in p),
                  quat=f"{q[3]:.6f} {q[0]:.6f} {q[1]:.6f} {q[2]:.6f}", size="0.002", rgba="0 1 1 0.5")
    mt = cfg.get("mount") or {}
    if mt.get("T_link_cam") and mt.get("mount_stl"):
        # 실제 부품 형상(메시)을 충돌 검사에 그대로 사용: 마운트(mm 단위 STL) + 카메라 모듈(m 단위 STL)
        asset = root.find("asset")
        hw = os.path.join(ROOT, "hardware", "wrist_cam_mount")
        ET.SubElement(asset, "mesh", name="wrist_cam_mount_mesh", file=os.path.join(hw, mt["mount_stl"]), scale="0.001 0.001 0.001")
        ET.SubElement(asset, "mesh", name="wrist_cam_module_mesh", file=os.path.join(hw, mt["camera_stl"]))
        for nm, key, mesh, rgba in (("wrist_cam_bracket", "T_link_mount", "wrist_cam_mount_mesh", "1 0.82 0.12 1"),
                                    ("wrist_cam_body", "T_link_cam", "wrist_cam_module_mesh", "0.1 0.1 0.12 1")):
            Tm = np.array(mt[key]); qm = Rot.from_matrix(Tm[:3, :3]).as_quat()
            ET.SubElement(body, "geom", name=nm, type="mesh", mesh=mesh, pos=" ".join(f"{v:.5f}" for v in Tm[:3, 3]),
                          quat=f"{qm[3]:.6f} {qm[0]:.6f} {qm[1]:.6f} {qm[2]:.6f}", rgba=rgba,
                          contype="1", conaffinity="1", group="2", mass="0.02")
        return
    # 카메라 모듈(32×32 mm UVC 기판 + 렌즈) — 충돌 검사 포함, 렌즈 면이 시선 방향
    zc = -f                                      # 카메라 +z = 시선 반대(뒤)
    ctr = p + zc * 0.009                         # 렌즈 뒤 9 mm 가 몸체 중심(몸체 앞면이 렌즈보다 2 mm 뒤 — 시선 광선이 자기 몸체에 안 걸림)
    Rq = Rot.from_matrix(np.column_stack([x, y, zc])).as_quat()
    ET.SubElement(body, "geom", name="wrist_cam_body", type="box", size="0.016 0.016 0.007",
                  pos=" ".join(f"{v:.5f}" for v in ctr), quat=f"{Rq[3]:.6f} {Rq[0]:.6f} {Rq[1]:.6f} {Rq[2]:.6f}",
                  rgba="0.1 0.1 0.12 1", contype="1", conaffinity="1", group="2", mass="0.01")
    hole = np.array(cfg["hole_mid"])
    ET.SubElement(body, "geom", name="wrist_cam_bracket", type="capsule", size="0.003",
                  fromto=" ".join(f"{v:.5f}" for v in np.r_[hole, ctr]), rgba="0.3 0.3 0.32 1",
                  contype="0", conaffinity="0", group="2", mass="0.005")


ROBOT_BODIES = ("shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_flex_link", "wrist_yaw_link",
                "gripper_link", "jaw_link", "torch")


def project(m, d, pts, cam="wrist_cam_real", W=640, H=480):
    """월드 점 → 화소(u, v), 카메라 앞이 아니면 nan."""
    cid = m.camera(cam).id
    Rc = d.cam_xmat[cid].reshape(3, 3); pc = d.cam_xpos[cid]
    f = 0.5 * H / math.tan(math.radians(m.cam_fovy[cid]) / 2)
    out = []
    for pt in np.asarray(pts, float):
        v = Rc.T @ (pt - pc)
        out.append([f * v[0] / -v[2] + W / 2, -f * v[1] / -v[2] + H / 2] if v[2] < -1e-3 else [np.nan, np.nan])
    return np.array(out)


def seam_visibility(m, d, seam_pts, cam="wrist_cam_real", W=640, H=480, margin=0.08):
    """용접선 점들 중 화면 안(가장자리 margin 제외) + 로봇에 안 가린 비율."""
    import mujoco
    cid = m.camera(cam).id
    Rc = d.cam_xmat[cid].reshape(3, 3); pc = d.cam_xpos[cid]
    f = 0.5 * H / math.tan(math.radians(m.cam_fovy[cid]) / 2)
    robot = {m.body(n).id for n in ROBOT_BODIES}
    gid = np.zeros(1, np.int32)
    vis = []
    for pt in np.asarray(seam_pts, float):
        v = Rc.T @ (pt - pc)
        if v[2] >= -1e-3:
            vis.append(False); continue
        u, w = f * v[0] / -v[2] + W / 2, -f * v[1] / -v[2] + H / 2
        if not (margin * W < u < (1 - margin) * W and margin * H < w < (1 - margin) * H):
            vis.append(False); continue
        dv = pt - pc; dist = np.linalg.norm(dv)
        dd = mujoco.mj_ray(m, d, pc, dv / dist, None, 1, -1, gid)
        vis.append(not (gid[0] >= 0 and dd < dist - 0.003 and m.geom_bodyid[gid[0]] in robot))
    return float(np.mean(vis)) if vis else 0.0


def hover_scan_pose(planner, seam, params=None, heights=(0.03, 0.05, 0.07, 0.09, 0.12), blends=(0.0, 0.35, 0.7), fracs=(0.5, 0.35, 0.65),
                    min_vis=0.8):
    """손목 카메라 스캔 자세(E64): 용접선 중간점 위로 토치 끝을 띄운 후보들(계획기의 토치 방향 u 와 수직 위를
    blend 비율로 섞은 방향으로 h 만큼) → IK(방향은 근사로 허용) → 충돌 없고 용접선이 가장 잘 보이는 자세.
    스캔은 용접 자세가 아니므로 토치 방향 오차는 상관없다(용접 자세 연장은 이미 기구학 한계 근처, E64 디버그).
    반환 (q, 가시율) | (None, 0)."""
    import mujoco
    from .weld_planner import WeldParams
    params = params or WeldParams()
    targets, _ = planner.seam_targets(seam, params)
    pts = np.asarray(seam.points, float)
    m = planner.m; d = mujoco.MjData(m)
    best = (None, 0.0, 0.0)
    for fr in fracs:
        tg = targets[int(fr * (len(targets) - 1))]
        for b in blends:
            dirv = (1 - b) * tg["u"] + b * np.array([0, 0, 1.0]); dirv /= np.linalg.norm(dirv)
            for h in heights:
                tip = tg["seam_pt"] + (params.standoff_mm / 1000 + h) * dirv
                r = planner.kin.ik_multi(tip, -dirv)
                if r.pos_err > 3e-3 or planner.collisions(r.q):
                    continue
                d.qpos[:6] = r.q; mujoco.mj_forward(m, d)
                v = seam_visibility(m, d, pts)
                uv = project(m, d, pts)
                length = float(np.nansum(np.linalg.norm(np.diff(uv, axis=0), axis=1))) if np.isfinite(uv).all() else 0.0
                # 시선 각: 판 면에서 30~55° 로 비스듬히, 용접선을 가로질러 볼수록 단차·틈(겹치기/맞대기 구별)이 잘 보인다(E64b)
                cid = m.camera("wrist_cam_real").id
                ray = tg["seam_pt"] - d.cam_xpos[cid]; ray /= np.linalg.norm(ray)
                elev = math.degrees(math.asin(min(1.0, -ray[2])))
                sd = pts[-1] - pts[0]; sd /= np.linalg.norm(sd) + 1e-9
                across = math.sqrt(max(0.0, 1 - (ray @ sd) ** 2 / max(1e-9, 1 - ray[2] ** 2))) if abs(ray[2]) < 0.999 else 0.0
                g = math.exp(-((elev - 42.0) / 15.0) ** 2) * (0.6 + 0.4 * across)
                score = v * min(length, 400.0) * (0.4 + 0.6 * g)   # 다 보이고, 크게, 비스듬히 가로질러
                if v >= min_vis and score > best[2]:
                    best = (r.q, v, score)
    return (best[0], best[1]) if best[0] is not None else (None, 0.0)


def robot_mask(m, d, cam="wrist_cam_real", W=640, H=480):
    """디지털 트윈을 (측정 관절각) 그대로 분할 렌더 → 손목 영상에서 로봇(팔·그리퍼·토치·카메라 브래킷)이 차지하는 화소.
    실물에서도 같은 방법: 엔코더 관절각 + 손-눈 보정 카메라로 트윈을 그려 로봇 영역을 지운다."""
    import mujoco
    r = mujoco.Renderer(m, H, W); r.enable_segmentation_rendering()
    r.update_scene(d, camera=m.camera(cam).id); seg = r.render(); r.close()
    gid = np.where(seg[:, :, 1] == mujoco.mjtObj.mjOBJ_GEOM, seg[:, :, 0], -1)   # 사이트 등 다른 객체 id 를 geom id 로 오인 금지
    robot = np.array([m.body(n).id for n in ROBOT_BODIES])
    bod = np.where(gid >= 0, m.geom_bodyid[np.clip(gid, 0, m.ngeom - 1)], -1)
    return np.isin(bod, robot)


def remove_robot(img, mask, dilate_px=6):
    """로봇 화소를 주변 테이블 색으로 칠함(용접선 검출이 그리퍼 모서리를 선으로 잡지 않게)."""
    import cv2
    mk = cv2.dilate(mask.astype(np.uint8), np.ones((dilate_px * 2 + 1,) * 2, np.uint8)) > 0
    out = img.copy()
    border = np.concatenate([img[:6].reshape(-1, 3), img[-6:].reshape(-1, 3), img[:, :6].reshape(-1, 3), img[:, -6:].reshape(-1, 3)])
    out[mk] = np.median(border, axis=0).astype(np.uint8)
    return out


def upright_roi(img, m, d, roi_pts, cam="wrist_cam_real", out_size=448, margin=0.35):
    """VLM 입력용: 월드 '위'가 영상 위로 오게 회전 + 공작물 영역(roi_pts 투영) 확대 자르기."""
    import cv2
    H, W = img.shape[:2]
    cid = m.camera(cam).id
    Rc = d.cam_xmat[cid].reshape(3, 3)
    up_cam = Rc.T @ np.array([0, 0, 1.0])               # 월드 위 → 카메라 좌표
    ang = math.degrees(math.atan2(-up_cam[0], up_cam[1]))  # 영상에서 위 방향이 −v 축에 오도록
    M = cv2.getRotationMatrix2D((W / 2, H / 2), -ang, 1.0)
    rot = cv2.warpAffine(img, M, (W, H), borderMode=cv2.BORDER_REPLICATE)
    uv = project(m, d, roi_pts, cam, W, H)
    uv = uv[np.isfinite(uv).all(1)]
    if len(uv) < 2:
        return rot
    uvr = (M[:, :2] @ uv.T).T + M[:, 2]
    lo, hi = uvr.min(0), uvr.max(0); c = (lo + hi) / 2; half = max(hi - lo) * (0.5 + margin)
    x0, y0 = int(max(0, c[0] - half)), int(max(0, c[1] - half)); x1, y1 = int(min(W, c[0] + half)), int(min(H, c[1] + half))
    crop = rot[y0:y1, x0:x1]
    return cv2.resize(crop, (out_size, out_size), interpolation=cv2.INTER_CUBIC) if crop.size else rot


# ---------------------------------------------------------------- 렌즈 내부 파라미터·왜곡 보정(실물 손목 카메라)
# 권장 카메라 Innomaker U20CAM-1080P(32×32, M12 f2.8, 대각 130°)는 왜곡이 크다. 파이프라인(손-눈 보정·모델 정합·로봇 마스크)은
# 트윈과 같은 핀홀(fovy_deg, width×height)을 가정하므로, 실물 영상은 들어오는 즉시 그 핀홀로 왜곡 보정한다.
INTR_PATH = os.path.join(ROOT, "config", "wrist_camera_intrinsics.json")
_UNDIST = {}


def load_intrinsics() -> dict | None:
    try:
        return json.load(open(INTR_PATH, encoding="utf-8"))
    except Exception:
        return None


def model_K(cfg: dict | None = None):
    """트윈 카메라(핀홀)의 내부 행렬 — 왜곡 보정 결과가 맞춰야 하는 목표."""
    cfg = cfg or load_config()
    W, H = int(cfg.get("width", 640)), int(cfg.get("height", 480))
    f = 0.5 * H / math.tan(math.radians(cfg.get("fovy_deg", 70.0)) / 2)
    return np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.0]]), (W, H)


def undistort(img, intr: dict | None = None, cfg: dict | None = None):
    """실물 영상 → 트윈 핀홀 영상. 내부 파라미터 파일이 없으면 None(호출 측이 거부)."""
    import cv2
    intr = intr if intr is not None else load_intrinsics()
    if not intr:
        return None
    Km, (W, H) = model_K(cfg)
    if (img.shape[1], img.shape[0]) != tuple(intr["size"]):
        img = cv2.resize(img, tuple(intr["size"]), interpolation=cv2.INTER_AREA)
    key = (json.dumps(intr["K"]), json.dumps(intr["dist"]), W, H, float(Km[0, 0]))
    if key not in _UNDIST:
        _UNDIST.clear()
        _UNDIST[key] = cv2.initUndistortRectifyMap(np.array(intr["K"]), np.array(intr["dist"]), None, Km, (W, H), cv2.CV_16SC2)
    m1, m2 = _UNDIST[key]
    return cv2.remap(img, m1, m2, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)


def grab_wrist_camera(dev, cfg: dict | None = None, raw=False):
    """실물 손목 카메라 한 장(RGB, 왜곡 보정 후 트윈 핀홀). 장치 없음 → None, 내부 파라미터 없음 → None(raw=False 일 때)."""
    import cv2
    cfg = cfg or load_config()
    intr = load_intrinsics()
    size = tuple(intr["size"]) if intr else (int(cfg.get("width", 640)), int(cfg.get("height", 480)))
    from .live_cameras import shared_frame
    handled, rgb = shared_frame(dev)
    if handled:
        if rgb is None:
            return None
        return rgb if raw else undistort(rgb, intr, cfg)
    cap = cv2.VideoCapture(dev)
    try:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))       # U20CAM: YUY2 는 고해상도에서 5 fps
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0]); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
        ok, f = False, None
        for _ in range(4):                                                  # 자동 노출 안정·버퍼 비우기
            ok, f = cap.read()
    finally:
        cap.release()
    if not ok:
        return None
    rgb = cv2.cvtColor(f, cv2.COLOR_BGR2RGB)
    return rgb if raw else undistort(rgb, intr, cfg)
