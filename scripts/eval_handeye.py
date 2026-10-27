"""E63/E64: 손목 카메라 손-눈 캘리브레이션 시뮬 검증 + 손목 카메라 스캔(용접선 위치·이음 종류).
'실물' = 추천 브래킷(80 mm·135°)에 제작 오차(높이·방향·후퇴·시선) 를 넣은 모델, '명목' = 설계값.
1) 캘리브레이션 자세 N개(손목 카메라가 테이블 마커를 내려다봄, IK·충돌 검사) → 실물 렌더(잡음 σ2) → 추정 X vs 참값
2) 스캔 자세(로봇 쪽 위에서 용접선을 비스듬히 봄)에서 용접선 검출: 명목 X / 보정 X / 참 X 로 역투영 → 정답 대비 횡오차
3) 같은 손목 영상으로 VLM 이음 종류 판정(경사 시점 — 별도 경사 카메라 없이)
결과: experiments/E63_handeye.json"""
import json, sys, time
sys.path.insert(0, ".")
import weldbot  # noqa
import numpy as np, mujoco, cv2
from scipy.spatial.transform import Rotation as Rot
from weldbot.scene import build_model, make_workpiece, HOME_Q
from weldbot.kinematics import Kinematics
from weldbot.weld_planner import WeldPlanner
from weldbot.render import CamRenderer, camera_matrices
from weldbot.handeye import observe, solve
from weldbot.vision import detect_seams, seam_error_mm, vlm_classify
from weldbot.camcal import detect_corners, mask_markers
from weldbot.wristcam import hover_scan_pose, robot_mask, remove_robot, upright_roi
from weldbot.wrist_locate import WristLocator

SEED = int(sys.argv[1]) if len(sys.argv) > 1 else 0
USE_VLM = "--vlm" in sys.argv
rng = np.random.default_rng(SEED)
W, H = 640, 480
NOM = {"ignore_calibration": True}
from weldbot.wristcam import load_config
_CFG = load_config(); LINK = _CFG["link"]
if (_CFG.get("mount") or {}).get("T_link_cam"):
    # 실제 부품(공식 마운트, E62d): 프린트 공차·나사 유격·기판 고정 오차 → 카메라 자세 각 축 ±2 mm, 1.5~3° 기울어짐
    _T = np.array(_CFG["mount"]["T_link_cam"]); _ax = rng.normal(size=3); _ax /= np.linalg.norm(_ax)
    _Tp = _T.copy(); _Tp[:3, :3] = Rot.from_rotvec(_ax * np.deg2rad(rng.uniform(1.5, 3.0))).as_matrix() @ _T[:3, :3]
    _Tp[:3, 3] = _T[:3, 3] + rng.uniform(-0.002, 0.002, 3)
    ERR = {"ignore_calibration": True, "mount": {**_CFG["mount"], "T_link_cam": _Tp.tolist()}}
else:
    _B = _CFG["bracket"]              # 설계 브래킷(설정 파일) + 제작 오차
    ERR = {"ignore_calibration": True, "bracket": {"up_mm": _B["up_mm"] + rng.uniform(-4, 4), "dir_deg": _B["dir_deg"] + rng.uniform(-4, 4),
                                                   "back_mm": _B.get("back_mm", 0.0) + rng.uniform(-3, 3)},
           "look_beyond_tip_mm": 15 + rng.uniform(-15, 15)}


def link_T(m, d, name=None):
    name = name or LINK
    b = m.body(name).id; T = np.eye(4); T[:3, :3] = d.xmat[b].reshape(3, 3); T[:3, 3] = d.xpos[b]; return T


def cam_T(m, d):
    c = m.camera("wrist_cam_real").id; T = np.eye(4); T[:3, :3] = d.cam_xmat[c].reshape(3, 3); T[:3, 3] = d.cam_xpos[c]; return T


def noisy(img):
    return np.clip(img.astype(np.float32) + rng.normal(0, 2.0, img.shape), 0, 255).astype(np.uint8)


def look_pose(kin, pl, p, target, tries=6):
    ax = target - p; ax /= np.linalg.norm(ax)
    r = kin.ik_multi(p, ax)
    if r.pos_err < 3e-3 and r.ang_err < np.deg2rad(4) and not pl.collisions(r.q):
        return r.q
    return None


# ---- 1) 캘리브레이션
m_nom = build_model(None, save=False, markers=True, wristcam=NOM)
m_real = build_model(None, save=False, markers=True, wristcam=ERR)
kin = Kinematics(m_nom, site="wrist_cam_view"); pl = WeldPlanner(m_nom, HOME_Q)
d_nom, d_real = mujoco.MjData(m_nom), mujoco.MjData(m_real)
r_real = CamRenderer(m_real, W, H)
K = np.array(camera_matrices(m_real, d_real, "wrist_cam_real", W, H)[0])
obs, tried = [], 0
t0 = time.time()
kin_t = Kinematics(m_nom)            # 토치 끝 IK(카메라 시선은 토치 축과 거의 같은 방향이라 카메라 직접 IK 는 대부분 불가)
while len(obs) < 30 and tried < 300:
    tried += 1
    tip = np.array([0.24 + rng.uniform(-0.05, 0.05), rng.uniform(-0.07, 0.07), rng.uniform(0.08, 0.16)])
    el = np.deg2rad(rng.uniform(30, 60)); az = np.arctan2(tip[1], tip[0]) + rng.uniform(-0.8, 0.8)
    ax = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el)])
    r_ = kin_t.ik_multi(tip, ax)
    if r_.pos_err > 3e-3 or pl.collisions(r_.q):
        continue
    q = r_.q
    d_nom.qpos[:6] = q; mujoco.mj_forward(m_nom, d_nom); d_real.qpos[:6] = q; mujoco.mj_forward(m_real, d_real)
    o = observe(noisy(r_real.render(d_real, "wrist_cam_real")), K, link_T(m_nom, d_nom))
    if o is not None:
        obs.append(o)
d_nom.qpos[:6] = HOME_Q[:6]; mujoco.mj_forward(m_nom, d_nom)
X_nom = np.linalg.inv(link_T(m_nom, d_nom)) @ cam_T(m_nom, d_nom)
res = solve(obs, K, X0=X_nom)
X_true = np.linalg.inv(link_T(m_real, d_real)) @ cam_T(m_real, d_real)


def xerr(Ra, pa, X):
    dR = Ra.T @ X[:3, :3]
    return round(float(np.linalg.norm(pa - X[:3, 3]) * 1000), 2), round(float(np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))), 3)
calib = {"poses": len(obs), "used": res["n_poses"], "tried": tried, "reproj_rms_px": round(res["reproj_rms_px"], 3),
         "nominal_vs_true(mm,deg)": xerr(X_nom[:3, :3], X_nom[:3, 3], X_true),
         "calibrated_vs_true(mm,deg)": xerr(res["R_link_cam"], res["p_link_cam"], X_true), "wall_s": round(time.time() - t0, 1),
         "mount_error": ERR}
print("calib", json.dumps(calib, ensure_ascii=False), flush=True)
X_cal = np.eye(4); X_cal[:3, :3] = res["R_link_cam"]; X_cal[:3, 3] = res["p_link_cam"]

# ---- 2) 손목 카메라 스캔
rows = []
for kind in ["fillet", "lap", "butt", "circle"]:
    for j in range(4):
        x0, y0, yaw = 0.27 + rng.uniform(-0.02, 0.02), rng.uniform(-0.03, 0.03), (0 if kind == "circle" else rng.uniform(-12, 12))
        wp = make_workpiece(kind, x0=x0, y0=y0, yaw_deg=yaw)
        mr = build_model(wp, save=False, markers=True, wristcam=ERR); mn = build_model(wp, save=False, markers=True, wristcam=NOM)
        q, vis = hover_scan_pose(WeldPlanner(mn, HOME_Q), wp.seams[0])
        if q is None:
            rows.append({"kind": kind, "scan_pose": False}); print(kind, "no scan pose", flush=True); continue
        dr = mujoco.MjData(mr); dr.qpos[:6] = q; mujoco.mj_forward(mr, dr)
        dn = mujoco.MjData(mn); dn.qpos[:6] = q; mujoco.mj_forward(mn, dn)
        img = noisy(CamRenderer(mr, W, H).render(dr, "wrist_cam_real"))
        # 보정된 카메라를 단 트윈(실물에서 쓸 모델): 로봇 마스크·VLM 자르기에 사용
        mc = build_model(wp, save=False, markers=True, wristcam={"calibration": {"R_link_cam": X_cal[:3, :3].tolist(), "p_link_cam": X_cal[:3, 3].tolist()}})
        dc = mujoco.MjData(mc); dc.qpos[:6] = q; mujoco.mj_forward(mc, dc)
        clean = remove_robot(img, robot_mask(mc, dc))
        corners = detect_corners(clean); img_det, _ = mask_markers(clean, corners) if corners else (clean, 0)
        row = {"kind": kind, "scan_pose": True, "seam_vis": round(vis, 2)}
        Tl = link_T(mn, dn)
        for name, X, im in (("nominal", X_nom, img), ("calibrated_raw", X_cal, img), ("calibrated", X_cal, img_det), ("true", X_true, img_det)):
            Tc = Tl @ X
            hint = "fillet" if kind == "circle" else kind
            seams, info, _ = detect_seams(im, K, Tc[:3, :3], Tc[:3, 3], type_hint=hint)
            row[name] = seam_error_mm(seams[0], wp.seams[0])["mean"] if seams else None
        # E65: 모델 기반 정합(렌더-비교) — 보정 카메라 자세로
        Tc = Tl @ X_cal
        t_loc = time.time()
        loc = WristLocator(kind, Tc[:3, :3], Tc[:3, 3], float(mc.cam_fovy[mc.camera("wrist_cam_real").id]))
        lr = loc.locate(img, robot_mask(mc, dc)); loc.close()
        row["model_based"] = seam_error_mm(lr["seam"], wp.seams[0])["mean"]
        row["model_pose_err"] = [round((lr["x0"] - x0) * 1000, 2), round((lr["y0"] - y0) * 1000, 2), round(lr["yaw_deg"] - yaw, 2)]
        row["model_s"] = round(time.time() - t_loc, 1)
        row["model_score"] = round(lr["score"], 4)
        if kind in ("lap", "butt"):                 # 합성-분석 판별: 다른 종류 모델로도 맞춰 점수 비교(E64c)
            alt = "butt" if kind == "lap" else "lap"
            la = WristLocator(alt, Tc[:3, :3], Tc[:3, 3], float(mc.cam_fovy[mc.camera("wrist_cam_real").id]))
            ra = la.locate(img, robot_mask(mc, dc)); la.close()
            row["alt_kind"], row["alt_score"] = alt, round(ra["score"], 4)
        if USE_VLM:
            roi = np.array([np.array(b.center) + np.array([sx, sy, sz]) * np.array(b.half) for b in wp.boxes
                            for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
            v_raw = vlm_classify(img, crop=True)
            crop = upright_roi(remove_robot(img, robot_mask(mc, dc)), mc, dc, roi)   # 로봇 화소 제거 후 회전·확대(E64b)
            v = vlm_classify(crop, crop=False)
            ok = lambda jt: (jt == kind) or (kind == "circle" and jt == "circle")
            row.update(vlm_raw=v_raw.get("joint_type"), vlm_raw_ok=ok(v_raw.get("joint_type")), vlm=v.get("joint_type"),
                       vlm_conf=v.get("confidence"), vlm_ok=ok(v.get("joint_type")))
            if j == 0:
                cv2.imwrite(f"experiments/E64_wrist_vlm_crop_{kind}.png", crop[:, :, ::-1])
        rows.append(row)
        print(json.dumps(row, ensure_ascii=False), flush=True)
        if j == 0:
            cv2.imwrite(f"experiments/E63_wrist_scan_{kind}.png", img[:, :, ::-1])
json.dump({"calib": calib, "scan": rows}, open(f"experiments/E63_handeye_s{SEED}.json", "w"), ensure_ascii=False, indent=1)
