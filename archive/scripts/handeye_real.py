"""손목 카메라 손-눈 캘리브레이션 — 실물 준비 단계용(시연 중 수동 조작 아님, E63).

  python scripts/handeye_real.py --bus feetech --device /dev/video2     # 실기(손목 카메라 장치)
  python scripts/handeye_real.py --bus mock                              # 리허설: 가상 서보 + 제작 오차 넣은 손목 카메라 렌더
절차: 시뮬에서 테이블 ArUco 가 손목 카메라에 보이고 충돌 없는 자세 N개 계획(최근접 순서) → 저속 이동·정지 →
촬영 → 엔코더 FK 로 손목 요 링크 자세 → 설계값 기준 이상치 제거 + 전체 재투영 LM → config/wrist_camera_calibration.json
(서버 재시작 시 장면의 손목 카메라·ROS TF·손목 스캔이 이 값을 쓴다)."""
import argparse, json, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa
import cv2, mujoco
from weldbot.hardware import RealArm, find_port, load_calibration, make_bus
from weldbot.scene import HOME_Q, SERVO, build_model
from weldbot.kinematics import Kinematics
from weldbot.weld_planner import WeldPlanner
from weldbot.render import CamRenderer, camera_matrices
from weldbot.camcal import detect_corners
from weldbot.handeye import observe, solve, save
from weldbot.wristcam import load_config

ap = argparse.ArgumentParser()
ap.add_argument("--bus", default="feetech", choices=["feetech", "lerobot", "mock"])
ap.add_argument("--port"); ap.add_argument("--device", default=os.environ.get("WELDBOT_WRIST_CAMERA", "/dev/video0"))
ap.add_argument("--n", type=int, default=20)
ap.add_argument("--vmax", type=float, default=0.5)
ap.add_argument("--out", default=None)
ap.add_argument("--seed", type=int, default=3)
a = ap.parse_args()
W, H = 640, 480
cfg = load_config()
link = cfg["link"]
m = build_model(None, save=False, markers=True, wristcam={"ignore_calibration": True})
d = mujoco.MjData(m)
K = np.array(camera_matrices(m, d, "wrist_cam_real", W, H)[0])


def link_T(q):
    d.qpos[:6] = q; mujoco.mj_forward(m, d)
    b = m.body(link).id; T = np.eye(4); T[:3, :3] = d.xmat[b].reshape(3, 3); T[:3, 3] = d.xpos[b]
    return T


# 1) 자세 계획: 토치 끝 IK(카메라 시선은 토치 축과 거의 같은 방향) + 충돌 없음 + 명목 렌더에서 마커 ≥1
rng = np.random.default_rng(a.seed)
kin, pl = Kinematics(m), WeldPlanner(m, HOME_Q)
rn = CamRenderer(m, W, H)
poses, tried = [], 0
while len(poses) < a.n and tried < 400:
    tried += 1
    tip = np.array([0.24 + rng.uniform(-0.05, 0.05), rng.uniform(-0.07, 0.07), rng.uniform(0.08, 0.16)])
    el = np.deg2rad(rng.uniform(30, 60)); az = np.arctan2(tip[1], tip[0]) + rng.uniform(-0.8, 0.8)
    r = kin.ik_multi(tip, np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el)]))
    if r.pos_err > 3e-3 or pl.collisions(r.q):
        continue
    d.qpos[:6] = r.q; mujoco.mj_forward(m, d)
    if detect_corners(rn.render(d, "wrist_cam_real")):
        poses.append(r.q)
order, left = [0], list(range(1, len(poses)))            # 최근접 순서(이동 최소)
while left:
    j = min(left, key=lambda k: np.abs(poses[k] - poses[order[-1]]).max()); order.append(j); left.remove(j)
poses = [poses[i] for i in order]
print(f"자세 {len(poses)}개 계획({tried}회 시도)")

cal = load_calibration()
port = a.port or (None if a.bus == "mock" else find_port())
arm = RealArm(make_bus(a.bus, port, cal), cal, model=m, kp_model=SERVO["kp"])
arm.connect()
if a.bus == "mock":
    # 리허설: '실물' 손목 카메라 = 브래킷 제작 오차가 있는 모델(높이·방향·후퇴·시선)
    if (cfg.get("mount") or {}).get("T_link_cam"):
        # 공식 마운트: 조립 오차(위치 +1.5/−1.0/+2.0 mm, 2.5° 기울어짐)
        from scipy.spatial.transform import Rotation as _Rot
        _T = np.array(cfg["mount"]["T_link_cam"]); _T[:3, :3] = _Rot.from_rotvec(np.deg2rad(2.5) * np.array([0.6, -0.8, 0.0])).as_matrix() @ _T[:3, :3]
        _T[:3, 3] += [0.0015, -0.001, 0.002]
        err = {"ignore_calibration": True, "mount": {**cfg["mount"], "T_link_cam": _T.tolist()}}
    else:
        b = cfg["bracket"]
        err = {"ignore_calibration": True, "bracket": {"up_mm": b["up_mm"] + 2.5, "dir_deg": b["dir_deg"] - 3.0,
                                                       "back_mm": b.get("back_mm", 0.0) + 2.0}, "look_beyond_tip_mm": 25.0}
    m_real = build_model(None, save=False, markers=True, wristcam=err); d_real = mujoco.MjData(m_real)
    r_real = CamRenderer(m_real, W, H)

    def grab():
        d_real.qpos[:6] = arm.read()[:6]; mujoco.mj_forward(m_real, d_real)
        img = r_real.render(d_real, "wrist_cam_real").astype(np.float32)
        return np.clip(img + rng.normal(0, 2.0, img.shape), 0, 255).astype(np.uint8)
else:
    from weldbot.wristcam import grab_wrist_camera, load_intrinsics
    if not load_intrinsics():
        sys.exit("렌즈 내부 파라미터 없음 — 먼저 scripts/wrist_intrinsics.py (광각 렌즈 왜곡을 보정해야 손-눈 보정이 맞음)")

    def grab():
        img = grab_wrist_camera(a.device)                  # 왜곡 보정 → 트윈 핀홀(K = 모델 카메라)
        if img is None:
            raise IOError("손목 카메라 프레임 없음")
        return img


def move_to(q_goal, settle=0.8):
    q_start = arm.read()[:6]
    n = int(max(1.0, float(np.max(np.abs(q_goal - q_start))) / a.vmax) / arm.dt)
    for k in range(1, n + 1):
        s = k / n; s = 10 * s**3 - 15 * s**4 + 6 * s**5
        arm.command(list(q_start + s * (q_goal - q_start)) + [0.0], arm.read())
        if a.bus != "mock":
            time.sleep(arm.dt)
    for _ in range(int(settle / arm.dt)):
        arm.command(list(q_goal) + [0.0], arm.read())
        if a.bus != "mock":
            time.sleep(arm.dt)


obs = []
try:
    for i, q in enumerate(poses):
        move_to(q)
        o = observe(grab(), K, link_T(arm.read()[:6]))
        print(f"{i+1:2d}/{len(poses)} 마커 {o['markers'] if o else 0}개" + (f", PnP {o['reproj_px']} px" if o else ""))
        if o:
            obs.append(o)
    move_to(np.array(HOME_Q[:6]))
finally:
    arm.stop(); arm.close()
d.qpos[:6] = HOME_Q[:6]; mujoco.mj_forward(m, d)
c = m.camera("wrist_cam_real").id
X0 = np.linalg.inv(link_T(np.array(HOME_Q[:6])))
Tc = np.eye(4); Tc[:3, :3] = d.cam_xmat[c].reshape(3, 3); Tc[:3, 3] = d.cam_xpos[c]
res = solve(obs, K, X0=X0 @ Tc)
out = {"poses_used": res["n_poses"], "reproj_rms_px": round(res["reproj_rms_px"], 3), "p_link_cam_mm": np.round(res["p_link_cam"] * 1000, 2).tolist()}
if a.bus == "mock":
    d_real.qpos[:6] = HOME_Q[:6]; mujoco.mj_forward(m_real, d_real)
    bt = m_real.body(link).id; Tl = np.eye(4); Tl[:3, :3] = d_real.xmat[bt].reshape(3, 3); Tl[:3, 3] = d_real.xpos[bt]
    ct = m_real.camera("wrist_cam_real").id; Tr = np.eye(4); Tr[:3, :3] = d_real.cam_xmat[ct].reshape(3, 3); Tr[:3, 3] = d_real.cam_xpos[ct]
    Xt = np.linalg.inv(Tl) @ Tr
    dR = res["R_link_cam"].T @ Xt[:3, :3]
    out["mock_error_vs_truth"] = {"pos_mm": round(float(np.linalg.norm(res["p_link_cam"] - Xt[:3, 3]) * 1000), 2),
                                  "rot_deg": round(float(np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))), 3)}
    json.dump(out, open("experiments/E63_handeye_mock_rehearsal.json", "w"), ensure_ascii=False, indent=1)
else:
    print("저장:", save(res, link, a.out) if a.out else save(res, link))
print(json.dumps(out, ensure_ascii=False))
