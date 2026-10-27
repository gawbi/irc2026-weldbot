"""실물 기구학 캘리브레이션 실행(대회 '준비' 단계, 시연 중 아님). E54 방법을 실기에 적용.

준비: 토치 위 25 mm 깃발에 ArUco ID 10(한 변 25 mm) 부착, 상단 카메라 보정 완료(config/camera_calibration.json),
      테이블 마커 4장, 작업 영역 비우기(공작물 치우기).
  python scripts/kincal_real.py --bus feetech --device /dev/video0      # 실기
  python scripts/kincal_real.py --bus mock                               # 리허설(가상 서보 + 렌더 영상)
동작: 시뮬에서 충돌 없고 마커가 보이는 자세 N개를 고름 → 저속(≤0.5 rad/s)으로 이동·정지 → 촬영 → 마커 6D 자세 측정
      → least_squares 로 관절 영점 + 토치 장착 추정 → config/tool_calibration.json 저장(서버·RealArm 이 자동 사용).
"""
import argparse, json, os, sys, time
import numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401
import mujoco
from weldbot.camcal import refine_extrinsics
from weldbot.hardware import RealArm, find_port, load_calibration, make_bus
from weldbot.kincal import GripperFK, marker_pose_world, save_tool_calibration, solve
from weldbot.render import CamRenderer, camera_matrices
from weldbot.scene import ARM_JOINTS, HOME_Q, SERVO, build_model

ap = argparse.ArgumentParser()
ap.add_argument("--bus", default="feetech", choices=["feetech", "lerobot", "mock"])
ap.add_argument("--port"); ap.add_argument("--device", default="/dev/video0")
ap.add_argument("--n", type=int, default=25)
ap.add_argument("--vmax", type=float, default=0.5)
ap.add_argument("--out", default=None, help="저장 경로(기본 config/tool_calibration.json)")
ap.add_argument("--tool", default=None, help="지금 물린 용접봉 프로파일 이름(기본 config/tools.json 의 active) → tool_calibration_<이름>.json")
a = ap.parse_args()
if a.tool:
    from weldbot.tools import get_tool
    get_tool(a.tool)            # 측정(수 분) 전에 이름 확인 — 없으면 KeyError
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# 1) 자세 계획(명목 모델: 테이블만, 마커 장면)
m = build_model(None, save=False, markers=True, tool_marker=True, tool={"pos": [0, 0, 0], "quat": [1, 0, 0, 0]})
d = mujoco.MjData(m)
qadr = [m.jnt_qposadr[m.joint(j).id] for j in ARM_JOINTS]
W, H = 1280, 960
rcam = CamRenderer(m, W, H)
dd = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), cv2.aruco.DetectorParameters())
rng = np.random.default_rng(0)
poses = []
while len(poses) < a.n:
    q = np.array([rng.uniform(-0.5, 0.5), rng.uniform(-0.9, 0.2), rng.uniform(0.2, 1.3),
                  rng.uniform(-1.1, -0.2), rng.uniform(-0.5, 0.5), rng.uniform(-0.3, 0.3)])
    d.qpos[:] = 0; d.qpos[qadr] = q; mujoco.mj_forward(m, d)
    if d.site("torch_tip").xpos[2] < 0.06 or any(d.contact[i].dist < 0.003 for i in range(d.ncon)):
        continue
    c, ids, _ = dd.detectMarkers(cv2.cvtColor(rcam.render(d, "top_cam"), cv2.COLOR_RGB2GRAY))
    if ids is not None and 10 in ids.ravel():
        poses.append(q)
order = [0]                                     # 최근접 순서로 이동 거리 최소화
while len(order) < len(poses):
    last = poses[order[-1]]
    order.append(min((i for i in range(len(poses)) if i not in order), key=lambda i: np.abs(poses[i] - last).sum()))
poses = [poses[i] for i in order]
print(f"캘리브레이션 자세 {len(poses)}개 계획")

# 2) 팔·카메라
cal = load_calibration()
port = a.port or (None if a.bus == "mock" else find_port())
arm = RealArm(make_bus(a.bus, port, cal), cal, model=m, kp_model=SERVO["kp"])
arm.dq[:] = 0                                   # 측정은 '엔코더 원값'으로(기존 보정 무시)
q0 = arm.connect()
if a.bus == "mock":
    def grab():
        d.qpos[:] = 0; d.qpos[qadr] = arm.read()[:6]; mujoco.mj_forward(m, d)
        return rcam.render(d, "top_cam")
    d.qpos[:7] = [1.5, 0, 0.8, -1.0, 0, 0, 0]; mujoco.mj_forward(m, d)
    K, R0, t0 = [np.array(x) for x in camera_matrices(m, d, "top_cam", W, H)]
else:
    cap = cv2.VideoCapture(a.device)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
    def grab():
        for _ in range(4):
            ok, f = cap.read()
        if not ok:
            raise IOError("카메라 프레임 없음")
        return cv2.cvtColor(f, cv2.COLOR_BGR2RGB)
    c = json.load(open(os.path.join(ROOT, "config", "camera_calibration.json")))
    K, R0, t0 = np.array(c["K"]), np.array(c["R"]), np.array(c["t"])


def move_to(q_goal, settle=0.8):
    q_start = arm.read()[:6]
    T = max(1.0, float(np.max(np.abs(q_goal - q_start))) / a.vmax)
    n = int(T / arm.dt)
    for k in range(1, n + 1):
        s = k / n; s = 10 * s**3 - 15 * s**4 + 6 * s**5
        q = q_start + s * (q_goal - q_start)
        arm.command(list(q) + [0.0], arm.read())
        if a.bus == "mock":
            arm.bus.sim.step_cmd(np.array(arm.q_last_cmd[:6]), 0.0)
        else:
            time.sleep(arm.dt)
    for _ in range(int(settle / arm.dt)):
        arm.command(list(q_goal) + [0.0], arm.read())
        if a.bus == "mock":
            arm.bus.sim.step_cmd(np.array(arm.q_last_cmd[:6]), 0.0)
        else:
            time.sleep(arm.dt)


qs, meas = [], []
try:
    for i, q in enumerate(poses):
        move_to(q)
        img = grab()
        Rc, tc, info = refine_extrinsics(img, K, R0, t0)
        mp = marker_pose_world(img, K, Rc, tc)
        q_meas = arm.read()[:6]
        print(f"{i+1:2d}/{len(poses)} 마커 {'OK' if mp is not None else '미검출'}  카메라 재보정 {info.get('reproj_px')}px")
        if mp is not None:
            qs.append(q_meas); meas.append(mp)
    move_to(np.array(HOME_Q[:6]))
finally:
    arm.stop(); arm.close()
if len(qs) < 12:
    sys.exit(f"측정 {len(qs)}개 — 12개 이상 필요")
res = solve(GripperFK(m), qs, meas, {"pos": [0, 0, 0], "quat": [1, 0, 0, 0]})
out = save_tool_calibration(res, path=a.out, tool_name=a.tool)
print(json.dumps(out, ensure_ascii=False, indent=1))
print("저장 완료 → 서버 재시작 시 토치 장착·관절 영점 보정이 적용됩니다.")
