"""E51: 실사 카메라 경로 end-to-end (카메라 장치만 이미지 파일로 대체).
1) '실제' 카메라 = 명목 위치에서 벗어나 설치(+12 mm, 2.5°) → 마커+공작물 프레임 렌더
2) scripts/calibrate_camera.py --image 로 config/camera_calibration.json 생성(사전값 없이 16점)
3) 서버(WELDBOT_CAMERA_IMAGE=고정 경로) /api/scan?source=camera → 공작물 4종 무작위 배치, 정답 대비 오차
4) 보정 후 카메라가 다시 밀림(+8 mm, 1.5°) — 스캔별 재보정이 흡수하는지"""
import json, os, subprocess, sys
import numpy as np, cv2
sys.path.insert(0, ".")
import weldbot  # noqa
import mujoco, httpx
from weldbot.render import CamRenderer, camera_matrices
from weldbot.scene import build_model, make_workpiece, Seam
from weldbot.vision import seam_error_mm

FRAME = os.path.abspath("experiments/E51_camera_frame.png")
SCAN_Q = [1.5, 0.0, 0.8, -1.0, 0.0, 0.0, 0.0]
rng = np.random.default_rng(11)


def render(kind, x0, y0, yaw, dpos, ax, ang):
    wp = make_workpiece(kind, x0=x0, y0=y0, yaw_deg=yaw)
    m = build_model(wp, save=False, markers=True); d = mujoco.MjData(m); d.qpos[:7] = SCAN_Q
    cid = m.camera("top_cam").id
    m.cam_pos[cid] = m.cam_pos[cid] + np.asarray(dpos)
    dq = np.zeros(4); mujoco.mju_axisAngle2Quat(dq, np.asarray(ax, float) / np.linalg.norm(ax), np.deg2rad(ang))
    q = np.zeros(4); mujoco.mju_mulQuat(q, m.cam_quat[cid].copy(), dq); m.cam_quat[cid] = q
    mujoco.mj_forward(m, d)
    K, R, t = camera_matrices(m, d, "top_cam", 640, 480)
    img = CamRenderer(m, 640, 480).render(d, "top_cam")
    return wp, img, np.array(K), np.array(R), np.array(t)


MOUNT = ([0.007, -0.009, 0.004], [1, 0.4, 0.2], 2.5)          # 설치 오차(명목 대비)
BUMP = ([0.012, -0.004, 0.0], [0.3, 1, 0.1], 4.0)             # 보정 후 추가로 밀림(누적)
# 1-2) 보정
wp, img, K, Rt, tt = render("fillet", 0.27, 0.0, 0.0, *MOUNT)
cv2.imwrite(FRAME, img[:, :, ::-1])
out = subprocess.run([sys.executable, "scripts/calibrate_camera.py", "--image", FRAME, "--K", json.dumps(K.tolist())],
                     capture_output=True, text=True)
print(out.stdout.strip() or out.stderr[-400:])
cal = json.load(open("config/camera_calibration.json"))
dR = np.array(cal["R"]).T @ Rt
print("보정 정확도: 위치 %.2f mm, 회전 %.3f°, 재투영 %.3f px" % (np.linalg.norm(np.array(cal["t"]) - tt) * 1000,
      np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1))), cal["reproj_px"]))
# 3-4) 카메라 경로 스캔
c = httpx.Client(base_url="http://127.0.0.1:8765", timeout=120)
rows = []
for scenario, mount in [("보정 직후", MOUNT), ("보정 후 카메라 밀림", (np.add(MOUNT[0], BUMP[0]).tolist(), BUMP[1], BUMP[2]))]:
    for kind in ["fillet", "lap", "butt", "circle"]:
        x0 = 0.27 + rng.uniform(-0.02, 0.02); y0 = rng.uniform(-0.02, 0.02); yaw = rng.uniform(-10, 10)
        if scenario != "보정 직후":   # 밀림: 설치 회전 후 추가 회전을 근사로 합성(축-각 2개 순차)
            wp, img, K2, R2, t2 = render(kind, x0, y0, yaw, mount[0], MOUNT[1], MOUNT[2])
            m_ax, m_ang = BUMP[1], BUMP[2]
            wp, img, K2, R2, t2 = render(kind, x0, y0, yaw, mount[0], np.add(MOUNT[1], m_ax), MOUNT[2] + m_ang * 0.5)
        else:
            wp, img, K2, R2, t2 = render(kind, x0, y0, yaw, *mount)
        cv2.imwrite(FRAME, img[:, :, ::-1])
        c.post("/api/workpiece", json={"kind": kind, "x0": x0, "y0": y0, "yaw_deg": yaw})
        r = c.post("/api/scan", params={"source": "camera", "vlm": 1}).json()
        if not r.get("seams"):
            rows.append(dict(scenario=scenario, kind=kind, found=False)); print(scenario, kind, "검출 실패", r.get("detail")); continue
        sd = r["seams"][0]
        det = Seam(sd["id"], sd["joint_type"], sd["points"], [0, 0, 1], [0, 0, 1])
        e = seam_error_mm(det, wp.seams[0])
        ex = r["info"].get("extrinsics", {})
        row = dict(scenario=scenario, kind=kind, found=True, err=e["mean"], type=sd["joint_type"],
                   recal_shift_mm=ex.get("shift_mm"), recal_rot_deg=ex.get("rot_deg"), reproj=ex.get("reproj_px"),
                   warnings=r["info"].get("image_quality", {}).get("warnings"))
        rows.append(row); print(json.dumps(row, ensure_ascii=False))
json.dump(rows, open("experiments/E51_camera_path.json", "w"), ensure_ascii=False, indent=1)
c.post("/api/workpiece", json={"kind": "fillet"})
