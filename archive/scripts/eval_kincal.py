"""E54: 기구학 캘리브레이션 검증 — '가짜 실물'(영점 오차 + 토치 장착 오차)을 시뮬로 만들고 복원되는지."""
import json, sys
import numpy as np
sys.path.insert(0, ".")
import weldbot  # noqa
import mujoco
from scipy.spatial.transform import Rotation as Rot
from weldbot.camcal import refine_extrinsics
from weldbot.kincal import GripperFK, marker_pose_world, predict, solve, marker_in_torch
from weldbot.render import CamRenderer, camera_matrices
from weldbot.scene import HOME_Q, ARM_JOINTS, build_model, make_workpiece, tool_mount
from weldbot.weld_planner import WeldPlanner, WeldParams

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
n_cal = int(sys.argv[2]) if len(sys.argv) > 2 else 30
rng = np.random.default_rng(seed)
W, H = 1280, 960
# ---- '가짜 실물'
dq_true = rng.normal(0, np.deg2rad(1.5), 6)
mount_true = {"pos": rng.normal(0, 0.003, 3).tolist(),
              "quat": (lambda q: [q[3], q[0], q[1], q[2]])(Rot.from_rotvec(rng.normal(0, np.deg2rad(2.0), 3)).as_quat()).copy()}
mount_true["quat"] = list(map(float, mount_true["quat"]))
wp = make_workpiece("fillet")
m_real = build_model(wp, save=False, markers=True, tool_marker=True, tool=mount_true)
m_nom = build_model(wp, save=False, markers=True, tool_marker=True, tool={"pos": [0, 0, 0], "quat": [1, 0, 0, 0]})
d_real = mujoco.MjData(m_real)
cam = CamRenderer(m_real, W, H)
qadr = [m_real.jnt_qposadr[m_real.joint(j).id] for j in ARM_JOINTS]
# 카메라 외부보정: 테이블 마커로 재보정(실제 절차와 동일, 명목값을 초기값으로)
d_real.qpos[:7] = [1.5, 0, 0.8, -1.0, 0, 0, 0]; mujoco.mj_forward(m_real, d_real)
K, R0, t0 = [np.array(x) for x in camera_matrices(m_real, d_real, "top_cam", W, H)]
img0 = cam.render(d_real, "top_cam")
Rc, tc, cinfo = refine_extrinsics(img0, K, R0, t0)


def shot(q_cmd):
    d_real.qpos[:] = 0
    d_real.qpos[qadr] = np.asarray(q_cmd) + dq_true          # 실제 관절 = 엔코더값 + 영점 오차
    mujoco.mj_forward(m_real, d_real)
    img = cam.render(d_real, "top_cam").astype(np.float32)
    img = np.clip(img + rng.normal(0, 2.0, img.shape), 0, 255).astype(np.uint8)   # 센서 잡음
    return marker_pose_world(img, K, Rc, tc)


# ---- 캘리브레이션 자세 수집(작업 영역 주변 무작위, 마커가 보이는 것만)
qs, meas = [], []
tries = 0
while len(qs) < n_cal and tries < 600:
    tries += 1
    q = np.array([rng.uniform(-0.5, 0.5), rng.uniform(-0.9, 0.2), rng.uniform(0.2, 1.3),
                  rng.uniform(-1.1, -0.2), rng.uniform(-0.5, 0.5), rng.uniform(-0.3, 0.3)])
    d_real.qpos[:] = 0; d_real.qpos[qadr] = q + dq_true; mujoco.mj_forward(m_real, d_real)
    if d_real.site("torch_tip").xpos[2] < 0.04 or d_real.ncon > 0 and any(
            d_real.contact[i].dist < -0.001 for i in range(d_real.ncon)):
        continue
    mp = shot(q)
    if mp is None:
        continue
    qs.append(q); meas.append(mp)
fk = GripperFK(m_nom)
res = solve(fk, qs, meas, {"pos": [0, 0, 0], "quat": [1, 0, 0, 0]})
# ---- 평가: 학습에 안 쓴 실제 용접 궤적(필릿, 위빙 포함) 자세에서 토치 끝 예측 오차
plan = WeldPlanner(m_nom, HOME_Q).plan(wp.seams, WeldParams(weave="zigzag"))
test_q = plan.q[np.where(plan.arc)[0][::10]]
L = tool_mount()["length"]
R_tm, p_tm = marker_in_torch()
err_nom, err_cal = [], []
for q in test_q:
    d_real.qpos[:] = 0; d_real.qpos[qadr] = q + dq_true; mujoco.mj_forward(m_real, d_real)
    tip_true = d_real.site("torch_tip").xpos.copy()
    _, _, R_t0, p_t0 = predict(fk, q, np.zeros(6), np.zeros(3), np.zeros(3), R_tm, p_tm)
    _, _, R_t1, p_t1 = predict(fk, q, res["dq"], res["mount_pos"], res["mount_rotvec"], R_tm, p_tm)
    err_nom.append(np.linalg.norm(p_t0 + R_t0[:, 0] * L - tip_true) * 1000)
    err_cal.append(np.linalg.norm(p_t1 + R_t1[:, 0] * L - tip_true) * 1000)
out = {"seed": seed, "n_cal": len(qs), "camera_recal": {k: cinfo.get(k) for k in ("ok", "reproj_px")},
       "fit_rms_mm": round(res["rms_mm"], 3),
       "dq_true_deg": np.round(np.rad2deg(dq_true), 2).tolist(), "dq_est_deg": np.round(np.rad2deg(res["dq"]), 2).tolist(),
       "dq_err_deg_max": round(float(np.max(np.abs(np.rad2deg(res["dq"] - dq_true)))), 3),
       "tip_err_nominal_mm": {"mean": round(float(np.mean(err_nom)), 2), "max": round(float(np.max(err_nom)), 2)},
       "tip_err_calibrated_mm": {"mean": round(float(np.mean(err_cal)), 2), "max": round(float(np.max(err_cal)), 2)}}
print(json.dumps(out, ensure_ascii=False))
