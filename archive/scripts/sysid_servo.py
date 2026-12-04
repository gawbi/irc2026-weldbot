"""서보 실효 강성 시스템 식별(System ID) → config/servo_id.json

정지 자세 여러 개에서 (외부 루프·중력 보상 OFF) 목표각을 명령하고 엔코더로 처짐을 잰다.
  처짐 δ_j = q_cmd_j − q_meas_j,  중력 토크 τ_j = g_j(q_meas) (MuJoCo 모델)
  위치 서보: τ = kp_j · δ  →  kp_j = Σ τδ / Σ δ²   (관절별 최소자승)
식별한 kp 벡터는 RealArm 의 중력 feed-forward(τ/kp)에 쓰인다 → 외부 루프가 할 일을 줄여 과도응답 개선.

  python scripts/sysid_servo.py --bus mock      # 하드웨어 없이 검증(가상 서보 강성을 맞히는지)
  python scripts/sysid_servo.py --bus feetech   # 실기
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401
import mujoco
import numpy as np

from weldbot.hardware import MockBus, RealArm, find_port, load_calibration, make_bus
from weldbot.scene import ARM_JOINTS, HOME_Q, ROOT, SERVO, build_model

# 처짐이 잘 드러나는(중력 토크 큰) 안전한 정지 자세들 — 작업공간 안
POSES = [
    [0.0, 0.0, 0.8, -1.0, 0, 0], [0.0, -0.3, 0.6, -0.9, 0, 0], [0.0, -0.06, 0.27, -1.0, 0, 0],
    [0.4, -0.5, 1.0, -0.6, 0, 0], [-0.4, -0.8, 1.3, -0.3, 0, 0], [0.0, -1.0, 1.6, 0.2, 0, 0],
    [0.0, -0.2, 0.9, 0.4, 0, 0], [0.2, -0.6, 0.5, -1.0, 0.3, 0],
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bus", default="mock", choices=["mock", "feetech", "lerobot"])
    ap.add_argument("--port")
    ap.add_argument("--settle", type=float, default=1.5)
    ap.add_argument("--mock-kp-scale", type=float, default=0.8)
    a = ap.parse_args()
    m = build_model(None, save=False)
    cal = load_calibration()
    bus = MockBus(cal, kp_scale=a.mock_kp_scale) if a.bus == "mock" else make_bus(a.bus, a.port or find_port(), cal)
    arm = RealArm(bus, cal, model=m, outer_ki=0.0, gravity_comp=False)
    q0 = arm.connect()
    d = mujoco.MjData(m)
    dofs = [m.jnt_dofadr[m.joint(j).id] for j in ARM_JOINTS]
    T, D = [], []
    q_cur = q0[:6]
    for pose in POSES:
        # 천천히 이동(최대 0.5 rad/s), 정착 대기
        pose = np.array(pose, float)
        n = int(max(np.abs(pose - q_cur)) / (0.5 * arm.dt)) + 1
        for k in range(1, n + 1):
            arm.command(list(q_cur + (pose - q_cur) * k / n) + [0.0], None)
            if a.bus == "mock":
                pass
            else:
                time.sleep(arm.dt)
        for _ in range(int(a.settle / arm.dt)):
            arm.command(list(pose) + [0.0], None)
            if a.bus != "mock":
                time.sleep(arm.dt)
        q_meas = arm.read()[:6]
        d.qpos[:6] = q_meas
        mujoco.mj_forward(m, d)
        tau = d.qfrc_bias[dofs].copy()
        T.append(tau)
        D.append(pose - q_meas)
        q_cur = pose
        print("pose", np.round(pose, 2), "sag(mrad)", np.round((pose - q_meas) * 1000, 1), "tau", np.round(tau, 3))
    T, D = np.array(T), np.array(D)
    kp = np.full(6, np.nan)
    for j in range(6):
        sig = np.abs(T[:, j]) > 0.05          # 중력 토크가 작은 관절(요·롤)은 식별 불가 → 공칭값
        if sig.sum() >= 3 and np.sum(D[sig, j] ** 2) > 1e-8:
            kp[j] = float(np.sum(T[sig, j] * D[sig, j]) / np.sum(D[sig, j] ** 2))
    kp_final = np.where(np.isfinite(kp) & (kp > 1), kp, SERVO["kp"])
    out = {"bus": a.bus, "kp_per_joint": dict(zip(ARM_JOINTS, np.round(kp_final, 2).tolist())),
           "identified": dict(zip(ARM_JOINTS, [bool(np.isfinite(v)) for v in kp])), "nominal_kp": SERVO["kp"]}
    if a.bus == "mock":
        out["mock_true_kp"] = round(SERVO["kp"] * a.mock_kp_scale, 2)
    p = os.path.join(ROOT, "config", "servo_id.json" if a.bus != "mock" else "servo_id_mock.json")
    json.dump(out, open(p, "w"), indent=1, ensure_ascii=False)
    print(json.dumps(out, ensure_ascii=False))
    arm.close()


if __name__ == "__main__":
    main()
