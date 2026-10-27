"""E22: 강성 식별값으로 중력 보상 시 효과 (MockBus, 실기 제어 경로). 외부 루프 유무 × 공칭/식별 kp."""
import json, os, sys
sys.path.insert(0, ".")
import weldbot  # noqa
import numpy as np
from weldbot.scene import build_model, make_workpiece, HOME_Q, SERVO, ARM_JOINTS
from weldbot.weld_planner import WeldPlanner, WeldParams
from weldbot.hardware import MockBus, RealArm, default_calibration
from weldbot.sim import bead_deviation
ident = json.load(open("config/servo_id_mock.json"))   # kp_scale=1.2 로 식별한 값
kp_id = np.array([ident["kp_per_joint"][j] for j in ARM_JOINTS])
wp = make_workpiece("fillet"); m = build_model(wp, save=False)
plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams())
def run(kp_model, ki):
    cal = default_calibration(); bus = MockBus(cal, kp_scale=1.2)
    arm = RealArm(bus, cal, model=m, outer_ki=ki, kp_model=SERVO["kp"]); arm.kp_model = kp_model
    arm.connect(); bus.sim.reset(list(plan.q[0]) + [0.0]); arm.q_last_cmd = arm.read()
    bead, err = [], []
    for k in range(len(plan.t)):
        arm.command(list(plan.q[k]) + [0.0], arm.read())
        p, a = bus.sim.tip()
        if plan.phase[k] == "weld": err.append(np.linalg.norm(p - plan.tip[k]))
        if plan.arc[k]: bead.append(p + 0.012 * a)
    d = bead_deviation(np.array(bead), wp.seams[0].points)
    return {"bead_mean": d["mean"], "bead_max": d["max"], "track_weld_max": round(float(max(err)) * 1000, 2)}
res = {}
for name, kp in [("nominal kp=18", SERVO["kp"]), ("identified kp", kp_id)]:
    for ki in [0.0, 3.0]:
        res[f"{name}, ki={ki}"] = run(kp, ki); print(f"{name:14s} ki={ki}:", res[f"{name}, ki={ki}"])
json.dump({"true_kp": ident["mock_true_kp"], "identified": ident["kp_per_joint"], "results": res}, open("experiments/E22_sysid_effect.json", "w"), indent=1)
