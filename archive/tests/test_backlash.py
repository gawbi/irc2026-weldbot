"""E56: 유격 모델·측정 절차 — MockBus 에 알려진 유격을 넣고 삼각파 이력 폭으로 되찾는다."""
import numpy as np

from weldbot.backlash import estimate, hysteresis_width
from weldbot.hardware import MockBus, RealArm, load_calibration
from weldbot.scene import SERVO, build_model


def _width(b_deg, k=0):
    cal = load_calibration()
    bus = MockBus(cal, kp_scale=1.0, backlash_deg=b_deg)
    bus.connect()
    arm = RealArm(bus, cal, model=build_model(None, save=False), kp_model=SERVO["kp"])
    arm.connect()
    return hysteresis_width(arm, k)


def test_pan_backlash_recovered():
    ref = _width(0.0)
    w = _width(1.0)
    est = estimate({"shoulder_pan": w}, {"shoulder_pan": ref})["shoulder_pan"]
    assert abs(est - 1.0) < 0.15, (w, ref, est)


def test_low_gravity_floor_applies_to_loaded_joints():
    est = estimate({"shoulder_pan": 1.2, "shoulder_lift": 0.3, "wrist_yaw": 1.1},
                   {"shoulder_pan": 0.2, "shoulder_lift": 0.3, "wrist_yaw": 0.2})
    assert est["shoulder_lift"] == est["shoulder_pan"] == 1.0
    assert np.isclose(est["elbow_flex"], 1.0)
