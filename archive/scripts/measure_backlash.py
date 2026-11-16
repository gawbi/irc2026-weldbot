"""실물 기어 유격 측정(대회 '준비' 단계, 시연 중 수동 조작 아님) → config/backlash.json (E56).

  python scripts/measure_backlash.py --bus feetech            # 실기 (팔이 안전 자세·주변 비움)
  WELDBOT_MOCK_BACKLASH_DEG=0.8 python scripts/measure_backlash.py --bus mock --no-save   # 리허설
각 관절 ±1.5° 삼각파(1°/s, 외부 적분 OFF) → 히스테리시스 폭. 같은 절차를 유격 0 디지털 트윈에서 돌린 폭을 빼서 추정.
"""
import argparse, json, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401
from weldbot.backlash import estimate, hysteresis_width, save
from weldbot.hardware import MockBus, RealArm, find_port, load_calibration, make_bus
from weldbot.scene import ARM_JOINTS, SERVO, build_model

ap = argparse.ArgumentParser()
ap.add_argument("--bus", default="feetech", choices=["feetech", "lerobot", "mock"])
ap.add_argument("--port", default=None)
ap.add_argument("--amp-deg", type=float, default=1.5)
ap.add_argument("--speed-dps", type=float, default=1.0)
ap.add_argument("--no-save", action="store_true")
a = ap.parse_args()

cal = load_calibration()
m = build_model(None, save=False)


def widths_for(bus, realtime):
    bus.connect()
    arm = RealArm(bus, cal, model=m, kp_model=SERVO["kp"])
    arm.connect()
    tick = (lambda: time.sleep(arm.dt)) if realtime else None
    out = {}
    for k, j in enumerate(ARM_JOINTS):
        out[j] = round(hysteresis_width(arm, k, a.amp_deg, a.speed_dps, tick=tick), 3)
        print(f"  {j:14s} 이력 폭 {out[j]:.3f}°", flush=True)
    arm.close()
    return out


print("디지털 트윈(유격 0) 기준 폭:")
ref = widths_for(MockBus(cal, kp_scale=1.0, backlash_deg=0.0), realtime=False)
print(f"측정({a.bus}):")
port = a.port or (None if a.bus == "mock" else find_port())
bus = make_bus(a.bus, port, cal)
wid = widths_for(bus, realtime=a.bus != "mock")
est = estimate(wid, ref)
print("추정 유격(°):", est)
res = {"bus": a.bus, "estimate_deg": est, "width_deg": wid, "ref_width_deg": ref,
       "mock_true_deg": getattr(bus, "backlash_deg", None).tolist() if a.bus == "mock" else None}
json.dump(res, open(f"experiments/E56_measure_backlash_{a.bus}.json", "w"), ensure_ascii=False, indent=1)
if not a.no_save:
    print("저장:", save(est, wid, ref, {"bus": a.bus}))
