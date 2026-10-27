"""실물 팔 투입 전 자동 사전 점검(대회 '준비' 단계용, 시연 중 수동 조작 아님).

  python scripts/preflight.py --bus feetech [--port /dev/ttyACM0]   # 실기
  python scripts/preflight.py --bus mock                              # 하드웨어 없이 리허설

순서(앞 단계 실패 시 중단):
 1. 포트·서보 7개 응답(ID 1~7)          2. 전압 11~13 V, 온도 < 55 °C(지원 버스)
 3. 위치 판독 유한값 + 소프트 리밋 안     4. 캘리브레이션 파일 존재(config/arm_calibration.json)
 5. 관절별 미세 조그 +3°→복귀 (저속): 엔코더가 같은 부호로 ≥1.5° 움직이는지 = 방향(sign)·연결 확인
 6. 비상정지: stop() 후 명령 무시되는지, resync() 후 해제
결과: experiments/preflight_<bus>.json
"""
import argparse, json, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import weldbot  # noqa: F401
from weldbot.hardware import RealArm, find_port, load_calibration, make_bus, CALIB_PATH
from weldbot.scene import ALL_JOINTS, SERVO, build_model

ap = argparse.ArgumentParser()
ap.add_argument("--bus", default="feetech", choices=["feetech", "lerobot", "mock"])
ap.add_argument("--port", default=None)
ap.add_argument("--jog-deg", type=float, default=3.0)
ap.add_argument("--skip-jog", action="store_true")
a = ap.parse_args()

res, ok_all = [], True


def check(name, ok, detail=""):
    global ok_all
    res.append({"check": name, "ok": bool(ok), "detail": detail})
    print(f"[{'PASS' if ok else 'FAIL'}] {name:28s} {detail}")
    ok_all &= bool(ok)
    return ok


def finish():
    out = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "experiments", f"preflight_{a.bus}.json")
    json.dump({"bus": a.bus, "ok": ok_all, "t": time.strftime("%F %T"), "checks": res}, open(out, "w"), ensure_ascii=False, indent=1)
    print(("사전 점검 통과" if ok_all else "사전 점검 실패") + f" → {out}")
    sys.exit(0 if ok_all else 1)


port = a.port or (None if a.bus == "mock" else find_port())
if a.bus != "mock" and not check("시리얼 포트", port is not None, str(port)):
    finish()
check("캘리브레이션 파일", os.path.exists(CALIB_PATH) or a.bus == "mock", CALIB_PATH)
cal = load_calibration()
bus = make_bus(a.bus, port, cal)
m = build_model(None, save=False)
arm = RealArm(bus, cal, model=m, kp_model=SERVO["kp"])
try:
    bus.connect()
except Exception as e:
    check("버스 연결", False, repr(e)); finish()
alive = bus.ping(arm.ids)
if not check("서보 응답 7개", all(alive.values()), f"응답 없음: {[i for i, v in alive.items() if not v]}" if not all(alive.values()) else str(arm.ids)):
    finish()
if hasattr(bus, "read_status"):
    st = bus.read_status(arm.ids)
    vs = [x["voltage_v"] for x in st.values() if x]; ts = [x["temp_c"] for x in st.values() if x]
    check("전압 11~13 V", vs and 11.0 <= min(vs) and max(vs) <= 13.0, f"{min(vs) if vs else '-'}~{max(vs) if vs else '-'} V")
    check("온도 < 55 °C", ts and max(ts) < 55, f"최고 {max(ts) if ts else '-'} °C")
q = arm.connect()
check("위치 판독 유한", np.all(np.isfinite(q)), np.round(np.rad2deg(q), 1).tolist())
inside = np.all((q >= arm.lo - 0.02) & (q <= arm.hi + 0.02))
check("소프트 리밋 안", inside, "범위 밖 관절: " + str([ALL_JOINTS[k] for k in range(7) if not (arm.lo[k] - 0.02 <= q[k] <= arm.hi[k] + 0.02)]))

if not a.skip_jog and ok_all:
    jog = np.deg2rad(a.jog_deg)
    for k, name in enumerate(ALL_JOINTS[:6]):
        q0 = arm.resync()
        tgt = q0.copy()
        tgt[k] = q0[k] + (jog if q0[k] + jog < arm.hi[k] else -jog)
        for _ in range(40):                      # 0.8 s 동안 명령(스텝 제한으로 저속 램프)
            arm.command(list(tgt), arm.read()); time.sleep(arm.dt if a.bus != "mock" else 0)
            if a.bus == "mock":
                bus.sim.step_cmd(np.array([c for c in arm.q_last_cmd[:6]]), 0.0)
        q1 = arm.read()
        moved = q1[k] - q0[k]
        others = np.max(np.abs(np.delete(q1[:6] - q0[:6], k)))
        ok = np.sign(moved) == np.sign(tgt[k] - q0[k]) and abs(moved) >= np.deg2rad(1.5)
        check(f"조그 방향 {name}", ok, f"명령 {np.rad2deg(tgt[k]-q0[k]):+.1f}° → 실측 {np.rad2deg(moved):+.2f}°, 다른 관절 최대 {np.rad2deg(others):.2f}°")
        for _ in range(40):                      # 복귀
            arm.command(list(q0), arm.read()); time.sleep(arm.dt if a.bus != "mock" else 0)
            if a.bus == "mock":
                bus.sim.step_cmd(np.array(arm.q_last_cmd[:6]), 0.0)

# 공구·손목 카메라·받침대 설정(E60~E68) — 실물 투입 당일 빠뜨리기 쉬운 것들(실패 아님은 '확인 필요'로 표시)
from weldbot.tools import get_tool
from weldbot.scene import ROOT as _ROOT, robot_mount
_t = get_tool()
_tc = os.path.exists(os.path.join(_ROOT, "config", f"tool_calibration_{_t['name']}.json"))
check("활성 용접봉/토치", True, f"{_t['label']} {_t['length']*1000:.0f} mm" + ("" if _t["length"] <= 0.17 else " — 170 mm 초과: 받침대 검토(E68)")
      + ("" if _tc else " · 이 공구의 장착 보정 없음(kincal_real.py 권장)"))
_rm = robot_mount()["base_raise_m"]
check("로봇 받침대 설정", True, f"{_rm*1000:.0f} mm (config/robot_mount.json — 실제 받침과 같아야 함)")
_dev = os.environ.get("WELDBOT_WRIST_CAMERA")
if _dev:
    import cv2 as _cv2
    _cap = _cv2.VideoCapture(_dev); _ok, _f = _cap.read(); _cap.release()
    check("손목 카메라 프레임", bool(_ok), f"{_dev} {'' if not _ok else _f.shape[1]}x{'' if not _ok else _f.shape[0]}")
    check("손목 카메라 렌즈 보정", os.path.exists(os.path.join(_ROOT, "config", "wrist_camera_intrinsics.json")),
          "config/wrist_camera_intrinsics.json (없으면 scripts/wrist_intrinsics.py — 광각 렌즈 왜곡)")
    check("손목 카메라 손-눈 보정", os.path.exists(os.path.join(_ROOT, "config", "wrist_camera_calibration.json")),
          "config/wrist_camera_calibration.json (없으면 scripts/handeye_real.py)")

arm.stop()
check("비상정지: 명령 무시", arm.command(list(arm.read()), None) is None)
q = arm.resync(); arm.estop = False
check("비상정지 해제(재동기화)", np.all(np.isfinite(q)))
arm.close()
finish()
