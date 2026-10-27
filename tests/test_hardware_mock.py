"""실기 경로(캘리브→tick→버스→엔코더→외부루프) 를 MockBus 로 검증: 실제 계획 실행 시 비드 정확도."""
import sys
sys.path.insert(0, ".")
import weldbot  # noqa
import numpy as np
from weldbot.scene import build_model, make_workpiece, HOME_Q, SERVO
from weldbot.weld_planner import WeldPlanner, WeldParams
from weldbot.hardware import MockBus, RealArm, default_calibration, JointCalib
from weldbot.sim import bead_deviation


def run(kp_scale, outer_ki, gravity=True):
    wp = make_workpiece("fillet"); m = build_model(wp, save=False)
    plan = WeldPlanner(m, HOME_Q).plan(wp.seams, WeldParams())
    cal = default_calibration()
    cal[1].sign = -1; cal[1].zero_tick = 1900     # 방향 반전·영점 오프셋이 있어도 왕복 변환이 맞아야 함
    cal[3].zero_tick = 2200
    bus = MockBus(cal, kp_scale=kp_scale)
    arm = RealArm(bus, cal, model=m, outer_ki=outer_ki, kp_model=SERVO["kp"], gravity_comp=gravity)
    arm.connect()
    # 계획 시작 자세로 이동(모의 버스에 바로 자세 셋)
    bus.sim.reset(list(plan.q[0]) + [0.0]); arm.q_last_cmd = arm.read()
    bead = []
    for k in range(len(plan.t)):
        q_meas = arm.read()
        arm.command(list(plan.q[k]) + [0.0], q_meas)
        if plan.arc[k]:
            p, a = bus.sim.tip()
            bead.append(p + plan.params.standoff_mm / 1000 * a)
    return bead_deviation(np.array(bead), wp.seams[0].points)


def test_calib_roundtrip():
    c = JointCalib("x", 1, sign=-1, zero_tick=1900)
    for q in [-1.0, 0.0, 0.5]:
        assert abs(c.to_rad(c.to_tick(q)) - q) < 2 * np.pi / 4096


def test_mock_real_path_accuracy():
    r = run(kp_scale=0.75, outer_ki=3.0)
    print("kp×0.75 ki=3", r)
    assert r["mean"] < 1.0


if __name__ == "__main__":
    test_calib_roundtrip()
    for kp in [0.75, 1.0, 1.25]:
        for ki in [0.0, 3.0]:
            print(f"kp_scale={kp} ki={ki}", run(kp, ki))


def test_find_port_never_guesses_leader(monkeypatch):
    """SO-102 기본 연결(리더 ttyACM0, 팔로워 ttyACM1): 별칭이 없으면 첫 장치(=리더)를 고르지 않는다."""
    import glob, os
    from weldbot import hardware as H
    devs = {"/dev/ttyACM0", "/dev/ttyACM1"}
    monkeypatch.setattr(H, "_ports_by_usb_serial", lambda: {})      # 이 PC 에 실제 꽂힌 보드 영향 배제
    monkeypatch.setattr(glob, "glob", lambda pat: sorted(d for d in devs if d.startswith(pat.rstrip("*"))))
    monkeypatch.setattr(os.path, "exists", lambda p: p in devs)
    monkeypatch.setattr(os.path, "realpath", lambda p: {"/dev/so102_leader": "/dev/ttyACM0", "/dev/so102_follower": "/dev/ttyACM1"}.get(p, p))
    assert H.find_port() is None                                   # 두 개, 별칭 없음 → 추측 금지
    devs.add("/dev/so102_follower")
    assert H.find_port() == "/dev/so102_follower"                  # 팔로워 별칭 우선
    devs.discard("/dev/so102_follower"); devs.add("/dev/so102_leader")
    assert H.find_port() == "/dev/ttyACM1"                         # 리더 별칭이 가리키는 장치를 빼면 하나
    devs.clear(); devs.add("/dev/ttyACM0")
    assert H.find_port() == "/dev/ttyACM0"                         # 하나뿐이면 그것


def test_find_port_by_usb_serial(monkeypatch, tmp_path):
    """udev 없는 Windows: serial_ports.json 일련번호로 팔로워를 고르고, 리더 COM 은 고르지 않는다."""
    import glob, json
    from types import SimpleNamespace as P
    from serial.tools import list_ports
    from weldbot import hardware as H
    ports = [P(device="COM12", serial_number="F1", vid=0x1A86), P(device="COM13", serial_number="L1", vid=0x1A86),
             P(device="COM4", serial_number=None, vid=None)]                      # 블루투스 COM
    monkeypatch.setattr(list_ports, "comports", lambda: ports)
    monkeypatch.setattr(glob, "glob", lambda pat: [])
    cfg = tmp_path / "serial_ports.json"
    monkeypatch.setattr(H, "SERIAL_PORTS_PATH", str(cfg))
    cfg.write_text(json.dumps({"follower": "F1", "leader": "L1"}))
    assert H.find_port() == "COM12"                                # 일련번호로 팔로워
    cfg.write_text(json.dumps({"leader": "L1"}))
    assert H.find_port() == "COM12"                                # 팔로워 미등록: 리더(COM13)·블루투스 빼면 하나
    cfg.write_text("{}")
    assert H.find_port() is None                                   # USB 두 개, 구분 불가 → 추측 금지


def test_connect_refuses_when_servo_homing_changed():
    """SO-102 lerobot-calibrate 등으로 서보 원점이 바뀌면 영점이 틀어진다 → 연결 거부. 원점 기록이 없으면 경고만."""
    import pytest
    from weldbot.hardware import MockBus, RealArm, default_calibration
    cal = default_calibration()
    for c in cal:
        c.homing_offset = 0
    bus = MockBus(cal, seed=1)
    bus.mode[3] = 1                                    # 다른 도구가 운전 모드를 바꿔 둔 상황
    arm = RealArm(bus, cal)
    arm.connect(torque=False)
    assert bus.mode[3] == 0 and any("위치 제어" in n for n in arm.notes)
    arm.close()
    bus2 = MockBus(cal, seed=1); bus2.homing[2] = 345   # 재보정으로 2번 서보 원점이 바뀜
    with pytest.raises(IOError, match="Homing_Offset"):
        RealArm(bus2, cal).connect(torque=False)
    cal2 = default_calibration()                       # 기록 없는 옛 영점 파일 → 연결은 되고 안내만
    arm3 = RealArm(MockBus(cal2, seed=1), cal2)
    arm3.connect(torque=False)
    assert any("Homing_Offset" in n for n in arm3.notes)
    arm3.close()


def test_full_turn_joint_wraps():
    """연속 회전 관절(wrist_roll, 범위 0~4095): 영점이 경계 근처(4061)여도 ±180° 로 감아 왕복이 맞는다."""
    import math
    from weldbot.hardware import JointCalib
    c = JointCalib("wrist_roll", 6, zero_tick=4061, min_tick=0, max_tick=4095)
    assert abs(c.to_rad(4061)) < 1e-9 and abs(c.to_rad(0) - 35 * 2 * math.pi / 4096) < 1e-9
    for q in (-3.0, -0.5, 0.0, 0.5, 3.0):
        assert abs(c.to_rad(c.to_tick(q)) - q) < 2e-3
