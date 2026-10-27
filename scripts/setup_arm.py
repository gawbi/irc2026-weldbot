"""실기 7축 SO-ARM101 셋업 도구 (STS3215 × 7). 대회 '준비' 단계에서만 사용(시연 중 수동 조작 아님).

  python scripts/setup_arm.py scan   [--port /dev/ttyACM0]          # 버스의 서보 ID 스캔
  python scripts/setup_arm.py set-id --old 1 --new 5                 # 서보 하나만 연결한 상태에서 ID 변경
  python scripts/setup_arm.py zero                                   # 팔을 URDF q=0 자세로 맞추고 영점 기록
  python scripts/setup_arm.py jog --joint shoulder_lift --deg 10     # 방향(sign) 확인: +q 로 조금 움직임
  python scripts/setup_arm.py read                                   # 현재 관절각(rad/deg) 출력

URDF q=0 = SolidWorks 어셈블리 자세(상완이 뒤로 수평, 전완이 앞으로 접힌 자세 — README 그림 참고).
ID 규약: 1 shoulder_pan, 2 shoulder_lift, 3 elbow_flex, 4 wrist_flex, 5 wrist_yaw, 6 wrist_roll, 7 gripper.
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from weldbot.hardware import (ADDR_TORQUE_ENABLE, FeetechBus, find_port, load_calibration,  # noqa: E402
                              save_calibration)

ADDR_ID = 5
ADDR_LOCK = 55


def bus_for(port):
    port = port or find_port()
    if not port:
        sys.exit("시리얼 포트 없음 (/dev/ttyACM*). USB 연결 확인")
    b = FeetechBus(port)
    b.connect()
    print("port:", port)
    return b


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["scan", "set-id", "zero", "jog", "read", "torque-off"])
    ap.add_argument("--port")
    ap.add_argument("--old", type=int)
    ap.add_argument("--new", type=int)
    ap.add_argument("--joint")
    ap.add_argument("--deg", type=float, default=10.0)
    a = ap.parse_args()
    b = bus_for(a.port)
    cal = load_calibration()
    ids = [c.id for c in cal]

    if a.cmd == "scan":
        found = [i for i, ok in b.ping(range(1, 21)).items() if ok]
        print("발견된 ID:", found)
        missing = [i for i in ids if i not in found]
        print("누락:", missing or "없음")
    elif a.cmd == "set-id":
        assert a.old and a.new
        b.ph.write1ByteTxRx(b.port, a.old, ADDR_LOCK, 0)          # EEPROM 잠금 해제
        b.ph.write1ByteTxRx(b.port, a.old, ADDR_ID, a.new)
        time.sleep(0.05)
        b.ph.write1ByteTxRx(b.port, a.new, ADDR_LOCK, 1)
        print("ping new:", b.ping([a.new]))
    elif a.cmd == "torque-off":
        b.torque(ids, False)
        print("토크 OFF")
    elif a.cmd == "zero":
        b.torque(ids, False)
        input("토크 OFF. 팔을 URDF q=0 자세(+그리퍼 닫힘)로 손으로 맞춘 뒤 Enter...")
        t = b.read_pos(ids)
        hom = b.read_homing(ids)                 # 이 영점이 기준으로 삼는 서보 원점 — 연결 때 같은지 확인(바뀌면 거부)
        for c in cal:
            c.zero_tick = int(t[c.id])
            c.homing_offset = hom.get(c.id)
            c.zero_verified = True               # 실물 URDF q=0 자세에서 잰 영점
        save_calibration(cal)
        print("영점 저장:", {c.name: c.zero_tick for c in cal}, "| 서보 원점:", {c.name: c.homing_offset for c in cal})
        print("다음: 관절마다 `jog` 로 방향 확인 → URDF 와 반대면 config/arm_calibration.json 의 sign 을 -1 로")
    elif a.cmd == "jog":
        c = next(c for c in cal if c.name == a.joint)
        t0 = b.read_pos([c.id])[c.id]
        q0 = c.to_rad(t0)
        q1 = q0 + math.radians(a.deg)
        print(f"{c.name}: {math.degrees(q0):.1f}° → {math.degrees(q1):.1f}° (URDF +축 방향이어야 함)")
        b.write_goal({c.id: t0})
        b.ph.write1ByteTxRx(b.port, c.id, ADDR_TORQUE_ENABLE, 1)
        for k in range(1, 26):
            b.write_goal({c.id: c.to_tick(q0 + (q1 - q0) * k / 25)})
            time.sleep(0.04)
        time.sleep(0.5)
        print("도달:", math.degrees(c.to_rad(b.read_pos([c.id])[c.id])))
    elif a.cmd == "read":
        t = b.read_pos(ids)
        for c in cal:
            if c.id in t:
                q = c.to_rad(t[c.id])
                print(f"{c.id} {c.name:14s} tick={t[c.id]:5d} q={q:+.3f} rad ({math.degrees(q):+7.1f}°)")
            else:
                print(f"{c.id} {c.name:14s} 응답 없음")
    b.close()


if __name__ == "__main__":
    main()
