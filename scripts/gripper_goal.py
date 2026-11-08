"""팔로워 그리퍼(ID 7)만 지정 % 로 천천히 움직이고, 잠시 유지하며 위치·부하·전류·온도를 출력한다.

  .venv/bin/python scripts/gripper_goal.py                 # 0 % (닫힘) 까지, 3 s 유지
  .venv/bin/python scripts/gripper_goal.py --percent 100   # 열림
  .venv/bin/python scripts/gripper_goal.py --p 32 --torque 70

팔 6관절은 쓰지 않는다(토크·목표 그대로). 서보 보정이 저장 파일과 다르면 움직이지 않는다.
P·토크는 토크 ON(Lock=1) 뒤 RAM 에만 쓰므로 서보 재부팅·다음 연결 시 원래대로 돌아간다.
유지 후에는 목표를 현재 위치로 바꿔 계속 밀지 않게 하고, --release 면 그리퍼 토크를 끈다.
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lerobot_robot_so102 import SO102Follower, SO102FollowerConfig  # noqa: E402
from weldbot.hardware import _ports_by_usb_serial  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--percent", type=float, default=0.0, help="목표 % (0 = 보정 닫힘, 100 = 보정 열림)")
ap.add_argument("--speed", type=float, default=40.0, help="목표 이동 속도 %%/s")
ap.add_argument("--hold-s", type=float, default=3.0, help="도착 후 유지 시간 s")
ap.add_argument("--p", type=int, help="그리퍼 P_Coefficient (RAM, 1..64)")
ap.add_argument("--torque", type=int, help="그리퍼 토크 제한 %% (RAM, 10..100)")
ap.add_argument("--release", action="store_true", help="끝나면 그리퍼 토크 OFF")
ap.add_argument("--follower")
a = ap.parse_args()
if not 0 <= a.percent <= 100:
    ap.error("--percent must be in 0..100")
if not 0 < a.speed <= 200 or not 0 <= a.hold_s <= 30:
    ap.error("--speed must be in (0, 200], --hold-s in [0, 30]")
if a.p is not None and not 1 <= a.p <= 64:
    ap.error("--p must be in 1..64")
if a.torque is not None and not 10 <= a.torque <= 100:
    ap.error("--torque must be in 10..100")

port = a.follower or _ports_by_usb_serial().get("follower")
if not port:
    sys.exit("팔로워 포트를 찾지 못함 — --follower 지정")
robot = SO102Follower(SO102FollowerConfig(port=port, id="so102_follower"))
bus = robot.bus
bus.connect()  # 버스만 연다(configure 는 팔 전체 토크를 건드리므로 쓰지 않음)
G = "gripper"


def raw(reg):
    return int(bus.read(reg, G, normalize=False))


try:
    if not robot.is_calibrated:
        raise RuntimeError("서보 보정이 저장 파일과 다름 — 그리퍼 재보정 후 다시 실행")
    cal = robot.calibration[G]
    lo, hi = cal.range_min, cal.range_max
    target = round(lo + (hi - lo) * a.percent / 100)
    start = raw("Present_Position")
    print(f"포트 {port} | 보정 닫힘 {lo} ~ 열림 {hi} | 현재 {start} → 목표 {target} ({a.percent:.0f} %)", flush=True)
    bus.write("Goal_Position", G, start, normalize=False)  # 토크 ON 순간 옛 목표로 튀지 않게
    bus.enable_torque(G)
    regs = {}
    if a.p is not None:
        regs["P_Coefficient"] = a.p
    if a.torque is not None:
        regs["Max_Torque_Limit"] = regs["Torque_Limit"] = a.torque * 10
    for reg, value in regs.items():
        bus.write(reg, G, value, normalize=False)
    for reg, value in regs.items():
        if raw(reg) != value:
            raise RuntimeError(f"{reg} 확인 실패")
    print(f"P {raw('P_Coefficient')} | 토크 제한 {raw('Torque_Limit') / 10:.0f} %", flush=True)

    ticks_per_s = a.speed / 100 * (hi - lo)
    t0 = time.monotonic()
    duration = abs(target - start) / ticks_per_s
    while (elapsed := time.monotonic() - t0) < duration:
        goal = round(start + (target - start) * elapsed / duration)
        bus.write("Goal_Position", G, goal, normalize=False)
        time.sleep(0.02)
    bus.write("Goal_Position", G, target, normalize=False)

    t_hold = time.monotonic()
    while time.monotonic() - t_hold < a.hold_s:
        pos = raw("Present_Position")
        print(f"  위치 {pos} ({(pos - lo) / (hi - lo) * 100:5.1f} %, 목표와 {pos - target:+d} tick) | "
              f"부하 {raw('Present_Load')} | 전류 {raw('Present_Current')} | 온도 {raw('Present_Temperature')}°C",
              flush=True)
        time.sleep(0.5)
finally:
    try:
        bus.write("Goal_Position", G, raw("Present_Position"), normalize=False)  # 계속 밀지 않게
        if a.release:
            bus.disable_torque(G)
        print("그리퍼 " + ("토크 OFF" if a.release else "현재 위치 유지(토크 ON)"), flush=True)
    finally:
        bus.disconnect(disable_torque=False)
