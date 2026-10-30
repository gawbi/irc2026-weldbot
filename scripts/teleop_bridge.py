"""리더→팔로워 텔레오퍼레이션 + 팔로워 관절값 ZMQ 방송(웹 트윈 미러링).

시리얼 포트는 한 프로세스만 열 수 있어 웹 서버의 '실물 연결'과 lerobot-teleoperate 를 함께 못 쓴다.
이 스크립트가 두 팔을 맡고(LeRobot SO-102 플러그인, lerobot-calibrate 보정 그대로) 팔로워 관절값을
ZMQ PUB 으로 내보낸다. 서버(weldbot.server)는 SUB 으로 받아 트윈·실물 고스트만 움직인다(실기 명령 없음).

실행(lerobot060): python scripts/teleop_bridge.py [--fps 30] [--max-step 2] [--release-on-exit]
포트는 config/serial_ports.json 일련번호로 자동(없으면 --follower/--leader 지정). 웹에서 '실물 연결' 중이면 먼저 해제.
"""
from __future__ import annotations

import argparse
import collections
import json
import logging
import os
import sys
import time

import zmq

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from lerobot_robot_so102 import SO102Follower, SO102FollowerConfig, SO102Leader, SO102LeaderConfig  # noqa: E402
from weldbot.hardware import _ports_by_usb_serial  # noqa: E402

TELEOP_ZMQ = os.environ.get("WELDBOT_TELEOP_ZMQ", "tcp://127.0.0.1:5557")

ap = argparse.ArgumentParser()
ap.add_argument("--follower")
ap.add_argument("--leader")
ap.add_argument("--fps", type=float, default=30)
ap.add_argument("--max-step", type=float, default=2.0,
                help="시작 램프 동안 스텝당 팔로워 최대 이동(°, SO-102 config max_step 과 같음) — 리더 자세로 튀지 않음")
ap.add_argument("--ramp-s", type=float, default=3.0, help="시작 램프 시간(s)")
ap.add_argument("--run-step", type=float, default=30.0,
                help="램프 후 스텝당 최대 이동(°). 기본 30(10-30): 30 Hz 에서 900°/s 라 서보 최고 속도(12 V ≈270°/s)보다 커서 "
                     "정상 조작엔 안 걸리고, 통신 오류 등으로 튄 목표만 한 스텝 30° 로 거른다. 10 은 빠른 조작에 팔로워가 "
                     "뒤처지며 경고 폭주, 180 은 사실상 제한 없음. roll 경계 되감김은 roll_seam_guard 가 따로 막음. "
                     "제한은 '현재 위치' 기준이라 너무 작으면 중력 처짐(~2°)을 못 넘어 목표에 못 감")
ap.add_argument("--release-on-exit", action="store_true", help="종료 시 팔로워 토크 해제(기본: 마지막 자세 유지 → 낙하 없음)")
ap.add_argument("--read-only", action="store_true",
                help="팔로워 관절값만 읽어 방송(리더 없음, 명령·토크 변경 없음) — 손으로 움직이며 트윈 방향·영점 확인")
a = ap.parse_args()

# LeRobot 은 max_relative_target 로 자를 때마다 WARNING 을 찍어(30 Hz) 화면을 덮는다 → 관절별로 세어 10 s 보고에 한 줄로
clamps = collections.Counter()


class _ClampFilter(logging.Filter):
    def filter(self, rec):
        msg = rec.getMessage()
        if "had to be clamped" not in msg:
            return True
        clamps.update(k for k in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw",
                                  "wrist_roll", "gripper") if f"'{k}'" in msg)
        return False


logging.getLogger().addFilter(_ClampFilter())

if a.read_only:
    fport = a.follower or _ports_by_usb_serial().get("follower")
    if not fport:
        sys.exit("팔로워 포트를 찾지 못함 — --follower 지정")
    follower = SO102Follower(SO102FollowerConfig(port=fport, id="so102_follower"))
    follower.bus.connect()                 # connect() 는 configure() 로 토크를 켜므로 버스만 연다
    pub = zmq.Context.instance().socket(zmq.PUB)
    pub.bind(TELEOP_ZMQ)
    print(f"읽기 전용: 팔로워 {fport} 관절값 방송 {TELEOP_ZMQ} (명령·토크 변경 없음). Ctrl+C 로 종료", flush=True)
    try:
        while True:
            t0 = time.perf_counter()
            try:
                pos = {k: float(v) for k, v in follower.bus.sync_read("Present_Position").items()}
            except OSError:
                time.sleep(1 / a.fps)
                continue
            pub.send_string(json.dumps({"t": time.time(), "pos": pos}))
            time.sleep(max(0.0, 1 / a.fps - (time.perf_counter() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        follower.bus.port_handler.closePort()
    sys.exit(0)

ports = _ports_by_usb_serial()
fport, lport = a.follower or ports.get("follower"), a.leader or ports.get("leader")
if not fport or not lport:
    sys.exit(f"포트를 찾지 못함 follower={fport} leader={lport} — 두 팔 USB 연결·config/serial_ports.json 확인 또는 --follower/--leader")

follower = SO102Follower(SO102FollowerConfig(port=fport, id="so102_follower", max_relative_target=a.max_step,
                                             disable_torque_on_disconnect=a.release_on_exit))
leader = SO102Leader(SO102LeaderConfig(port=lport, id="so102_leader"))
# calibrate=False: 보정이 서보와 다르면 대화형 재보정으로 빠지지 않고 멈춘다(lerobot-calibrate 로 다시 할 것)
leader.connect(calibrate=False)
follower.connect(calibrate=False)
for dev in (leader, follower):
    if not dev.is_calibrated:
        leader.disconnect(); follower.disconnect()
        sys.exit(f"{dev} 보정이 서보 값과 다름 — lerobot-calibrate 를 다시 실행하세요")



def reopen(dev, timeout=10.0):
    """USB 가 잠깐 끊겼다 다시 잡히면(Windows 는 같은 일련번호에 같은 COM) 포트만 다시 연다.
    connect() 를 다시 부르면 configure() 가 토크를 잠시 끄므로 쓰지 않는다 — 서보 설정·보정은 서보에 남아 있음."""
    ph = dev.bus.port_handler
    try:
        ph.closePort()
    except Exception:
        pass
    t_end = time.time() + timeout
    while time.time() < t_end:
        try:
            if ph.openPort():
                return True
        except Exception:
            pass
        time.sleep(0.5)
    return False


pub = zmq.Context.instance().socket(zmq.PUB)
pub.bind(TELEOP_ZMQ)
print(f"텔레옵 시작: 리더 {lport} → 팔로워 {fport}, 방송 {TELEOP_ZMQ} ({a.fps:.0f} Hz). Ctrl+C 로 종료", flush=True)


def roll_seam_guard(action, prev):
    """wrist_roll 은 서보 한 바퀴(0~4095) = 보정 자세 ±180°. 리더가 그 경계를 넘으면 값이 +180↔−180 으로 뒤집혀
    팔로워가 반대로 거의 한 바퀴 되감는다(10-27 실물) → 경계에서 멈춰 기다리고, 리더가 돌아오면 다시 따른다."""
    r = action.get("wrist_roll.pos")
    if r is None:
        return prev
    if prev is not None and abs(r - prev) > 180:
        action["wrist_roll.pos"] = prev
        return prev
    return r


n, t_report = 0, time.time()
t_start = time.time()
fails = 0
roll_prev = None
try:
    while True:
        t0 = time.perf_counter()
        if follower.config.max_relative_target != a.run_step and time.time() - t_start > a.ramp_s:
            follower.config.max_relative_target = a.run_step
            print(f"램프 끝 → 스텝당 최대 {a.run_step:.0f}°", flush=True)
        try:
            action = leader.get_action()
            roll_prev = roll_seam_guard(action, roll_prev)
            follower.send_action(action)
            obs = follower.get_observation()
        except OSError as e:                 # ConnectionError(패킷 누락)·SerialException(USB 끊김, 쓰기 시간 초과)
            # 10-27 실물: 같은 USB 허브(1-1.x)의 팔로워·리더 보드가 번갈아 잠깐 끊김 → 짧은 누락은 재시도,
            # 이어지면 포트를 다시 열고(최대 10 s) 램프부터 재개. 그래도 안 되면 종료(서보는 마지막 목표 유지)
            fails += 1
            if fails == 1:
                print(f"통신 실패, 재시도: {e!r}", flush=True)
            if fails >= max(3, a.fps // 3):
                print("포트 다시 여는 중…", flush=True)
                if not (reopen(follower) and reopen(leader)):
                    raise ConnectionError("USB 재연결 실패 — 케이블·허브·전원 확인 후 다시 실행") from e
                follower.config.max_relative_target = a.max_step
                t_start = time.time()
                print("포트 다시 열림 → 램프부터 재개", flush=True)
                fails = 0
                continue
            time.sleep(1 / a.fps)
            continue
        if fails:
            print(f"통신 복구({fails}회 실패 후)", flush=True)
            fails = 0
        pos = {k.removesuffix(".pos"): float(v) for k, v in obs.items() if k.endswith(".pos")}
        pub.send_string(json.dumps({"t": time.time(), "pos": pos}))
        n += 1
        if time.time() - t_report >= 10:
            cl = ", ".join(f"{k} {v}" for k, v in clamps.most_common()) or "없음"
            print(f"{n / (time.time() - t_report):.1f} Hz | 이동 제한(스텝당 {follower.config.max_relative_target:.0f}°) 걸린 횟수: {cl}",
                  flush=True)
            n, t_report = 0, time.time()
            clamps.clear()
        time.sleep(max(0.0, 1 / a.fps - (time.perf_counter() - t0)))
except KeyboardInterrupt:
    pass
finally:
    for dev in (follower, leader):
        try:
            dev.disconnect()
        except Exception as e:           # 포트가 사라진 경우 등 — 서보는 마지막 목표를 유지
            print(f"{dev} 해제 실패: {e!r}", flush=True)
    print("텔레옵 종료" + ("(팔로워 토크 해제)" if a.release_on_exit else "(팔로워 마지막 자세 유지)"), flush=True)
