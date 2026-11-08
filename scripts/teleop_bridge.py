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
import math
import os
import signal
import sys
import time
import uuid
from pathlib import Path

import zmq

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from lerobot_robot_so102 import SO102Follower, SO102FollowerConfig, SO102Leader, SO102LeaderConfig  # noqa: E402
from weldbot.hardware import ALL_JOINTS, _ports_by_usb_serial  # noqa: E402
from weldbot.teleop_setup import CommandSlew, connect_teleop, relative_target_limits, stop_requested, relative_teleop_action  # noqa: E402
from weldbot.policy_runtime import policy_stop_requested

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
ap.add_argument("--speed-deg-s", type=float, help="별도 명령 속도 상한(팔 관절 °/s). 지정 시 실제 전송 목표를 기준으로 제한")
ap.add_argument("--joint-step", action="append", default=[], metavar="JOINT=LIMIT",
                help="램프 후 특정 관절의 상대 목표 한도만 변경(여러 번 지정 가능). 예: shoulder_lift=5")
ap.add_argument("--gripper-percent-s", type=float, default=40.0, help="속도 제한 모드의 그리퍼 속도(열림 %%/s)")
ap.add_argument("--record", type=Path, help="요청·전송 목표·실측 관절값을 JSONL로 기록(append)")
ap.add_argument("--seconds", type=float, default=0, help="0이면 계속, 양수면 지정 시간 후 자세 유지 종료")
ap.add_argument("--release-on-exit", action="store_true", help="종료 시 팔로워 토크 해제(기본: 마지막 자세 유지 → 낙하 없음)")
ap.add_argument("--gripper-p", type=int, metavar="P",
                help="팔로워 그리퍼(ID 7)만 P_Coefficient 를 이 값으로(SO-102 플러그인 기본 16, 서보 공장값 32). "
                     "토크 ON(Lock=1) 상태에서 써서 RAM 에만 적용 — 서보 재부팅·다음 연결 시 16 으로 돌아감")
ap.add_argument("--gripper-torque", type=int, metavar="PCT",
                help="팔로워 그리퍼(ID 7)만 토크 제한 %%(SO-102 플러그인 기본 50). Max_Torque_Limit·Torque_Limit 를 "
                     "토크 ON(Lock=1) 상태에서 써서 RAM 에만 적용 — 서보 재부팅·다음 연결 시 50 으로 돌아감")
ap.add_argument("--read-only", action="store_true",
                help="팔로워 관절값만 읽어 방송(리더 없음, 명령·토크 변경 없음) — 손으로 움직이며 트윈 방향·영점 확인")
ap.add_argument("--gripper-only",action="store_true",help="진단: 현재 리더 집게의 변화량만 반영하고 팔 관절은 시작 자세 유지")
ap.add_argument("--relative-input",action="store_true",help="두 팔의 현재 자세를 시작점으로 삼아 리더의 관절 변화량을 추종")
a = ap.parse_args()
if (a.gripper_only or a.relative_input) and (a.read_only or a.speed_deg_s is None):
    ap.error('Relative teleop requires velocity limits and cannot be read-only')
for key in ("fps", "max_step", "run_step", "ramp_s", "gripper_percent_s", "speed_deg_s"):
    value = getattr(a, key)
    if value is not None and (not math.isfinite(value) or value <= 0):
        ap.error(f"--{key.replace('_', '-')} must be finite and positive")
try:
    run_limits = relative_target_limits(a.run_step, a.joint_step, ALL_JOINTS)
except ValueError as e:
    ap.error(str(e))
if not math.isfinite(a.seconds) or a.seconds < 0:
    ap.error("--seconds must be finite and non-negative")
if a.gripper_p is not None and not 1 <= a.gripper_p <= 64:
    ap.error("--gripper-p must be in 1..64")
if a.gripper_torque is not None and not 10 <= a.gripper_torque <= 100:
    ap.error("--gripper-torque must be in 10..100")
if a.read_only and (a.gripper_p is not None or a.gripper_torque is not None):
    ap.error("--gripper-p/--gripper-torque cannot be used with --read-only (no servo writes)")
session_id = uuid.uuid4().hex
record = None
if a.record:
    a.record.parent.mkdir(parents=True, exist_ok=True)
    record = a.record.open("a", encoding="utf-8", buffering=1)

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
    def _readonly_terminate(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _readonly_terminate)
    readonly_start = time.monotonic()
    try:
        while not a.seconds or time.monotonic()-readonly_start < a.seconds:
            t0 = time.perf_counter()
            try:
                read_start_ns = time.monotonic_ns()
                pos = {k: float(v) for k, v in follower.bus.sync_read("Present_Position").items()}
                read_end_ns = time.monotonic_ns()
            except OSError:
                time.sleep(1 / a.fps)
                continue
            message = {"t": time.time(), "pos": pos, "mode": "read_only", "session_id": session_id,
                       "trace_schema": 2, "state_read_ns": [read_start_ns, read_end_ns]}
            pub.send_string(json.dumps(message))
            if record is not None:
                record.write(json.dumps(message)+"\n")
            time.sleep(max(0.0, 1 / a.fps - (time.perf_counter() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        follower.bus.port_handler.closePort()
        pub.close(linger=0)
        if record is not None:
            record.close()
    sys.exit(0)

ports = _ports_by_usb_serial()
fport, lport = a.follower or ports.get("follower"), a.leader or ports.get("leader")
if not fport or not lport:
    sys.exit(f"포트를 찾지 못함 follower={fport} leader={lport} — 두 팔 USB 연결·config/serial_ports.json 확인 또는 --follower/--leader")

follower = SO102Follower(SO102FollowerConfig(port=fport, id="so102_follower", max_relative_target=a.max_step,
                                             disable_torque_on_disconnect=a.release_on_exit))
leader = SO102Leader(SO102LeaderConfig(port=lport, id="so102_leader"))
# calibrate=False: 보정이 서보와 다르면 대화형 재보정으로 빠지지 않고 멈춘다(lerobot-calibrate 로 다시 할 것)
connect_teleop(leader, follower)
diagnostic_follower=None
diagnostic_leader=None
if a.gripper_only or a.relative_input:
    diagnostic_follower={k+'.pos':float(v) for k,v in follower.bus.sync_read('Present_Position').items()}
    diagnostic_leader=leader.get_action()


# 그리퍼 서보 RAM 설정: configure() 뒤라 토크 ON·Lock=1 → EEPROM 에 저장되지 않는다(재부팅·다음 연결 시 원래대로).
gripper_regs = {}
if a.gripper_p is not None:
    gripper_regs["P_Coefficient"] = a.gripper_p
if a.gripper_torque is not None:
    gripper_regs["Max_Torque_Limit"] = a.gripper_torque * 10   # 0.1 % 단위
    gripper_regs["Torque_Limit"] = a.gripper_torque * 10


def apply_gripper_regs():
    """gripper_regs 를 팔로워 그리퍼에 쓰고 다시 읽어 확인."""
    for reg, value in gripper_regs.items():
        follower.bus.write(reg, "gripper", value, normalize=False)
    for reg, value in gripper_regs.items():
        got = int(follower.bus.read(reg, "gripper", normalize=False))
        if got != value:
            raise RuntimeError(f"그리퍼 {reg} 확인 실패: 쓴 값 {value}, 읽은 값 {got}")


def gripper_status():
    """10 s 보고용: 서보 재부팅으로 설정이 돌아갔으면 다시 쓰고, 온도·부하·전류를 함께 돌려준다."""
    bus = follower.bus
    now = {reg: int(bus.read(reg, "gripper", normalize=False)) for reg in gripper_regs}
    note = ""
    if now != gripper_regs:
        apply_gripper_regs()
        note = f" (설정이 {now} 로 돌아가 있어 다시 씀 — 서보 재부팅 의심)"
    temp = int(bus.read("Present_Temperature", "gripper", normalize=False))
    load = int(bus.read("Present_Load", "gripper", normalize=False))
    current = int(bus.read("Present_Current", "gripper", normalize=False))
    return f"그리퍼 {gripper_regs}{note} | 온도 {temp}°C | 부하 {load} | 전류 {current}"


if gripper_regs:
    try:
        before = {reg: int(follower.bus.read(reg, "gripper", normalize=False))
                  for reg in (*gripper_regs, "Protection_Current", "Overload_Torque")}
        apply_gripper_regs()
    except BaseException:
        for dev in (follower, leader):
            try:
                dev.disconnect()
            except Exception:
                pass
        raise
    print(f"팔로워 그리퍼 RAM 설정 {before} → {gripper_regs} (팔 6관절은 그대로)", flush=True)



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
started_ns = time.time_ns()
session_started_mono = time.monotonic()
fails = 0
roll_prev = None
slew = None
last_cmd_time = time.perf_counter()
if a.speed_deg_s is not None:
    initial = {f"{k}.pos": float(v) for k, v in follower.bus.sync_read("Present_Position").items()}
    slew = CommandSlew(initial, a.speed_deg_s, a.gripper_percent_s, 2 / a.fps)


def _terminate(*_):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, _terminate)
try:
    while not a.seconds or time.monotonic()-session_started_mono < a.seconds:
        if stop_requested(started_ns) or (a.relative_input and policy_stop_requested(started_ns)):
            print("웹 ■ 정지 수신 — 팔로워 현재 자세 유지 후 텔레옵 종료", flush=True)
            break
        t0 = time.perf_counter()
        if follower.config.max_relative_target != run_limits and time.time() - t_start > a.ramp_s:
            follower.config.max_relative_target = run_limits
            print(f"램프 끝 → 실측 대비 목표 오차 한도 {run_limits}", flush=True)
        try:
            leader_read_start = time.monotonic_ns()
            action = leader.get_action()
            if a.gripper_only or a.relative_input:
                action=relative_teleop_action(action,diagnostic_leader,diagnostic_follower,follower.bus.calibration,a.gripper_only)
            leader_read_end = time.monotonic_ns()
            state_before_start = time.monotonic_ns()
            state_before = follower.get_observation()
            state_before_end = time.monotonic_ns()
            roll_prev = roll_seam_guard(action, roll_prev)
            requested = dict(action)
            if slew is not None:
                now = time.perf_counter()
                action = slew.limit(action, now - last_cmd_time)
                last_cmd_time = now
            command_start = time.monotonic_ns()
            sent = follower.send_action(action)
            command_end = time.monotonic_ns()
            if slew is not None:
                slew.accept(sent)
            state_after_start = time.monotonic_ns()
            obs = follower.get_observation()
            state_after_end = time.monotonic_ns()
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
                if gripper_regs:
                    apply_gripper_regs()
                t_start = time.time()
                if slew is not None:
                    initial = {f"{k}.pos": float(v) for k, v in follower.bus.sync_read("Present_Position").items()}
                    slew.accept(initial)
                    last_cmd_time = time.perf_counter()
                print("포트 다시 열림 → 램프부터 재개", flush=True)
                fails = 0
                continue
            time.sleep(1 / a.fps)
            continue
        if fails:
            print(f"통신 복구({fails}회 실패 후)", flush=True)
            fails = 0
        pos = {k.removesuffix(".pos"): float(v) for k, v in obs.items() if k.endswith(".pos")}
        trace = {"t": time.time(), "pos": pos, "mode": "teleop", "session_id": session_id, "trace_schema": 2,
                 "ramp_active": time.time()-t_start < a.ramp_s,
                 "state_before": {k.removesuffix(".pos"):float(v) for k,v in state_before.items() if k.endswith(".pos")},
                 "state_read_ns": [state_before_start,state_before_end], "command_ns": [command_start,command_end],
                 "state_after_read_ns": [state_after_start,state_after_end],
                 "leader_read_ns": [leader_read_start,leader_read_end], "sent": sent}
        pub.send_string(json.dumps(trace))
        if a.relative_input:
            state={'phase':'running','mode':'real_jog','detail':'전체 팔 상대 텔레옵','time':time.time(),'motor_commands':True}
            path=Path(__file__).resolve().parents[1]/'outputs/policy_runtime_status.json'
            tmp=path.with_suffix('.teleop.tmp');tmp.write_text(json.dumps(state));tmp.replace(path)
        if record is not None:
            record.write(json.dumps({**trace, "requested": requested, "velocity_limited": action,
                                     "sent": sent, "observed": pos,
                                     "max_relative_target": follower.config.max_relative_target,
                                     "gripper_regs": gripper_regs}) + "\n")
        n += 1
        if time.time() - t_report >= 10:
            cl = ", ".join(f"{k} {v}" for k, v in clamps.most_common()) or "없음"
            print(f"{n / (time.time() - t_report):.1f} Hz | 실측 대비 목표 오차 한도 {follower.config.max_relative_target} | 제한 횟수: {cl}",
                  flush=True)
            if gripper_regs:
                try:
                    print(gripper_status(), flush=True)
                except OSError as e:
                    print(f"그리퍼 상태 읽기 실패: {e!r}", flush=True)
            n, t_report = 0, time.time()
            clamps.clear()
        time.sleep(max(0.0, 1 / a.fps - (time.perf_counter() - t0)))
except KeyboardInterrupt:
    pass
finally:
    if not a.release_on_exit:
        try:
            present = follower.bus.sync_read("Present_Position", normalize=False)
            follower.bus.sync_write("Goal_Position", present, normalize=False)
        except Exception as e:
            print(f"현재 자세 유지 명령 실패: {e!r}", flush=True)
    for dev in (follower, leader):
        try:
            dev.disconnect()
        except Exception as e:           # 포트가 사라진 경우 등 — 서보는 마지막 목표를 유지
            print(f"{dev} 해제 실패: {e!r}", flush=True)
    if record is not None:
        record.close()
    if a.relative_input:
        path=Path(__file__).resolve().parents[1]/'outputs/policy_runtime_status.json'
        tmp=path.with_suffix('.teleop.tmp');tmp.write_text(json.dumps({'phase':'complete','mode':'real_jog','stop_reason':'텔레옵 정지','time':time.time()}));tmp.replace(path)
    print("텔레옵 종료" + ("(팔로워 토크 해제)" if a.release_on_exit else "(팔로워 마지막 자세 유지)"), flush=True)
