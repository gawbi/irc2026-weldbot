"""실기 드라이버: 7축 SO-ARM101 (Feetech STS3215 × 7, 1 Mbps TTL 버스).

계층:
  ServoBus(인터페이스: tick 단위 sync read/write)
    ├─ FeetechBus   : feetech-servo-sdk(scservo_sdk) 직접 사용
    ├─ LeRobotBus   : LeRobot FeetechMotorsBus 사용(설치돼 있으면) — 캘리브레이션/모터 테이블 재사용
  (MuJoCo 를 쓰던 MockBus·RealArm 은 1단계 코드라 archive/weldbot/hardware.py 로 옮김, 12-01)

STS3215 레지스터(LeRobot tables.py 기준): Torque_Enable 40, Acceleration 41, Goal_Position 42,
P_Coefficient 21, D 22, I 23, Present_Position 56, Present_Load 60, Voltage 62, Temperature 63.
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from dataclasses import dataclass, asdict

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ALL_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex",
              "wrist_yaw", "wrist_roll", "gripper"]  # config/arm_calibration.json 순서와 같아야 함

ADDR_HOMING = 31          # Homing_Offset(2바이트, 11번 비트 = 부호) — LeRobot 보정(lerobot-calibrate)이 여기에 씀
ADDR_MODE = 33            # Operating_Mode: 0 = 위치 제어
ADDR_LOCK = 55            # EEPROM 잠금(0 = 쓰기 허용)
ADDR_TORQUE_ENABLE = 40
ADDR_ACCEL = 41
ADDR_GOAL_POS = 42
ADDR_P = 21
ADDR_D = 22
ADDR_I = 23
ADDR_PRESENT_POS = 56
ADDR_PRESENT_LOAD = 60
ADDR_VOLTAGE = 62
ADDR_TEMP = 63
TICKS = 4096
CALIB_PATH = os.path.join(ROOT, "config", "arm_calibration.json")
SERIAL_PORTS_PATH = os.path.join(ROOT, "config", "serial_ports.json")


@dataclass
class JointCalib:
    name: str
    id: int
    sign: int = 1             # URDF 축 방향과 서보 회전 방향
    zero_tick: int = 2048     # URDF q=0 에 해당하는 tick
    min_tick: int = 0
    max_tick: int = 4095
    homing_offset: int | None = None   # 영점 잡을 때 서보에 있던 Homing_Offset — 연결 때 같아야 함(바뀌면 영점 무효)
    zero_verified: bool = False        # zero_tick 을 실물 URDF q=0 자세에서 잰 값인가(setup_arm.py zero). LeRobot 보정에서 가져온
                                       # 임시값(가동 범위 중앙)은 False — 실기(실제 서보) 이동은 이것이 모두 True 일 때만(10-27)
    scale: float = 1.0        # URDF 각 / 서보 각. 그리퍼: 실물 링크 기구라 서보 128° 가 URDF 0~36° (10-30) — 몸통 관절은 1

    @property
    def full_turn(self) -> bool:
        """한 바퀴 전체가 가동 범위(wrist_roll: LeRobot range 0~4095) → 영점이 0/4095 근처여도 ±180° 로 감아 계산."""
        return self.max_tick - self.min_tick >= TICKS - 1

    def to_tick(self, q: float) -> int:
        t = self.zero_tick + self.sign * q / self.scale * TICKS / (2 * math.pi)
        if self.full_turn:
            t %= TICKS
        return int(round(min(max(t, self.min_tick), self.max_tick)))

    def to_rad(self, tick: int) -> float:
        q = self.sign * self.scale * (tick - self.zero_tick) * 2 * math.pi / TICKS
        if self.full_turn:
            q = (q + math.pi) % (2 * math.pi) - math.pi
        return q


def default_calibration():
    return [JointCalib(n, i + 1) for i, n in enumerate(ALL_JOINTS)]


def load_calibration(path=CALIB_PATH):
    if not os.path.exists(path):
        cal = default_calibration()
        save_calibration(cal, path)
        return cal
    data = json.load(open(path, encoding="utf-8"))
    return [JointCalib(**j) for j in data["joints"]]


def save_calibration(cal, path=CALIB_PATH):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    json.dump({"note": "zero_tick = URDF q=0 자세에서 읽은 Present_Position. sign 은 관절별 jog 로 확인. "
                       "zero_verified=false 면 영점 미확인(실기 이동 거부) — scripts/setup_arm.py zero 로 확정.",
               "joints": [asdict(c) for c in cal]}, open(path, "w", encoding="utf-8"), indent=1, ensure_ascii=False)


# ----------------------------------------------------------------------
class ServoBus:
    kind = "base"

    def connect(self): ...
    def close(self): ...
    def ping(self, ids) -> dict: ...
    def torque(self, ids, on: bool): ...
    def write_goal(self, ticks: dict): ...
    def read_pos(self, ids) -> dict: ...
    def configure(self, ids, p=16, d=32, i=0, accel=254): ...
    def read_homing(self, ids) -> dict: return {}
    def ensure_position_mode(self, ids) -> list: return []


def _sm11(v: int) -> int:
    """STS 부호-크기 표기(11번 비트 부호) → 정수."""
    return -(v & 0x7FF) if v & 0x800 else (v & 0x7FF)


class FeetechBus(ServoBus):
    kind = "feetech"

    def __init__(self, port: str, baud: int = 1_000_000):
        self.port_name = port
        self.baud = baud
        self.lock = threading.Lock()

    def connect(self):
        import scservo_sdk as scs
        self.scs = scs
        self.port = scs.PortHandler(self.port_name)
        if not self.port.openPort():
            raise IOError(f"포트 열기 실패: {self.port_name}")
        if not self.port.setBaudRate(self.baud):
            raise IOError("보레이트 설정 실패")
        self.ph = scs.PacketHandler(0)        # STS 계열 = protocol 0 (리틀엔디언)
        self.gw = scs.GroupSyncWrite(self.port, self.ph, ADDR_GOAL_POS, 2)
        self.gr = scs.GroupSyncRead(self.port, self.ph, ADDR_PRESENT_POS, 2)

    def close(self):
        try:
            self.port.closePort()
        except Exception:
            pass

    def ping(self, ids):
        out = {}
        with self.lock:
            for i in ids:
                model, res, err = self.ph.ping(self.port, i)
                out[i] = (res == self.scs.COMM_SUCCESS)
        return out

    def _w1(self, i, addr, v):
        self.ph.write1ByteTxRx(self.port, i, addr, int(v))

    def torque(self, ids, on):
        with self.lock:
            for i in ids:
                self._w1(i, ADDR_TORQUE_ENABLE, 1 if on else 0)

    def configure(self, ids, p=16, d=32, i=0, accel=254):
        # LeRobot SO-101 기본값: P=16(떨림 방지), D=32, I=0, Acceleration=254
        with self.lock:
            for sid in ids:
                self._w1(sid, ADDR_P, p); self._w1(sid, ADDR_D, d); self._w1(sid, ADDR_I, i)
                self._w1(sid, ADDR_ACCEL, accel)

    def write_goal(self, ticks):
        with self.lock:
            self.gw.clearParam()
            for i, t in ticks.items():
                t = int(t)
                self.gw.addParam(i, [t & 0xFF, (t >> 8) & 0xFF])
            self.gw.txPacket()

    def read_pos(self, ids):
        with self.lock:
            self.gr.clearParam()
            for i in ids:
                self.gr.addParam(i)
            self.gr.txRxPacket()
            out = {}
            for i in ids:
                if self.gr.isAvailable(i, ADDR_PRESENT_POS, 2):
                    out[i] = self.gr.getData(i, ADDR_PRESENT_POS, 2)
            return out

    def read_homing(self, ids):
        out = {}
        with self.lock:
            for i in ids:
                v, r, _ = self.ph.read2ByteTxRx(self.port, i, ADDR_HOMING)
                if r == self.scs.COMM_SUCCESS:
                    out[i] = _sm11(v)
        return out

    def ensure_position_mode(self, ids):
        """위치 제어(0)가 아닌 서보만 토크 끄고 EEPROM 잠금 풀어 0 으로 — 바꾼 ID 목록(쓰기 최소화)."""
        changed = []
        with self.lock:
            for i in ids:
                v, r, _ = self.ph.read1ByteTxRx(self.port, i, ADDR_MODE)
                if r == self.scs.COMM_SUCCESS and v != 0:
                    self._w1(i, ADDR_TORQUE_ENABLE, 0); self._w1(i, ADDR_LOCK, 0)
                    self._w1(i, ADDR_MODE, 0); self._w1(i, ADDR_LOCK, 1)
                    changed.append(i)
        return changed

    def read_status(self, ids):
        """진단용: 서보별 전압(V)·온도(°C). 응답 없으면 None."""
        out = {}
        with self.lock:
            for i in ids:
                v, r1, _ = self.ph.read1ByteTxRx(self.port, i, ADDR_VOLTAGE)
                t, r2, _ = self.ph.read1ByteTxRx(self.port, i, ADDR_TEMP)
                ok = r1 == self.scs.COMM_SUCCESS and r2 == self.scs.COMM_SUCCESS
                out[i] = {"voltage_v": v / 10.0, "temp_c": t} if ok else None
        return out


class LeRobotBus(ServoBus):
    """LeRobot 의 FeetechMotorsBus 를 그대로 사용(모터 테이블·sync read/write·캘리브 파일 호환).
    LeRobot 정규화를 끄고(raw tick) 우리 캘리브레이션으로 rad 변환한다."""
    kind = "lerobot"

    def __init__(self, port: str, cal):
        self.port = port
        self.cal = cal

    def connect(self):
        from lerobot.motors import Motor, MotorNormMode
        from lerobot.motors.feetech import FeetechMotorsBus
        motors = {c.name: Motor(c.id, "sts3215", MotorNormMode.DEGREES) for c in self.cal}
        self.bus = FeetechMotorsBus(port=self.port, motors=motors)
        self.bus.connect()
        self.id2name = {c.id: c.name for c in self.cal}

    def close(self):
        self.bus.disconnect(disable_torque=False)

    def ping(self, ids):
        return {i: self.bus.ping(i) is not None for i in ids}

    def torque(self, ids, on):
        names = [self.id2name[i] for i in ids]
        (self.bus.enable_torque if on else self.bus.disable_torque)(names)

    def configure(self, ids, p=16, d=32, i=0, accel=254):
        for sid in ids:
            n = self.id2name[sid]
            self.bus.write("P_Coefficient", n, p, normalize=False); self.bus.write("D_Coefficient", n, d, normalize=False)
            self.bus.write("I_Coefficient", n, i, normalize=False); self.bus.write("Acceleration", n, accel, normalize=False)

    def write_goal(self, ticks):
        self.bus.sync_write("Goal_Position", {self.id2name[i]: int(t) for i, t in ticks.items()}, normalize=False)

    def read_homing(self, ids):
        return {i: int(self.bus.read("Homing_Offset", self.id2name[i], normalize=False)) for i in ids}

    def ensure_position_mode(self, ids):
        changed = []
        for i in ids:
            n = self.id2name[i]
            if int(self.bus.read("Operating_Mode", n, normalize=False)) != 0:
                self.bus.disable_torque([n]); self.bus.write("Operating_Mode", n, 0, normalize=False)
                changed.append(i)
        return changed

    def read_pos(self, ids):
        v = self.bus.sync_read("Present_Position", [self.id2name[i] for i in ids], normalize=False)
        return {c.id: int(v[c.name]) for c in self.cal if c.name in v}


def lerobot_pos_to_rad(pos: dict, cal) -> list:
    """LeRobot(SO-102) 관측값 → 우리 관절각(rad). 몸통 관절은 DEGREES(가동 범위 중앙 = 0°, 360°/4095틱),
    그리퍼는 RANGE_0_100(min=0, max=100). min/max_tick 은 lerobot-calibrate 의 range_min/max 를 가져온 값(E85)."""
    q = []
    for c in cal:
        v = float(pos.get(c.name, 0.0))
        if c.name == "gripper":
            tick = c.min_tick + v / 100.0 * (c.max_tick - c.min_tick)
        else:
            tick = (c.min_tick + c.max_tick) / 2.0 + v * 4095 / 360.0
        q.append(c.to_rad(tick))
    return q


def make_bus(kind: str, port: str | None, cal):
    if kind == "lerobot":
        return LeRobotBus(port, cal)
    return FeetechBus(port)


FOLLOWER_ALIASES = ["/dev/weldbot_arm", "/dev/so102_follower", "/dev/so101_follower_1"]
LEADER_ALIASES = ["/dev/so102_leader", "/dev/so101_leader_1"]


def find_port():
    """팔로워(용접 팔) 포트. udev 별칭(SO-102: /dev/so102_follower, github.com/roboseasy/so-102 docs/2. ports.md)을
    먼저 쓰고, 별칭이 없으면 리더암 별칭이 가리키는 장치를 뺀 시리얼 장치가 '정확히 하나'일 때만 그것을 쓴다.
    여러 개면 None(추측 금지) — SO-102 기본 연결은 리더 /dev/ttyACM0, 팔로워 /dev/ttyACM1 이라 첫 장치를 고르면
    리더암에 연결된다.
    udev 가 없는 Windows 용으로 config/serial_ports.json 의 보드 USB 일련번호(별칭의 OS 공통 대체)로도 찾는다."""
    import glob
    for p in FOLLOWER_ALIASES:
        if os.path.exists(p):
            return p
    by_serial = _ports_by_usb_serial()
    if by_serial.get("follower"):
        return by_serial["follower"]
    leaders = {os.path.realpath(p) for p in LEADER_ALIASES if os.path.exists(p)}
    if by_serial.get("leader"):
        leaders.add(os.path.realpath(by_serial["leader"]))
    devs = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*")) or _usb_serial_devices()   # 없으면 Windows COM
    cands = [p for p in devs if os.path.realpath(p) not in leaders]
    return cands[0] if len(cands) == 1 else None


def _usb_serial_devices():
    """USB 시리얼 장치만(Windows 블루투스 COM 제외)."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return sorted(p.device for p in list_ports.comports() if p.vid is not None)


def _ports_by_usb_serial():
    """config/serial_ports.json {"follower": 일련번호, "leader": 일련번호} → 지금 연결된 포트. 없거나 못 찾으면 빈 값."""
    try:
        with open(SERIAL_PORTS_PATH, encoding="utf-8") as f:
            want = json.load(f)
        from serial.tools import list_ports
    except (OSError, ValueError, ImportError):
        return {}
    dev = {p.serial_number: p.device for p in list_ports.comports() if p.serial_number}
    out = {role: dev.get(want.get(role)) for role in ("follower", "leader")}
    # udev 고정 이름(config/udev/99-weldbot-so102.rules)이 같은 장치를 가리키면 그 이름을 쓴다(로그·설정에 남는 경로가 안 바뀜)
    for role, alias in (("follower", "/dev/so102_follower"), ("leader", "/dev/so102_leader")):
        if out[role] and os.path.exists(alias) and os.path.realpath(alias) == os.path.realpath(out[role]):
            out[role] = alias
    return out
