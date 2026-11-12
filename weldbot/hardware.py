"""실기 드라이버: 7축 SO-ARM101 (Feetech STS3215 × 7, 1 Mbps TTL 버스).

계층:
  ServoBus(인터페이스: tick 단위 sync read/write)
    ├─ FeetechBus   : feetech-servo-sdk(scservo_sdk) 직접 사용
    ├─ LeRobotBus   : LeRobot FeetechMotorsBus 사용(설치돼 있으면) — 캘리브레이션/모터 테이블 재사용
    └─ MockBus      : 하드웨어 없이 검증용 '가상 서보'(내부는 MuJoCo, 강성·마찰 랜덤화)
  RealArm(rad 단위): 캘리브레이션(tick↔rad, 방향), 소프트 리밋, 스텝당 속도 제한,
                     중력 feed-forward + 엔코더 외부 적분 루프(시뮬 E7 에서 검증한 그대로)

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

from .scene import ALL_JOINTS, ROOT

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


class MockBus(ServoBus):
    """하드웨어 없는 검증용 가상 서보 버스. 내부에 MuJoCo 팔(강성·마찰 랜덤)을 두고
    50 Hz 로 goal tick 을 받아 물리를 진행, present tick 을 돌려준다(양자화·처짐 포함)."""
    kind = "mock"

    def __init__(self, cal, seed=0, kp_scale=None, backlash_deg=None):
        self.cal = {c.id: c for c in cal}
        rng = np.random.default_rng(seed)
        self.kp_scale = kp_scale if kp_scale is not None else float(rng.uniform(0.75, 1.25))
        # 기어 유격(E56): 기본 0, 리허설용으로 WELDBOT_MOCK_BACKLASH_DEG 또는 인자로 지정
        if backlash_deg is None:
            backlash_deg = float(os.environ.get("WELDBOT_MOCK_BACKLASH_DEG", "0") or 0)
        self.backlash_deg = np.broadcast_to(np.asarray(backlash_deg, float), (6,)).copy()
        self.torque_on = set()
        self.goal = {}
        self.lock = threading.Lock()
        # 가상 서보의 Homing_Offset — 보정 파일에 기록된 값을 가진 서보로 시작(실물 LeRobot 보정을 가져온 뒤에도 모의 연결이
        # '원점 바뀜'으로 거부되지 않게, 10-27). 시험에서 바꿔 재보정 상황 재현.
        self.homing = {i: (c.homing_offset if c.homing_offset is not None else 0) for i, c in self.cal.items()}
        self.mode = {i: 0 for i in self.cal}

    def read_homing(self, ids):
        return {i: self.homing[i] for i in ids if i in self.homing}

    def ensure_position_mode(self, ids):
        changed = [i for i in ids if self.mode.get(i, 0) != 0]
        for i in changed:
            self.mode[i] = 0
        return changed

    def connect(self):
        from .scene import build_model, SERVO, HOME_Q
        from .sim import SimRobot
        servo = {"kp": SERVO["kp"] * self.kp_scale}
        self.sim = SimRobot(build_model(None, servo=servo, save=False), HOME_Q, servo=servo)
        self.sim.backlash = np.deg2rad(self.backlash_deg)
        self._q_hold = self.sim.q.copy()
        self._t = time.time()

    def ping(self, ids):
        return {i: i in self.cal for i in ids}

    def torque(self, ids, on):
        with self.lock:
            for i in ids:
                (self.torque_on.add if on else self.torque_on.discard)(i)

    def configure(self, ids, **kw):
        pass

    def write_goal(self, ticks):
        with self.lock:
            self.goal.update({i: int(t) for i, t in ticks.items()})
            q_cmd = self.sim.q.copy()
            for k, name in enumerate(ALL_JOINTS):
                c = next(c for c in self.cal.values() if c.name == name)
                if c.id in self.goal and c.id in self.torque_on:
                    q_cmd[k] = c.to_rad(self.goal[c.id])
            self.sim.step_cmd(q_cmd[:6], q_cmd[6])

    def read_pos(self, ids):
        with self.lock:
            q = self.sim.q
            out = {}
            for k, name in enumerate(ALL_JOINTS):
                c = next(c for c in self.cal.values() if c.name == name)
                if c.id in ids:
                    out[c.id] = c.to_tick(q[k])
            return out

    def read_status(self, ids):
        return {i: {"voltage_v": 12.0, "temp_c": 30} for i in ids}


# ----------------------------------------------------------------------
class RealArm:
    """rad 단위 팔 인터페이스 + 안전장치 + 처짐 보상 제어."""

    def __init__(self, bus: ServoBus, cal, model=None, *, vmax=1.6, dt=0.02, outer_ki=3.0,
                 kp_model=None, gravity_comp=True):
        self.bus = bus
        self.cal = cal
        self.ids = [c.id for c in cal]
        self.dt = dt
        self.vmax = vmax
        self.outer_ki = outer_ki
        self.gravity_comp = gravity_comp
        self.integ = np.zeros(6)
        self.q_last_cmd = None
        self.model = model
        self.kp_model = kp_model
        # 시스템 식별 결과(scripts/sysid_servo.py)가 있으면 관절별 실효 강성으로 중력 보상
        sid = os.path.join(ROOT, "config", "servo_id.json")
        if os.path.exists(sid) and kp_model is not None:
            kp = json.load(open(sid))["kp_per_joint"]
            self.kp_model = np.array([kp[j] for j in ALL_JOINTS[:6]], float)
        # 기구학 캘리브레이션(E54)의 관절 영점 보정: 참 관절각 = 엔코더 각 + dq. 이후 모든 계층은 참 관절각으로 동작
        self.dq = np.zeros(len(cal))
        tc = os.path.join(ROOT, "config", "tool_calibration.json")
        if os.path.exists(tc):
            try:
                off = json.load(open(tc)).get("joint_zero_offset_rad", {})
                self.dq = np.array([off.get(c.name, 0.0) for c in cal], float)
            except Exception:
                pass
        self.connected = False
        self.estop = False
        self.log = []
        if model is not None:
            import mujoco
            self._mj = mujoco
            self._d = mujoco.MjData(model)
            self._dofs = [model.jnt_dofadr[model.joint(j).id] for j in ALL_JOINTS[:6]]
            self._qadr = [model.jnt_qposadr[model.joint(j).id] for j in ALL_JOINTS[:6]]
            lo = [model.jnt_range[model.joint(j).id][0] for j in ALL_JOINTS]
            hi = [model.jnt_range[model.joint(j).id][1] for j in ALL_JOINTS]
            self.lo = np.array(lo) + np.deg2rad(2)
            self.hi = np.array(hi) - np.deg2rad(2)
        else:
            self.lo = np.full(7, -math.pi)
            self.hi = np.full(7, math.pi)

    def connect(self, torque=True):
        self.bus.connect()
        alive = self.bus.ping(self.ids)
        missing = [i for i, ok in alive.items() if not ok]
        if missing:
            raise IOError(f"응답 없는 서보 ID: {missing}")
        changed = self.bus.ensure_position_mode(self.ids)      # 다른 도구가 바꿔 둔 운전 모드 복구(SO-102 activate 와 같은 취지)
        if changed:
            self.notes = getattr(self, "notes", []) + [f"위치 제어 모드로 바꾼 서보 ID: {changed}"]
        self.check_homing()
        self.bus.configure(self.ids)
        q = self.read()
        if not np.all(np.isfinite(q)):
            raise IOError("연결 직후 위치 읽기 실패(NaN)")
        self.q_last_cmd = q.copy()
        if torque:
            # 현재 자세를 목표로 먼저 써서 토크 ON 시 튐 방지
            self.bus.write_goal({c.id: c.to_tick(q[k] - self.dq[k]) for k, c in enumerate(self.cal)})
            self.bus.torque(self.ids, True)
        self.connected = True
        return q

    def close(self):
        if self.connected:
            self.bus.close()
        self.connected = False

    def check_homing(self):
        """영점(zero_tick)은 그때 서보에 있던 Homing_Offset 기준이다. 누가 lerobot-calibrate(SO-102 등)로 다시 보정하면
        Present_Position 원값이 통째로 바뀌어 우리 영점이 조용히 틀어진다 → 기록과 다르면 연결 거부(SO-102 load_calibration 과 같은 취지)."""
        rec = {c.id: c.homing_offset for c in self.cal if c.homing_offset is not None}
        if not rec:
            self.notes = getattr(self, "notes", []) + ["영점 파일에 서보 원점(Homing_Offset) 기록 없음 — setup_arm.py zero 를 다시 하면 기록됨"]
            return
        now = self.bus.read_homing(list(rec))
        bad = {i: (rec[i], now.get(i)) for i in rec if now.get(i) != rec[i]}
        if bad:
            raise IOError("서보 원점(Homing_Offset)이 영점 잡을 때와 다름 " + str({i: f"{a}→{b}" for i, (a, b) in bad.items()})
                          + " — 다른 도구(lerobot-calibrate 등)로 재보정됨. scripts/setup_arm.py zero 로 영점을 다시 잡으세요")

    def read(self) -> np.ndarray:
        """현재 관절각(rad). 응답 없는 서보는 NaN — 호출자는 np.isfinite 로 확인해야 한다."""
        t = self.bus.read_pos(self.ids)
        q = np.array([c.to_rad(t[c.id]) if c.id in t else np.nan for c in self.cal]) + self.dq
        if np.all(np.isfinite(q)):
            self.q_last_good = q.copy()
            self.bad_reads = 0
        else:
            self.bad_reads = getattr(self, "bad_reads", 0) + 1
        return q

    def set_model(self, model):
        """공구(용접봉) 교체 등으로 모델이 바뀌면 중력 보상 모델 갱신(E60)."""
        import mujoco
        self.model = model
        self._mj = mujoco
        self._d = mujoco.MjData(model)
        self._dofs = [model.jnt_dofadr[model.joint(j).id] for j in ALL_JOINTS[:6]]
        self._qadr = [model.jnt_qposadr[model.joint(j).id] for j in ALL_JOINTS[:6]]

    def gravity_offset(self, q6):
        if not (self.gravity_comp and self.model is not None and self.kp_model is not None):
            return np.zeros(6)
        self._d.qpos[self._qadr] = q6
        self._mj.mj_forward(self.model, self._d)
        return self._d.qfrc_bias[self._dofs] / self.kp_model

    def command(self, q_des7, q_meas7=None, q_ff=None):
        """한 제어 주기 명령. q_des7: 원하는 관절각(rad, 7). 안전 클램프 후 tick 으로 전송.

        q_ff: 선행(lead) 명령(예: plan.q[k+6], 지연·서보 지연 보상, E17). 주면 명령의 기준이 q_ff 가
        되고(+그 자세의 중력 보상), 외부 적분 루프는 계속 q_des7 − q_meas7 로 오차를 적분한다."""
        if self.estop:
            return None
        q_des7 = np.asarray(q_des7, float)
        if not np.all(np.isfinite(q_des7)) or (q_ff is not None and not np.all(np.isfinite(q_ff))):
            return None                      # 비정상 목표는 버린다(서보는 직전 목표 유지)
        q_des7 = np.clip(q_des7, self.lo, self.hi)
        base = q_des7 if q_ff is None else np.clip(np.asarray(q_ff, float), self.lo, self.hi)
        q_cmd = base.copy()
        q_cmd[:6] += self.gravity_offset(base[:6])
        if self.outer_ki > 0 and q_meas7 is not None and not np.any(np.isnan(q_meas7)):
            self.integ += self.outer_ki * (q_des7[:6] - q_meas7[:6]) * self.dt
            self.integ = np.clip(self.integ, -0.15, 0.15)
            q_cmd[:6] += self.integ
        # 스텝당 속도 제한: 관절당 vmax·1.5 (=2.4 rad/s @50 Hz). 계획 궤적(≤1.6 rad/s)은 통과시키고,
        # 시작 자세 차이·재연결·비상정지 해제 직후 같은 '불연속'은 이 속도로 램프한다(안전 리뷰 H1/H2/M1).
        # (이전 값 vmax·1.3·dt + 0.15 rad 는 스텝당 0.19 rad ≈ 9.6 rad/s 라 사실상 제한이 없었다)
        if self.q_last_cmd is not None and np.all(np.isfinite(self.q_last_cmd)):
            step = self.vmax * 1.5 * self.dt
            q_cmd = np.clip(q_cmd, self.q_last_cmd - step, self.q_last_cmd + step)
        if not np.all(np.isfinite(q_cmd)):
            return None
        self.bus.write_goal({c.id: c.to_tick(q_cmd[k] - self.dq[k]) for k, c in enumerate(self.cal)})
        self.q_last_cmd = q_cmd               # 쓰기에 성공한 경우에만 갱신(H4)
        return q_cmd

    def resync(self):
        """현재 실측 자세로 명령 기준을 재설정(비상정지 해제·재연결 시). 적분기도 초기화."""
        q = self.read()
        if not np.all(np.isfinite(q)):
            raise IOError("서보 위치 읽기 실패(NaN) — 배선/전원 확인")
        self.q_last_cmd = q.copy()
        self.integ[:] = 0
        return q

    def reset_integrator(self):
        self.integ[:] = 0

    def stop(self):
        """비상정지: 현재 위치 유지(토크는 유지해 낙하 방지)."""
        self.estop = True
        q = self.read()
        self.bus.write_goal({c.id: c.to_tick(q[k] - self.dq[k]) for k, c in enumerate(self.cal) if not np.isnan(q[k])})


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
    if kind == "mock":
        return MockBus(cal)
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
