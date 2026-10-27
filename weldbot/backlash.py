"""기어 유격(백래시) 측정·적용 (E56).

STS3215 는 출력축 엔코더라 유격이 위치 루프 안에 있어, 정지 자세에서는 잘 안 보이고 '방향이 바뀔 때'
추종 지연으로 나타난다. 측정: 한 관절에 느린 삼각파(±amp, speed)를 명령(외부 적분 루프 OFF)하고
명령 대비 엔코더 이력(히스테리시스) 폭을 잰다. 같은 절차를 유격 0 인 디지털 트윈(MockBus)에서도 돌려
마찰·강성으로 생기는 폭(기준 폭)을 빼면 순수 유격 추정치가 된다.
중력이 큰 관절은 기어가 늘 한쪽에 물려 있어 유격이 거의 안 보이므로, 중력 부하가 작은 관절
(어깨 회전·손목 요·롤)의 최댓값을 전 관절 하한으로 쓴다(같은 서보 모델 가정).
결과는 config/backlash.json → 서버의 계획 검증 시뮬이 이 유격을 넣고 돌린다(실물 기준 sim_verified).
"""
from __future__ import annotations

import json
import os
import time

import numpy as np

from .scene import ARM_JOINTS, ROOT

BACKLASH_PATH = os.path.join(ROOT, "config", "backlash.json")
LOW_GRAVITY = ("shoulder_pan", "wrist_yaw", "wrist_roll")


def load_backlash() -> np.ndarray:
    """관절별 유격(rad, 6). 파일이 없으면 0."""
    if not os.path.exists(BACKLASH_PATH):
        return np.zeros(6)
    try:
        js = json.load(open(BACKLASH_PATH))
        return np.deg2rad([float(js["backlash_deg"].get(j, 0.0)) for j in ARM_JOINTS])
    except Exception:
        return np.zeros(6)


def hysteresis_width(arm, k, amp_deg=1.5, speed_dps=1.0, cycles=2, tick=None):
    """관절 k 삼각파 → (명령, 실측) 기록 → 중심을 오르며/내리며 지날 때의 실측 차 평균(°)."""
    tick = tick or (lambda: None)
    q0 = arm.resync()
    ki, arm.outer_ki = arm.outer_ki, 0.0          # 적분 루프가 유격을 메우면 측정이 안 됨
    amp, step = np.deg2rad(amp_deg), np.deg2rad(speed_dps) * arm.dt
    lo_room, hi_room = q0[k] - arm.lo[k], arm.hi[k] - q0[k]
    c = q0[k] + (0 if min(lo_room, hi_room) > amp + 0.05 else (amp if lo_room < hi_room else -amp))
    cmd, meas = [], []
    try:
        x, d = q0[k], 1.0
        targets = [c + amp, c - amp] * cycles + [c + amp]
        for tgt in targets:
            d = np.sign(tgt - x)
            while (tgt - x) * d > 1e-9:
                x = x + d * min(step, abs(tgt - x))
                q = q0.copy(); q[k] = x
                arm.command(list(q), arm.read())
                tick()
                cmd.append(x); meas.append(arm.read()[k])
        # 복귀
        for _ in range(int(abs(x - q0[k]) / step) + 25):
            x += np.clip(q0[k] - x, -step, step)
            q = q0.copy(); q[k] = x
            arm.command(list(q), arm.read()); tick()
    finally:
        arm.outer_ki = ki
        arm.resync()
    cmd, meas = np.array(cmd), np.array(meas)
    n0 = int(len(cmd) / (2 * cycles + 1))          # 첫 상승(초기 과도) 제외
    up, dn = [], []
    for i in range(max(n0, 1), len(cmd)):
        if (cmd[i - 1] - c) * (cmd[i] - c) <= 0 and cmd[i] != cmd[i - 1]:
            f = (c - cmd[i - 1]) / (cmd[i] - cmd[i - 1])
            m = meas[i - 1] + f * (meas[i] - meas[i - 1])
            (up if cmd[i] > cmd[i - 1] else dn).append(m)
    if not up or not dn:
        return float("nan")
    return float(np.rad2deg(np.mean(dn) - np.mean(up)))


def estimate(widths: dict, ref_widths: dict) -> dict:
    """측정 폭 − 트윈 기준 폭 → 관절별 유격. 중력 부하 작은 관절의 최댓값을 전 관절 하한으로."""
    raw = {j: max(0.0, widths[j] - ref_widths.get(j, 0.0)) for j in widths if np.isfinite(widths[j])}
    floor = max([raw[j] for j in LOW_GRAVITY if j in raw] or [0.0])
    return {j: round(max(raw.get(j, 0.0), floor), 3) for j in ARM_JOINTS}


def save(backlash_deg: dict, widths: dict, ref_widths: dict, meta: dict | None = None):
    js = {"backlash_deg": backlash_deg, "measured_width_deg": widths, "twin_ref_width_deg": ref_widths,
          "time": time.strftime("%Y-%m-%d %H:%M:%S"), **(meta or {})}
    os.makedirs(os.path.dirname(BACKLASH_PATH), exist_ok=True)
    json.dump(js, open(BACKLASH_PATH, "w"), ensure_ascii=False, indent=1)
    return BACKLASH_PATH
