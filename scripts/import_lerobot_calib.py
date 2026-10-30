"""LeRobot(SO-102 플러그인) 보정 파일 → WeldBot config/arm_calibration.json (10-27).

SO-102 의 lerobot-calibrate 가 만든 so102_follower.json(관절마다 id·drive_mode·homing_offset·range_min·range_max)에서
  확실한 것  : 모터 id, 방향(drive_mode 0 → sign +1), 서보 원점(homing_offset — 연결 때 서보 값과 같은지 검사),
               실제 가동 범위(range_min~max 원시 틱 → min_tick/max_tick 소프트 리밋)
  불확실한 것: URDF q=0 에 해당하는 틱(zero_tick). LeRobot 각도 = (원시 − (min+max)/2)·360/4095 라 LeRobot 0° = 가동 범위 중앙인데
               SO-102 저장소에 URDF 와의 관계 정의가 없고, 범위가 URDF 한계와 대칭으로 맞지 않음(아래 비교표)
  → zero_tick 은 임시로 범위 중앙을 넣고 zero_verified=false. 서버는 실제 서보로 연결해도 이동을 거부한다.
    실물을 URDF q=0 자세(docs/figures/urdf_zero_pose.png)에 두고 `python scripts/setup_arm.py zero` 로 확정.

  .venv/bin/python scripts/import_lerobot_calib.py so102_calibration.zip        # zip 또는 so102_follower.json
"""
import json
import math
import os
import shutil
import sys
import time
import zipfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from weldbot.hardware import CALIB_PATH, JointCalib, load_calibration, save_calibration  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF = os.path.join(ROOT, "soarm101_7dof_description", "urdf", "soarm101_7dof.urdf")
ORDER = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll", "gripper"]


def load_follower(path):
    if path.endswith(".zip"):
        with zipfile.ZipFile(path) as z:
            name = next(n for n in z.namelist() if n.endswith("so102_follower.json"))
            return json.loads(z.read(name)), name
    return json.load(open(path, encoding="utf-8")), path


def urdf_limits():
    import xml.etree.ElementTree as ET
    out = {}
    for j in ET.parse(URDF).getroot().findall("joint"):
        lim = j.find("limit")
        if lim is not None and j.get("name") in ORDER:
            out[j.get("name")] = (float(lim.get("lower")), float(lim.get("upper")))
    return out


if __name__ == "__main__":
    src = sys.argv[1] if len(sys.argv) > 1 else "so102_calibration.zip"
    data, name = load_follower(src)
    data = data.get("motors", data)                         # 플러그인 저장 형식(schema 1)이면 motors 아래
    lim = urdf_limits()
    # sign·scale 은 서보 장착 방향·기구라 재보정해도 그대로 → 실물로 확인한 기존 값을 유지(10-30: drive_mode 로 덮어써
    # lift·elbow 가 +1 로 되돌아갔음). 기존 파일이 없을 때만 drive_mode 로 추정
    prev = {c.name: c for c in load_calibration()} if os.path.exists(CALIB_PATH) else {}
    cal, rows = [], []
    for jn in ORDER:
        e = data[jn]
        mid = (e["range_min"] + e["range_max"]) / 2
        sign = prev[jn].sign if jn in prev else (1 if int(e["drive_mode"]) == 0 else -1)
        c = JointCalib(jn, int(e["id"]), sign=sign, zero_tick=int(round(mid)),
                       min_tick=int(e["range_min"]), max_tick=int(e["range_max"]), homing_offset=int(e["homing_offset"]),
                       zero_verified=False, scale=prev[jn].scale if jn in prev else 1.0)
        cal.append(c)
        span = (e["range_max"] - e["range_min"]) * 360 / 4096
        lo, hi = lim.get(jn, (float("nan"), float("nan")))
        rows.append(dict(joint=jn, id=c.id, homing_offset=c.homing_offset, range_ticks=[c.min_tick, c.max_tick],
                         range_span_deg=round(span, 1), lerobot_deg=[round(-span / 2, 1), round(span / 2, 1)],
                         urdf_deg=[round(math.degrees(lo), 1), round(math.degrees(hi), 1)],
                         urdf_span_deg=round(math.degrees(hi - lo), 1)))
    if os.path.exists(CALIB_PATH):
        bk = CALIB_PATH.replace(".json", f".bak-{time.strftime('%Y%m%d-%H%M%S')}.json")
        shutil.copy(CALIB_PATH, bk); print("기존 보정 백업:", bk)
    save_calibration(cal)
    rep = {"source": os.path.abspath(src) + "::" + name, "imported_at": time.strftime("%Y-%m-%d %H:%M:%S"),
           "zero_verified": False, "joints": rows}
    os.makedirs(os.path.join(ROOT, "experiments"), exist_ok=True)
    json.dump(rep, open(os.path.join(ROOT, "experiments", "E85_lerobot_calib_import.json"), "w"), indent=1, ensure_ascii=False)
    print(f"{'관절':14s} {'id':>2s} {'원점오프셋':>8s} {'가동범위(틱)':>14s} {'실측 폭':>8s} {'URDF 한계':>16s} {'URDF 폭':>8s}")
    for r in rows:
        print(f"{r['joint']:14s} {r['id']:>2d} {r['homing_offset']:>8d} {str(r['range_ticks']):>14s} {r['range_span_deg']:>7.1f}° "
              f"{str(r['urdf_deg']):>16s} {r['urdf_span_deg']:>7.1f}°")
    print("→ config/arm_calibration.json 저장(zero_verified=false: 실기 이동 거부, setup_arm.py zero 로 확정)")
