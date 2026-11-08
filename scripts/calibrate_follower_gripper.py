"""Interactively measure only the follower gripper endpoints, preserving homing.

Run from the project: .venv/bin/python scripts/calibrate_follower_gripper.py
With --rehome, the ID 7 Homing_Offset is also moved so the measured range is centred on 2047;
use it when the closed endpoint wraps past 0/4095.
No automatic goal commands are sent. The gripper remains torque-off on exit.
"""
import argparse
from dataclasses import asdict
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def endpoint(bus, label):
    input(f"그리퍼를 손으로 {label} 위치에 놓고 손을 뗀 뒤 Enter: ")
    samples = [int(bus.read("Present_Position", "gripper", normalize=False))]
    for _ in range(9):
        time.sleep(0.03)
        samples.append(int(bus.read("Present_Position", "gripper", normalize=False)))
    if max(samples) - min(samples) > 20:
        raise RuntimeError("측정 중 그리퍼가 움직였습니다. 다시 실행하세요.")
    return sorted(samples)[len(samples) // 2]


def rehome_plan(homing, closed, opened):
    """Feetech: Present = Actual - Homing_Offset (mod 4096). Centre the measured range on 2047."""
    actual_closed, actual_opened = (closed + homing) % 4096, (opened + homing) % 4096
    span = (actual_opened - actual_closed) % 4096
    if not 20 <= span <= 2047:
        raise ValueError(f"닫힘={closed}, 열림={opened}: 열림 방향 개폐 폭 {span} ticks가 정상 범위가 아닙니다. 저장하지 않습니다.")
    new_homing = (actual_closed + span // 2 - 2047 + 2048) % 4096 - 2048
    if not -2047 <= new_homing <= 2047:
        raise ValueError(f"Homing_Offset {new_homing}은 서보에 쓸 수 없는 값입니다.")
    return new_homing, (actual_closed - new_homing) % 4096, (actual_opened - new_homing) % 4096


def updated_files(follower, arm, closed, opened, homing=None):
    if not 0 <= closed < opened <= 4095 or opened - closed < 20:
        raise ValueError(f"닫힘={closed}, 열림={opened}: 정상적인 개폐 범위가 아닙니다. 저장하지 않습니다.")
    follower = json.loads(json.dumps(follower))
    arm = json.loads(json.dumps(arm))
    gripper = follower["gripper"]
    joints = [joint for joint in arm["joints"] if joint["name"] == "gripper"]
    if len(joints) != 1 or gripper["id"] != 7 or joints[0]["id"] != 7:
        raise ValueError("그리퍼 ID=7 보정 구조가 아닙니다.")
    if joints[0]["homing_offset"] != gripper["homing_offset"]:
        raise ValueError("두 파일의 그리퍼 homing_offset이 다릅니다. 먼저 기존 보정을 확인하세요.")
    gripper.update(range_min=closed, range_max=opened)
    joints[0].update(min_tick=closed, max_tick=opened, zero_tick=closed, zero_verified=True)
    if homing is not None:
        gripper["homing_offset"] = homing
        joints[0]["homing_offset"] = homing
    return follower, arm


def atomic_json(path, value):
    temp = path.with_name(path.name + ".gripper-tmp")
    temp.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n")
    temp.replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rehome", action="store_true",
                        help="ID 7 Homing_Offset도 다시 잡아 측정 범위의 가운데를 2047에 맞춤")
    args = parser.parse_args()
    if not sys.stdin.isatty():
        raise RuntimeError("손으로 개폐 위치를 맞출 수 있는 터미널에서 실행하세요.")
    from lerobot_robot_so102 import SO102Follower, SO102FollowerConfig
    from serial.tools import list_ports

    serial_id = json.loads((ROOT / "config/serial_ports.json").read_text())["follower"]
    ports = [p.device for p in list_ports.comports() if p.serial_number == serial_id]
    if len(ports) != 1:
        raise RuntimeError(f"팔로워 USB {serial_id}를 유일하게 찾지 못했습니다: {ports}")
    if not shutil.which("fuser"):
        raise RuntimeError("포트 중복 사용 검사에 필요한 fuser 명령이 없습니다.")
    occupied = subprocess.run(["fuser", ports[0]], capture_output=True, text=True)
    if occupied.returncode != 1 or occupied.stdout.strip():
        raise RuntimeError(f"포트가 사용 중이거나 검사에 실패했습니다. 텔레옵/수집/실물 연결을 종료하세요: {occupied.stdout} {occupied.stderr}")

    robot = SO102Follower(SO102FollowerConfig(port=ports[0], id="so102_follower"))
    source = robot.calibration_fpath
    arm_path = ROOT / "config/arm_calibration.json"
    originals = {source: source.read_bytes(), arm_path: arm_path.read_bytes()}
    old_follower = json.loads(originals[source])
    old_arm = json.loads(originals[arm_path])
    # Validate both schemas before touching hardware.
    updated_files(old_follower, old_arm, old_follower["gripper"]["range_min"],
                  old_follower["gripper"]["range_max"])
    backup = ROOT / "backups/calibration" / datetime.now().strftime("%Y%m%d_%H%M%S_%f_gripper")
    backup.mkdir(parents=True)
    manifest = []
    for path, data in originals.items():
        (backup / path.name).write_bytes(data)
        manifest.append({"source": str(path), "backup": path.name,
                         "sha256": hashlib.sha256(data).hexdigest()})
    atomic_json(backup / "manifest.json", manifest)
    print(f"팔로워: {ports[0]} / USB {serial_id}\n백업: {backup}")
    print("팔 6관절과 리더는 유지합니다. 그리퍼만 토크를 해제하며 자동 이동은 하지 않습니다.")
    if args.rehome:
        print("--rehome: 그리퍼 Homing_Offset도 다시 씁니다. 두 보정 파일의 그리퍼 homing_offset을 함께 갱신합니다.")
    print("완전히 닫힘을 0%, 안전하게 완전히 열림을 100%로 측정합니다. 기구를 무리하게 누르지 마세요.")
    input("그리퍼를 손으로 움직일 준비가 되면 Enter (취소: Ctrl+C): ")
    bus = robot.bus
    try:
        bus.connect()
    except BaseException as error:
        bus.port_handler.closePort()
        raise RuntimeError(
            "팔로워 모터 연결 확인에 실패했습니다. USB 연결 외에 팔로워 12V 전원·"
            "전원 스위치·서보 연결 케이블을 확인하세요. 보정값과 토크는 변경하지 않았습니다.\n"
            f"상세: {error}"
        ) from error
    original_lock = None
    old_hardware = None
    changed = False
    try:
        old_hardware = bus.read_calibration()
        atomic_json(backup / "hardware_before.json", {name: asdict(cal) for name, cal in old_hardware.items()})
        if any(asdict(old_hardware[name]) != asdict(cal)
               for name, cal in robot.calibration.items()):
            raise RuntimeError("서보 보정과 저장 파일이 다릅니다. 백업만 완료했고 측정을 시작하지 않았습니다.")
        original_lock = bus.read("Lock", "gripper", normalize=False)
        bus.disable_torque("gripper")
        closed = endpoint(bus, "완전히 닫힌")
        opened = endpoint(bus, "안전하게 완전히 열린")
        old_homing = old_hardware["gripper"].homing_offset
        homing = None
        if args.rehome:
            homing, closed, opened = rehome_plan(old_homing, closed, opened)
            input(f"Homing_Offset {old_homing} → {homing}, 범위 {closed} → {opened} ticks로 씁니다. "
                  "그리퍼를 열린 위치에 그대로 두고 Enter (취소: Ctrl+C): ")
        elif not closed < opened:
            raise ValueError(f"닫힘={closed}, 열림={opened}: 값이 0/4095 경계를 넘은 것으로 보입니다. "
                             "--rehome 옵션으로 다시 실행하세요. 저장하지 않습니다.")
        follower, arm = updated_files(old_follower, old_arm, closed, opened, homing)
        if any(path.read_bytes() != data for path, data in originals.items()):
            raise RuntimeError("측정 중 다른 프로세스가 보정 파일을 변경했습니다. 저장을 중단합니다.")
        print(f"새 범위: 닫힘 {closed} → 열림 {opened} ticks")
        # Write only ID 7 registers. Other motor EEPROM remains unchanged.
        changed = True
        if homing is not None:
            bus.write("Homing_Offset", "gripper", homing, normalize=False)
        bus.write("Min_Position_Limit", "gripper", closed, normalize=False)
        bus.write("Max_Position_Limit", "gripper", opened, normalize=False)
        measured = bus.read_calibration()
        expected = {name: asdict(cal) for name, cal in old_hardware.items()}
        expected["gripper"].update(range_min=closed, range_max=opened)
        if homing is not None:
            expected["gripper"]["homing_offset"] = homing
        if {name: asdict(cal) for name, cal in measured.items()} != expected:
            raise RuntimeError("서보 저장값 검증에 실패했습니다.")
        if homing is not None:
            present = int(bus.read("Present_Position", "gripper", normalize=False))
            if abs(present - opened) > 20:
                raise RuntimeError(f"새 원점에서 읽은 현재 위치 {present}가 예상 열림 위치 {opened}와 다릅니다.")
        atomic_json(source, follower)
        atomic_json(arm_path, arm)
        atomic_json(backup / "result.json", {"closed_tick": closed, "open_tick": opened,
                    "follower_file": str(source), "arm_file": str(arm_path),
                    "homing_changed": homing is not None, "old_homing_offset": old_homing,
                    "homing_offset": old_homing if homing is None else homing,
                    "gripper_torque_on_exit": False})
        print("저장·서보 재조회 검증 완료. 다른 관절과 리더 보정은 유지했습니다.")
    except BaseException:
        if changed:
            try:
                old = old_hardware["gripper"]
                if homing is not None:
                    bus.write("Homing_Offset", "gripper", old.homing_offset, normalize=False)
                bus.write("Min_Position_Limit", "gripper", old.range_min, normalize=False)
                bus.write("Max_Position_Limit", "gripper", old.range_max, normalize=False)
                for path, data in originals.items():
                    path.write_bytes(data)
                print("오류로 기존 범위를 복원했습니다.")
            except BaseException as error:
                print(f"복원 실패: {error}. 백업: {backup}. 텔레옵을 재개하지 말고 확인하세요.", file=sys.stderr)
        raise
    finally:
        try:
            if original_lock is not None:
                bus.write("Lock", "gripper", original_lock, normalize=False)
        except Exception as error:
            # Keep the original failure visible; a lost USB port also fails this restore.
            print(f"Lock 복원 실패: {error}. USB 재연결 여부를 확인하세요.", file=sys.stderr)
        finally:
            bus.disconnect(disable_torque=False)
        print("포트를 닫았습니다. 그리퍼 토크는 자동으로 켜지지 않습니다.")


if __name__ == "__main__":
    try:
        main()
    except (Exception, KeyboardInterrupt) as error:
        print(f"중단: {error}", file=sys.stderr)
        sys.exit(1)
