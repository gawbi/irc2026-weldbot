"""상단·손목 카메라 밝기를 10단계로 낮추기 (11-12). 바로 적용되고 config/camera_sources.json 에 저장된다.

    .venv/bin/python scripts/camera_brightness.py           # 지금 몇 단계인지 + 화면 평균 밝기
    .venv/bin/python scripts/camera_brightness.py --down    # 1단계 더 어둡게
    .venv/bin/python scripts/camera_brightness.py --up      # 1단계 밝게
    .venv/bin/python scripts/camera_brightness.py --step 3  # 3단계로 (0 = 기본, 10 = 가장 어두움)

단계 k = V4L2 Brightness -round(6.4 k) (두 카메라 모두 범위 -64..64, 기본 0, 자동 노출은 그대로).
카메라 퍼블리셔(5558)를 다시 켜거나 재부팅해도 저장된 단계로 열린다(weldbot/live_cameras.py).
주의: 지금까지 학습한 ACT·YOLO는 0단계 영상으로 학습됐다 — 어둡게 할수록 학습 때와 달라진다.
"""
import argparse
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
CONFIG = ROOT / "config/camera_sources.json"


def mean_brightness(seconds=1.0):
    """Average image brightness per role from the camera publisher (meta 'brightness'), or {}."""
    try:
        import zmq
        from weldbot.camera_zmq import ENDPOINT
    except ImportError:
        return {}
    context = zmq.Context.instance()
    sub = context.socket(zmq.SUB)
    sub.setsockopt(zmq.LINGER, 0)
    sub.setsockopt(zmq.SUBSCRIBE, b"")
    sub.connect(ENDPOINT)
    values, end = {}, time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            if sub.poll(100):
                role, meta, _ = sub.recv_multipart()
                b = json.loads(meta).get("brightness")
                if b is not None:
                    values.setdefault(role.decode(), []).append(float(b))
    finally:
        sub.close()
    return {k: sum(v) / len(v) for k, v in values.items() if v}


def main():
    from weldbot.camera_controls import ROLES, STEPS, apply_brightness, brightness_for, get
    from weldbot.live_cameras import configuration
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--down", action="store_true", help="1단계 어둡게")
    g.add_argument("--up", action="store_true", help="1단계 밝게")
    g.add_argument("--step", type=int, help=f"0(기본)..{STEPS}(가장 어두움)")
    a = ap.parse_args()
    raw = json.loads(CONFIG.read_text())
    config = configuration()
    old = int(raw.get("brightness_step", 0))
    new = old + (1 if a.down else -1 if a.up else 0) if a.step is None else a.step
    new = max(0, min(STEPS, new))
    before = mean_brightness()
    if new != old or a.step is not None:
        for role in ROLES:
            if role in config:
                apply_brightness(config[role]["device"], new)
        raw["brightness_step"] = new
        CONFIG.write_text(json.dumps(raw, ensure_ascii=False, indent=2) + "\n")
        time.sleep(1.0)  # auto exposure / the next frames settle
    after = mean_brightness()
    print(f"밝기 단계: {old} → {new} / {STEPS}  (기본에서 {new}단계 낮춤, Brightness {brightness_for(new)})")
    for role in ROLES:
        if role not in config:
            continue
        try:
            value = get(config[role]["device"])
        except OSError as exc:
            value = f"읽기 실패 {exc}"
        b0, b1 = before.get(role), after.get(role)
        shown = "" if b1 is None else f", 화면 평균 밝기 {b0:.0f} → {b1:.0f}" if b0 is not None and new != old else f", 화면 평균 밝기 {b1:.0f}"
        print(f"  {role:5s}: Brightness {value}{shown}")


if __name__ == "__main__":
    main()
