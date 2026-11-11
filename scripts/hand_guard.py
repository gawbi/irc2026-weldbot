"""Hand watchdog for policy runs: detects hands in the shared top-camera stream and broadcasts it.

    .venv-guard/bin/python scripts/hand_guard.py [--role top] [--pub tcp://127.0.0.1:5561]
    bash scripts/run_hand_guard.sh          # same, as the user unit wang-hand-guard

It subscribes to WeldBot's camera publisher (weldbot/camera_zmq.py, tcp 5558) like any other
viewer, runs MediaPipe Hand Landmarker on every new frame (CPU only, so it does not compete
with the ACT policy on the GPU) and publishes one JSON state per frame:

    {"seq", "hand": true|false|null, "n", "score", "boxes": [[x0,y0,x1,y1] in 0..1],
     "frame_id", "frame_age_ms", "detect_ms", "error"}

"hand": null means the guard is blind (no fresh frame, camera disconnected); it is still sent
every 0.1 s as a heartbeat. weldbot/hand_interlock.py treats a hand, a blind guard and a
silent guard alike: the arm stops. This is a software interlock, not a safety-rated stop.

Setup (separate venv so the ACT runtime is untouched):
    python3.12 -m venv .venv-guard && .venv-guard/bin/pip install mediapipe pyzmq
    curl -L -o outputs/hand_guard/hand_landmarker.task \\
      https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
"""
import argparse
import json
import logging
import os
from pathlib import Path
import signal
import time

import cv2
import numpy as np
import zmq

ROOT = Path(__file__).resolve().parents[1]
CAMERA_ENDPOINT = os.environ.get("WELDBOT_CAMERA_ZMQ", "tcp://127.0.0.1:5558")
GUARD_ENDPOINT = os.environ.get("WELDBOT_HAND_GUARD_ZMQ", "tcp://127.0.0.1:5561")
MODEL = ROOT / "outputs/hand_guard/hand_landmarker.task"
STALE_S = 0.25        # no fresh frame for this long -> blind
HEARTBEAT_S = 0.1
SNAPSHOT_EVERY_S = 1.0

log = logging.getLogger("hand_guard")


def make_detector(model, hands, score):
    import mediapipe as mp
    from mediapipe.tasks.python import BaseOptions, vision
    options = vision.HandLandmarkerOptions(
        base_options=BaseOptions(model_asset_path=str(model)),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=hands,
        min_hand_detection_confidence=score,
        min_hand_presence_confidence=score,
        min_tracking_confidence=score,
    )
    landmarker = vision.HandLandmarker.create_from_options(options)

    def detect(rgb, t_ms):
        result = landmarker.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), t_ms)
        boxes, scores = [], []
        for marks, handed in zip(result.hand_landmarks, result.handedness):
            xs, ys = [p.x for p in marks], [p.y for p in marks]
            boxes.append([round(min(xs), 3), round(min(ys), 3), round(max(xs), 3), round(max(ys), 3)])
            scores.append(round(handed[0].score, 3) if handed else 0.0)
        return boxes, scores

    return detect, landmarker


def save_snapshot(directory, bgr, boxes, scores):
    h, w = bgr.shape[:2]
    image = bgr.copy()
    for (x0, y0, x1, y1), s in zip(boxes, scores):
        cv2.rectangle(image, (int(x0 * w), int(y0 * h)), (int(x1 * w), int(y1 * h)), (0, 0, 255), 2)
        cv2.putText(image, f"{s:.2f}", (int(x0 * w), max(12, int(y0 * h) - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 0, 255), 1)
    name = time.strftime("%Y%m%d_%H%M%S") + f"_{int(time.time() * 1000) % 1000:03d}.jpg"
    cv2.imwrite(str(directory / name), image)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--endpoint", default=CAMERA_ENDPOINT, help="camera publisher")
    ap.add_argument("--role", default="top")
    ap.add_argument("--pub", default=GUARD_ENDPOINT)
    ap.add_argument("--model", type=Path, default=MODEL)
    ap.add_argument("--hands", type=int, default=2)
    ap.add_argument("--score", type=float, default=0.5, help="MediaPipe detection/presence/tracking 하한")
    ap.add_argument("--snapshots", type=Path, default=ROOT / "outputs/hand_guard/hits",
                    help="손이 보일 때 초당 1장 저장(빈 문자열이면 끔)")
    ap.add_argument("--seconds", type=float, default=0, help=">0 이면 그 시간 뒤 종료(측정용)")
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
    if not a.model.exists():
        raise SystemExit(f"모델 없음: {a.model} (스크립트 docstring의 curl 명령으로 받기)")
    snapshots = a.snapshots if str(a.snapshots) else None
    if snapshots:
        snapshots.mkdir(parents=True, exist_ok=True)

    stop = [False]
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.__setitem__(0, True))

    detect, landmarker = make_detector(a.model, a.hands, a.score)
    context = zmq.Context()
    sub = context.socket(zmq.SUB)
    sub.setsockopt(zmq.RCVHWM, 4)
    sub.setsockopt(zmq.LINGER, 0)
    sub.setsockopt(zmq.SUBSCRIBE, a.role.encode())
    sub.connect(a.endpoint)
    pub = context.socket(zmq.PUB)
    pub.setsockopt(zmq.SNDHWM, 10)
    pub.setsockopt(zmq.LINGER, 0)
    pub.bind(a.pub)
    log.info(f"{a.endpoint} [{a.role}] -> {a.pub}, score >= {a.score}")

    seq, last_frame, last_sent, last_shot = 0, 0.0, 0.0, 0.0
    error = "no frame yet"
    stats = {"frames": 0, "hand": 0, "ms": [], "age": []}
    t_report = t_start = time.monotonic()
    t0_ns = time.monotonic_ns()

    def send(state):
        nonlocal seq, last_sent
        seq += 1
        state["seq"] = seq
        pub.send_string(json.dumps(state), zmq.NOBLOCK)
        last_sent = time.monotonic()

    try:
        while not stop[0] and not (a.seconds and time.monotonic() - t_start > a.seconds):
            parts = None
            if sub.poll(int(HEARTBEAT_S * 1000)):
                parts = sub.recv_multipart()
                while sub.poll(0):  # newest only
                    parts = sub.recv_multipart()
            now = time.monotonic()
            frame = None
            if parts and len(parts) == 3 and parts[0] == a.role.encode():
                meta = json.loads(parts[1])
                if meta.get("connected") and parts[2]:
                    frame = meta, parts[2]
                else:
                    error = meta.get("error") or "camera disconnected"
            if frame is None:
                if now - last_frame > STALE_S and now - last_sent >= HEARTBEAT_S:
                    send({"hand": None, "error": error})
                continue
            meta, jpeg = frame
            bgr = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                error = "JPEG decode failed"
                continue
            t = time.perf_counter()
            boxes, scores = detect(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), (time.monotonic_ns() - t0_ns) // 1_000_000)
            detect_ms = (time.perf_counter() - t) * 1e3
            origin = meta.get("capture_mono_ns") or meta.get("received_mono_ns")
            age_ms = (time.monotonic_ns() - origin) / 1e6 if origin else None
            last_frame = time.monotonic()
            send({"hand": bool(boxes), "n": len(boxes), "score": max(scores, default=0.0), "boxes": boxes,
                  "frame_id": meta.get("frame_id"), "frame_age_ms": age_ms and round(age_ms, 1),
                  "detect_ms": round(detect_ms, 1), "error": None})
            stats["frames"] += 1
            stats["hand"] += bool(boxes)
            stats["ms"].append(detect_ms)
            if age_ms is not None:
                stats["age"].append(age_ms)
            if boxes and snapshots and last_frame - last_shot >= SNAPSHOT_EVERY_S:
                last_shot = last_frame
                save_snapshot(snapshots, bgr, boxes, scores)
            if last_frame - t_report >= 10:
                dt = last_frame - t_report
                ms, age = np.array(stats["ms"]), np.array(stats["age"] or [np.nan])
                log.info(f"{stats['frames'] / dt:.1f} fps | 탐지 {np.median(ms):.1f}/{np.percentile(ms, 95):.1f} ms "
                         f"(p50/p95) | 탐지 끝 시점 프레임 나이 {np.median(age):.0f}/{np.percentile(age, 95):.0f} ms "
                         f"| 손 프레임 {stats['hand']}")
                stats = {"frames": 0, "hand": 0, "ms": [], "age": []}
                t_report = last_frame
    finally:
        landmarker.close()
        sub.close()
        pub.close()
        context.term()


if __name__ == "__main__":
    main()
