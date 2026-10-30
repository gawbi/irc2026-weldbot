"""상단·손목 카메라 2대를 ZMQ PUB 으로 방송(lerobot ZMQCamera 로 받는 형식 그대로).

lerobot 0.6 image_server 와 메시지는 같다: {"timestamps": {이름: t}, "images": {이름: base64 JPEG}}.
다른 점 두 가지(10-30 실측):
  - MJPG 로 연다. 기본 YUYV 는 USB 대역폭이 모자라 두 대 동시면 한 대가 1.7 fps 로 떨어진다(MJPG 는 둘 다 30 fps).
  - 매 메시지에 모든 카메라의 최신 프레임을 넣는다. 원본은 새 프레임만 넣어서, ZMQCamera(CONFLATE)가 자기 이름이
    빠진 메시지를 받으면 다른 카메라 영상을 대신 돌려준다(상단 자리에 손목 영상이 섞임).

실행(lerobot060): python scripts/cam_zmq_server.py [--top 0] [--wrist 2] [--port 5555] [--fps 30]
받기: ZMQCamera(ZMQCameraConfig(server_address="127.0.0.1", port=5555, camera_name="top" | "wrist"))
"""
from __future__ import annotations

import argparse
import contextlib
import json
import logging
import time

import zmq
from lerobot.cameras.opencv import OpenCVCamera, OpenCVCameraConfig
from lerobot.cameras.zmq.image_server import CameraCaptureThread

ap = argparse.ArgumentParser()
ap.add_argument("--top", type=int, default=0, help="상단 카메라 OpenCV 인덱스(1 = 노트북 내장 웹캠)")
ap.add_argument("--wrist", type=int, default=2, help="손목 카메라 OpenCV 인덱스")
ap.add_argument("--port", type=int, default=5555)
ap.add_argument("--fps", type=float, default=30)
ap.add_argument("--width", type=int, default=640)
ap.add_argument("--height", type=int, default=480)
args = ap.parse_args()
logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
log = logging.getLogger("cam_zmq")

threads = {}
for name, idx in (("top", args.top), ("wrist", args.wrist)):
    cam = OpenCVCamera(OpenCVCameraConfig(index_or_path=idx, fps=int(args.fps), width=args.width, height=args.height,
                                          fourcc="MJPG"))
    cam.connect()
    threads[name] = CameraCaptureThread(cam, name)
    log.info(f"{name}: index {idx}, {args.width}x{args.height} MJPG")

sock = zmq.Context.instance().socket(zmq.PUB)
sock.setsockopt(zmq.SNDHWM, 20)
sock.setsockopt(zmq.LINGER, 0)
sock.bind(f"tcp://*:{args.port}")

for th in threads.values():
    th.start()
while any(th.get_latest()[0] is None for th in threads.values()):
    time.sleep(0.01)
log.info(f"방송 시작 tcp://*:{args.port} (카메라 {', '.join(threads)})")

n, t_log = 0, time.time()
try:
    while True:
        t0 = time.time()
        msg = {"timestamps": {}, "images": {}}
        for name, th in threads.items():
            enc, ts = th.get_latest()
            msg["images"][name], msg["timestamps"][name] = enc, ts
        with contextlib.suppress(zmq.Again):
            sock.send_string(json.dumps(msg), zmq.NOBLOCK)
        n += 1
        if time.time() - t_log > 10:                       # 10 s 마다 상태(프레임 나이 = 카메라가 멈췄는지)
            age = {k: f"{(time.time() - th.get_latest()[1]) * 1000:.0f}ms" for k, th in threads.items()}
            log.info(f"{n / (time.time() - t_log):.1f} msg/s, 프레임 나이 {age}")
            n, t_log = 0, time.time()
        time.sleep(max(0.0, 1 / args.fps - (time.time() - t0)))
except KeyboardInterrupt:
    pass
finally:
    for th in threads.values():
        th.stop()
        th.camera.disconnect()
    sock.close()
