"""Latest USB frames over ZMQ PUB/SUB, for any number of readers.

One process owns the cameras and publishes [role, JSON metadata, JPEG]; an empty
JPEG reports that no fresh frame exists. Python readers subscribe through
ZmqCapture. Browsers cannot speak ZMQ, so the web process subscribes for them and
forwards by WebSocket. Readers keep one latest slot per camera and skip frames
instead of consuming an old queue. Frame age uses CLOCK_MONOTONIC, so readers must
run on the publisher's host; elsewhere the freshness checks would reject frames.
"""
import asyncio
import contextlib
import json
import os
from pathlib import Path
import struct
import time

import cv2
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
import numpy as np
import zmq
import zmq.asyncio

from .live_cameras import Capture, FramePacket, FrameUnavailable

ROOT = Path(__file__).resolve().parents[1]
ENDPOINT = os.environ.get('WELDBOT_CAMERA_ZMQ', 'tcp://127.0.0.1:5558')
HWM = 4  # Two cameras, two messages each; PUB drops rather than queues beyond this.
STATUS_INTERVAL_S = 1.0
PUBLISHER_TIMEOUT_S = 2.0


def publisher(context, endpoint=ENDPOINT):
    socket = context.socket(zmq.PUB)
    socket.setsockopt(zmq.SNDHWM, HWM)
    socket.setsockopt(zmq.LINGER, 0)
    socket.bind(endpoint)
    return socket


def publish_frames(stop, socket, streams, poll_s=0.005):
    """Send each new frame once; while a camera has none, report why once per interval."""
    sent, reported = {}, {}
    while not stop.is_set():
        for role, stream in streams.items():
            try:
                packet = stream.latest()
            except FrameUnavailable as exc:
                now = time.monotonic()
                if now-reported.get(role, 0) >= STATUS_INTERVAL_S:
                    reported[role] = now
                    meta = {'role': role, 'label': stream.config[role]['label'], 'connected': False, 'error': str(exc)}
                    socket.send_multipart([role.encode(), json.dumps(meta).encode(), b''])
                continue
            key = packet.stream_id, packet.frame_id
            if sent.get(role) == key:
                continue
            sent[role] = key
            meta = packet.metadata()
            stream.record('zmq_publisher', packet, meta['age_ms'])
            meta.update(role=role, label=stream.config[role]['label'], connected=True, timing=packet.timing,
                        brightness=round(packet.brightness, 1), sharpness=round(packet.sharpness, 1),
                        corrupt_frames=stream.corrupt_frames)
            socket.send_multipart([role.encode(), json.dumps(meta).encode(), packet.jpeg])
        stop.wait(poll_s)


class ZmqCapture(Capture):
    """Capture's latest-frame interface, fed by the publisher instead of the USB device."""
    def __init__(self, role, config, endpoint=ENDPOINT):
        self.endpoint = endpoint
        super().__init__(role, config)

    def run(self):
        socket = zmq.Context.instance().socket(zmq.SUB)
        socket.setsockopt(zmq.RCVHWM, HWM)
        socket.setsockopt(zmq.LINGER, 0)
        socket.setsockopt_string(zmq.SUBSCRIBE, self.role)
        socket.connect(self.endpoint)
        heard = time.monotonic()
        try:
            while not self.stopped.is_set():
                if not socket.poll(100):
                    if time.monotonic()-heard > PUBLISHER_TIMEOUT_S:
                        with self.lock:
                            self.error = f'ZMQ 퍼블리셔 응답 없음 ({self.endpoint}) — scripts/camera_zmq.py pub 실행 필요'
                    continue
                _, raw, jpeg = socket.recv_multipart()
                heard = time.monotonic()
                meta = json.loads(raw)
                if not jpeg:
                    with self.lock:
                        self.error = meta['error']
                    continue
                self.publish(meta, jpeg)
        finally:
            socket.close()

    def publish(self, meta, jpeg):
        bgr = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        rgb.flags.writeable = False
        now = time.monotonic_ns()
        packet = FramePacket(meta['stream_id'], meta['frame_id'], jpeg, rgb, meta['timing'], now, meta['time'],
                             meta['brightness'], meta['sharpness'])
        with self.lock:
            self.frames += 1
            self.packet = packet
            self.times.append(now)
            self.corrupt_frames = meta['corrupt_frames']
            self.error = None


def encode_browser_frame(meta, jpeg):
    """uint32 header length + JSON header + JPEG; the age is refreshed at send time."""
    if meta.get('connected'):
        origin = meta['capture_mono_ns'] or meta['received_mono_ns']
        meta = {**meta, 'age_ms': (time.monotonic_ns()-origin)/1e6}
    header = json.dumps(meta).encode()
    return struct.pack('>I', len(header))+header+jpeg


def create_app(endpoint=ENDPOINT):
    latest = {}
    changed = asyncio.Condition()

    async def receive(socket):
        sequence = 0
        while True:
            role, meta, jpeg = await socket.recv_multipart()
            sequence += 1
            latest[role.decode()] = sequence, json.loads(meta), jpeg
            async with changed:
                changed.notify_all()

    @contextlib.asynccontextmanager
    async def lifespan(_app):
        context = zmq.asyncio.Context()
        socket = context.socket(zmq.SUB)
        socket.setsockopt(zmq.RCVHWM, HWM)
        socket.setsockopt(zmq.LINGER, 0)
        socket.setsockopt_string(zmq.SUBSCRIBE, '')
        socket.connect(endpoint)
        receiver = asyncio.create_task(receive(socket))
        try:
            yield
        finally:
            receiver.cancel()
            await asyncio.gather(receiver, return_exceptions=True)
            socket.close()
            context.term()

    app = FastAPI(title='WeldBot ZMQ cameras', lifespan=lifespan)

    @app.get('/')
    def page():
        return FileResponse(ROOT/'web/cameras_zmq.html', headers={'Cache-Control': 'no-store'})

    @app.get('/status')
    async def status():
        return {'endpoint': endpoint, 'cameras': {role: value[1] for role, value in latest.items()}}

    async def forward(websocket):
        sent = {}
        try:
            while True:
                async with changed:
                    await changed.wait_for(lambda: any(sent.get(role) != value[0] for role, value in latest.items()))
                for role in list(latest):
                    # Read the slot only now: a slow send must not leave this client an old frame.
                    sequence, meta, jpeg = latest[role]
                    if sent.get(role) != sequence:
                        sent[role] = sequence
                        await websocket.send_bytes(encode_browser_frame(meta, jpeg))
        except (WebSocketDisconnect, RuntimeError):
            pass

    @app.websocket('/ws')
    async def stream(websocket: WebSocket):
        await websocket.accept()
        sender = asyncio.create_task(forward(websocket))
        try:
            while (await websocket.receive())['type'] != 'websocket.disconnect':
                pass
        finally:
            sender.cancel()
            await asyncio.gather(sender, return_exceptions=True)

    return app
