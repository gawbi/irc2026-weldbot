"""ZMQ publisher to WebSocket path, without USB hardware."""
import json
import socket
import struct
import threading
import time

from fastapi.testclient import TestClient
import cv2
import numpy as np
import pytest
import zmq

from weldbot import camera_zmq, live_cameras
from weldbot.live_cameras import FramePacket, FrameUnavailable


class FakeStream:
    """Advances one frame per latest() call, like a camera faster than the publisher."""
    corrupt_frames = 2

    def __init__(self, role, available=True, jpeg=None):
        self.config = {role: {'label': role}}
        self.available, self.frame = available, 0
        self.jpeg = jpeg or f'jpeg-{role}'.encode()

    def latest(self):
        if not self.available:
            raise FrameUnavailable('장치 없음')
        self.frame += 1
        now = time.monotonic_ns()
        return FramePacket('session', self.frame, self.jpeg, np.zeros((1, 1, 3), np.uint8),
                           {'capture_mono_ns': now, 'received_mono_ns': now, 'timestamp_verified': True,
                            'driver_sequence': self.frame}, now, time.time(), 120.0, 30.0)

    def record(self, *args):
        pass


def free_endpoint():
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        return f'tcp://127.0.0.1:{probe.getsockname()[1]}'


class Running:
    """Publisher thread for the duration of a test."""
    def __init__(self, streams, endpoint):
        self.context = zmq.Context()
        self.socket = camera_zmq.publisher(self.context, endpoint)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=camera_zmq.publish_frames, args=(self.stop, self.socket, streams),
                                       kwargs={'poll_s': 0.01})

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.stop.set()
        self.thread.join(3)
        self.socket.close()
        self.context.term()


def decode(message):
    size = struct.unpack('>I', message[:4])[0]
    return json.loads(message[4:4+size]), message[4+size:]


def receive_until_each_role(websocket, roles):
    seen = {}
    while set(seen) != set(roles):
        meta, jpeg = decode(websocket.receive_bytes())
        seen[meta['role']] = meta, jpeg
    return seen


def test_browser_receives_both_cameras_through_zmq():
    endpoint = free_endpoint()
    streams = {'top': FakeStream('top'), 'wrist': FakeStream('wrist')}
    with Running(streams, endpoint), TestClient(camera_zmq.create_app(endpoint)) as client:
        assert '<canvas id="wrist-canvas"' in client.get('/').text
        with client.websocket_connect('/ws') as websocket:
            seen = receive_until_each_role(websocket, streams)
        status = client.get('/status').json()
    for role in streams:
        meta, jpeg = seen[role]
        assert jpeg == f'jpeg-{role}'.encode()
        assert meta['connected'] and meta['corrupt_frames'] == 2 and meta['brightness'] == 120.0
        assert 0 <= meta['age_ms'] < 5000
    assert set(status['cameras']) == {'top', 'wrist'}


def test_unavailable_camera_reports_error_without_image():
    endpoint = free_endpoint()
    streams = {'top': FakeStream('top', available=False), 'wrist': FakeStream('wrist')}
    with Running(streams, endpoint), TestClient(camera_zmq.create_app(endpoint)) as client:
        with client.websocket_connect('/ws') as websocket:
            seen = receive_until_each_role(websocket, streams)
    meta, jpeg = seen['top']
    assert meta['connected'] is False and meta['error'] == '장치 없음' and jpeg == b''
    assert seen['wrist'][0]['connected'] is True


def test_publisher_sends_each_frame_once():
    class Repeating(FakeStream):
        def latest(self):
            self.frame = 1
            return FramePacket('session', 1, self.jpeg, np.zeros((1, 1, 3), np.uint8),
                               {'capture_mono_ns': 1, 'received_mono_ns': 1, 'timestamp_verified': True},
                               1, 0.0, 0.0, 0.0)

    sent = []
    class Socket:
        def send_multipart(self, parts):
            sent.append(parts)

    stop = threading.Event()
    thread = threading.Thread(target=camera_zmq.publish_frames, args=(stop, Socket(), {'top': Repeating('top')}),
                              kwargs={'poll_s': 0.001})
    thread.start()
    time.sleep(0.05)
    stop.set()
    thread.join(3)
    assert len(sent) == 1


JPEG = cv2.imencode('.jpg', np.zeros((8, 8, 3), np.uint8))[1].tobytes()
CONFIG = {'top': {'label': '상단', 'device': '/dev/test'}, 'wrist': {'label': '손목', 'device': '/dev/test'},
          'model_max_age_ms': 200, 'model_max_skew_ms': 80}


def wait_until(condition, timeout=3):
    deadline = time.monotonic()+timeout
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.005)
    assert condition()


@pytest.fixture
def subscribers():
    created = []

    def create(role, endpoint):
        created.append(camera_zmq.ZmqCapture(role, CONFIG, endpoint))
        return created[-1]
    yield create
    for stream in created:
        stream.stopped.set()
        stream.thread.join(3)


def test_several_subscribers_read_the_same_camera_and_stay_model_ready(monkeypatch, subscribers):
    endpoint = free_endpoint()
    streams = {role: FakeStream(role, jpeg=JPEG) for role in ('top', 'wrist')}
    first = {'top': subscribers('top', endpoint), 'wrist': subscribers('wrist', endpoint)}
    second = subscribers('top', endpoint)
    with Running(streams, endpoint):
        wait_until(lambda: all(s.packet for s in (*first.values(), second)))
        monkeypatch.setattr(live_cameras, 'capture', lambda role: first[role])
        monkeypatch.setattr(live_cameras, 'configuration', lambda: CONFIG)
        sample = live_cameras.model_input()
    packet = sample.packets['top']
    assert packet.rgb.shape == (8, 8, 3) and packet.jpeg == JPEG and not packet.rgb.flags.writeable
    assert packet.timing['timestamp_verified'] and packet.timing['driver_sequence'] == packet.frame_id
    assert second.packet.stream_id == 'session' and second.corrupt_frames == 2


def test_subscriber_reports_camera_error_and_missing_publisher(monkeypatch, subscribers):
    monkeypatch.setattr(camera_zmq, 'PUBLISHER_TIMEOUT_S', 0.1)
    endpoint = free_endpoint()
    stream = subscribers('top', endpoint)
    with Running({'top': FakeStream('top', available=False)}, endpoint):
        wait_until(lambda: stream.error == '장치 없음')
    wait_until(lambda: 'ZMQ 퍼블리셔 응답 없음' in (stream.error or ''))
    with pytest.raises(FrameUnavailable):
        stream.latest()


def test_capture_subscribes_by_default_and_usb_is_opt_in(monkeypatch):
    created = []
    monkeypatch.setattr(live_cameras, '_captures', {})
    monkeypatch.setattr(live_cameras, 'configuration', lambda: CONFIG)
    monkeypatch.setattr(live_cameras, 'Capture', lambda *a: created.append('usb') or 'usb')
    monkeypatch.setattr(camera_zmq, 'ZmqCapture', lambda *a: created.append('zmq') or 'zmq')
    monkeypatch.delenv('WELDBOT_CAMERA_TRANSPORT', raising=False)
    assert live_cameras.capture('top') == 'zmq'
    monkeypatch.setenv('WELDBOT_CAMERA_TRANSPORT', 'usb')
    assert live_cameras.capture('wrist') == 'usb'
    assert created == ['zmq', 'usb']
