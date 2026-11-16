"""Single latest-frame slot per USB camera; bounded-age preview/model consumers."""
import atexit
from collections import deque
from dataclasses import dataclass
import json
import os
from pathlib import Path
import threading
import time
import uuid

import cv2
import numpy as np
from fastapi import APIRouter, HTTPException
from fastapi.responses import Response
from pydantic import BaseModel, Field
from .v4l2_capture import CorruptFrame, MjpegCapture
from .camera_controls import ROLES as ROLES_WITH_BRIGHTNESS, apply_brightness

ROOT = Path(__file__).resolve().parents[1]
router = APIRouter()
MAX_CORRUPT_STREAK = 30  # About 1 s at 30 fps; beyond this the stream itself is treated as broken.


def configuration():
    config = json.loads((ROOT / 'config/camera_sources.json').read_text())
    for role, env in [('top', 'WELDBOT_CAMERA'), ('wrist', 'WELDBOT_WRIST_CAMERA'),('front','WELDBOT_FRONT_CAMERA')]:
        if role in config:config[role]['device'] = os.environ.get(env, config[role]['device'])
    return config


def camera_roles(config=None):
    config=configuration() if config is None else config
    return tuple(role for role in ('top','wrist','front') if role in config)


@dataclass(frozen=True)
class FramePacket:
    stream_id: str
    frame_id: int
    jpeg: bytes
    rgb: np.ndarray
    timing: dict
    published_ns: int
    wall_time: float
    brightness: float
    sharpness: float

    def metadata(self, now_ns=None):
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        origin = self.timing['capture_mono_ns'] or self.timing['received_mono_ns']
        return {**self.timing, 'stream_id': self.stream_id, 'frame_id': self.frame_id,
                'time': self.wall_time, 'published_mono_ns': self.published_ns,
                'age_ms': (now_ns-origin)/1e6,
                'receive_age_ms': (now_ns-self.timing['received_mono_ns'])/1e6,
                'driver_to_receive_ms': (self.timing['received_mono_ns']-origin)/1e6 if self.timing['timestamp_verified'] else None,
                'decode_publish_ms': (self.published_ns-self.timing['received_mono_ns'])/1e6,
                'age_basis': 'v4l2_monotonic' if self.timing['timestamp_verified'] else 'receive_only_unknown_upstream'}


class Capture:
    corrupt_frames = 0

    def __init__(self, role, config):
        self.role, self.config = role, config
        self.device = config[role]['device']
        self.lock = threading.Lock()
        self.stopped = threading.Event()
        self.packet = None
        self.frames = 0
        self.times = deque(maxlen=120)
        self.consumers = {}
        self.error = '연결 중'
        self.thread = threading.Thread(target=self.run, name=f'camera-{role}', daemon=True)
        self.thread.start()

    def run(self):
        while not self.stopped.is_set():
            source = None
            session = uuid.uuid4().hex
            try:
                settings = self.config[self.role]
                source = MjpegCapture(self.device, settings.get('width', self.config['width']),
                                      settings.get('height', self.config['height']), self.config['fps'])
                if self.role in ROLES_WITH_BRIGHTNESS:  # brightness step (config, camera_brightness.py)
                    try:
                        apply_brightness(self.device, configuration().get('brightness_step', 0))  # fresh: may have changed
                    except (OSError, ValueError):
                        pass  # a camera without the control still streams
                streak = 0
                while not self.stopped.is_set():
                    # No FPS sleep here: always drain the camera, regardless of consumer speed.
                    try:
                        jpeg, timing = source.read_latest()
                        bgr = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                        if bgr is None:
                            raise CorruptFrame('MJPEG 디코드 실패')
                    except CorruptFrame:
                        # Drop only this frame: the next one is ~33 ms away, a reopen costs over 1 s.
                        streak += 1
                        with self.lock:
                            self.corrupt_frames += 1
                        if streak >= MAX_CORRUPT_STREAK:
                            raise
                        continue
                    streak = 0
                    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                    rgb.flags.writeable = False
                    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                    brightness, sharpness = float(gray.mean()), float(cv2.Laplacian(gray, cv2.CV_64F).var())
                    now = time.monotonic_ns()
                    with self.lock:
                        self.frames += 1
                        self.packet = FramePacket(session, self.frames, jpeg, rgb, timing, now, time.time(), brightness, sharpness)
                        self.times.append(now)
                        self.error = None
            except Exception as exc:
                with self.lock:
                    self.error = str(exc)
            finally:
                if source is not None:
                    source.close()
            self.stopped.wait(1)

    def latest(self, max_age_ms=None, verified=False):
        max_age_ms = self.config.get('preview_max_age_ms', 500) if max_age_ms is None else max_age_ms
        with self.lock:
            packet = self.packet
        if packet is None:
            raise FrameUnavailable(self.error or '새 프레임 대기')
        meta = packet.metadata()
        if verified and not meta['timestamp_verified']:
            raise FrameUnavailable('촬영 드라이버 타임스탬프 미확인 — 모델 입력 거부')
        if not 0 <= meta['age_ms'] <= max_age_ms:
            raise FrameUnavailable(f"오래된 프레임 거부: {meta['age_ms']:.1f}ms > {max_age_ms}ms")
        return packet

    def snapshot(self):
        with self.lock:
            p, times, error, consumers = self.packet, list(self.times), self.error, {k:dict(v) for k,v in self.consumers.items()}
        meta = p.metadata() if p else {}
        live = p is not None and 0 <= meta['age_ms'] <= self.config.get('preview_max_age_ms', 500)
        detail = {'role': self.role, 'label': self.config[self.role]['label'], 'device': self.device,
                  'source': 'usb_raw', 'connected': live, 'time': p.wall_time if p else 0, 'frames': self.frames,
                  'age_s': meta.get('age_ms', 0)/1000 if p else None, **meta,
                  'capture_fps': (len(times)-1)*1e9/(times[-1]-times[0]) if len(times)>1 else 0,
                  'application_buffer_capacity': 1, 'queue_policy': 'overwrite_latest',
                  'corrupt_frames': self.corrupt_frames,
                  'size': [p.rgb.shape[1],p.rgb.shape[0]] if p else None,
                  'mean_brightness': round(p.brightness,1) if p else None,
                  'sharpness': round(p.sharpness,1) if p else None,
                  'error': error if live or error else '새 프레임 대기 시간 초과', 'consumers': consumers,
                  'intrinsics_calibrated': (ROOT/'config'/({'top':'camera_calibration.json','wrist':'wrist_camera_intrinsics.json','front':'front_camera_intrinsics.json'}[self.role])).exists(),
                  'extrinsics_calibrated': (ROOT/'config'/({'top':'camera_calibration.json','wrist':'wrist_camera_calibration.json','front':'front_camera_calibration.json'}[self.role])).exists()}
        return detail, p.jpeg if live else None, p.rgb.copy() if live else None

    def record(self, consumer, packet, age_ms):
        with self.lock:
            old = self.consumers.get(consumer, {})
            same_session = old.get('stream_id') == packet.stream_id
            last_id = old.get('frame_id', packet.frame_id)
            self.consumers[consumer] = {'stream_id':packet.stream_id, 'frame_id':packet.frame_id,
                'age_ms': age_ms, 'time':time.time(), 'reads':old.get('reads',0)+1,
                'skipped':old.get('skipped',0)+(max(0,packet.frame_id-last_id-1) if same_session else 0),
                'duplicates':old.get('duplicates',0)+int(same_session and last_id==packet.frame_id)}


class FrameUnavailable(RuntimeError):
    pass


_captures = {}
_manager_lock = threading.Lock()


def capture(role):
    if role not in camera_roles():
        raise HTTPException(404, '설정되지 않은 카메라입니다')
    with _manager_lock:
        if role not in _captures:
            if os.environ.get('WELDBOT_CAMERA_TRANSPORT', 'zmq') == 'usb':
                _captures[role] = Capture(role, configuration())
            else:
                from .camera_zmq import ZmqCapture
                _captures[role] = ZmqCapture(role, configuration())
        return _captures[role]


@dataclass(frozen=True)
class ModelInput:
    packets: dict
    max_age_ms: float
    sampled_ns: int

    def assert_fresh(self):
        now = time.monotonic_ns()
        for packet in self.packets.values():
            age = packet.metadata(now)['age_ms']
            if not 0 <= age <= self.max_age_ms:
                raise FrameUnavailable(f'모델 결과 만료: 원본 프레임 나이 {age:.1f}ms')

    def metadata(self):
        now = time.monotonic_ns()
        stamps = [p.timing['capture_mono_ns'] for p in self.packets.values()]
        return {'sampled_mono_ns':self.sampled_ns, 'frames':{r:p.metadata(now) for r,p in self.packets.items()},
                'pair_skew_ms':(max(stamps)-min(stamps))/1e6, 'max_age_ms':self.max_age_ms,
                'inference_executed':False}


def model_input(roles=('top','wrist'), after=None, consumer='policy'):
    """Call just before preprocessing/inference. No FIFO; reject stale, duplicate, skewed inputs.

    RGB: result.packets[role].rgb.copy(). Call result.assert_fresh() after inference
    before accepting an output. This adapter does not run a model or command motors.
    """
    config = configuration()
    budget = config.get('model_max_age_ms', 200)
    packets = {r:capture(r).latest(budget, verified=True) for r in roles}
    if not packets:
        raise FrameUnavailable('카메라 입력 없음')
    for role, packet in packets.items():
        previous = (after or {}).get(role)
        if previous and previous == f'{packet.stream_id}:{packet.frame_id}':
            raise FrameUnavailable('새 프레임 없음 — 같은 프레임 추론 중복 거부')
    result = ModelInput(packets,budget,time.monotonic_ns())
    skew = result.metadata()['pair_skew_ms']
    if skew > config.get('model_max_skew_ms', 80):
        raise FrameUnavailable(f'두 카메라 시간차 {skew:.1f}ms 초과')
    result.assert_fresh()
    for role,packet in packets.items():
        capture(role).record(consumer,packet,packet.metadata()['age_ms'])
    return result


def shared_frame(device=None):
    config = configuration()
    for role in camera_roles(config):
        if device is None and role != 'top':
            continue
        if device is None or os.path.realpath(device)==os.path.realpath(config[role]['device']):
            try:
                sample=model_input((role,),consumer='vision_snapshot')
                return True,sample.packets[role].rgb.copy()
            except FrameUnavailable:
                return True,None
    return False,None


@router.get('/api/cameras/live/status')
def status():
    return {'cameras':[capture(r).snapshot()[0] for r in camera_roles()], 'server_mono_ns':time.monotonic_ns(),
            'model_status':'not_connected', 'model_budget_ms':configuration().get('model_max_age_ms',200)}


@router.get('/api/cameras/live/{role}.jpg')
def frame(role: str):
    stream=capture(role)
    try:
        packet=stream.latest()
    except FrameUnavailable as exc:
        raise HTTPException(503,str(exc))
    meta=packet.metadata()
    stream.record('web_http',packet,meta['age_ms'])
    return Response(packet.jpeg,media_type='image/jpeg',headers={
        'Cache-Control':'no-store', 'X-Frame-Id':str(packet.frame_id), 'X-Stream-Id':packet.stream_id,
        'X-Driver-Sequence':str(meta['driver_sequence']), 'X-Frame-Age-Ms':str(meta['age_ms']),
        'X-Capture-Mono-Ns':str(meta['capture_mono_ns'] or 0),
        'X-Timestamp-Verified':str(meta['timestamp_verified']).lower(),
        'Server-Timing':f"frame_age;dur={meta['age_ms']:.3f}"})


class SampleRequest(BaseModel):
    roles: list[str] = Field(default_factory=lambda:['top','wrist'])
    after: dict[str,str] = Field(default_factory=dict)


@router.post('/api/cameras/model/sample')
def sample_model_input(req: SampleRequest):
    """Read-only adapter diagnostic; neither inference nor physical control."""
    try:
        return model_input(tuple(req.roles),req.after,consumer='adapter_diagnostic').metadata()
    except FrameUnavailable as exc:
        raise HTTPException(409,str(exc))


def close():
    for stream in list(_captures.values()):
        stream.stopped.set()
    for stream in list(_captures.values()):
        stream.thread.join(timeout=2)


atexit.register(close)


@router.post('/api/cameras/observation/sample')
def sample_observation(req: SampleRequest):
    """Atomic image/metadata packet for recording; same latest frames as inference.

    Carries the exact JPEG belonging to each frame ID, never a second HTTP image
    lookup that could accidentally return a newer frame than the metadata.
    """
    import base64
    try:
        sample = model_input(tuple(req.roles), req.after, consumer='demonstration_recorder')
        metadata = sample.metadata()
        for role, packet in sample.packets.items():
            metadata['frames'][role]['jpeg_b64'] = base64.b64encode(packet.jpeg).decode('ascii')
        return metadata
    except FrameUnavailable as exc:
        raise HTTPException(409, str(exc))
