"""GUI episode collection. Recording reads telemetry; only explicit teleop start controls arms."""
import atexit
import base64
from datetime import datetime
import json
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import subprocess
import threading
import time

from fastapi import APIRouter, HTTPException
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field

from . import live_cameras
from .observation_sync import vector
from .raw_demonstrations import RawEpisode
from .training_setup import require_collection_profile

ROOT = Path(__file__).resolve().parents[1]
router = APIRouter(prefix='/api/collection')


def atomic_json(path, data):
    tmp = path.with_suffix('.json.tmp')
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2))
    tmp.replace(path)


def episode_path(name):
    if not re.fullmatch(r'episode_\d{8}_\d{6}_\d{6}', name):
        raise ValueError('올바른 에피소드 이름이 아닙니다.')
    root = (ROOT/'datasets/teleop_raw').resolve()
    path = (root/name).resolve()
    if path.parent != root or not path.is_dir():
        raise ValueError('에피소드를 찾을 수 없습니다.')
    return path


def quality(path):
    from scripts.export_teleop_lerobot import resample
    try:
        rows = [json.loads(line) for line in (path/'frames.jsonl').read_text().splitlines() if line]
        indices, lag = resample(rows)
        return {'ok': True, 'resampled_frames': len(indices), 'max_lag_ms': float(max(lag))}
    except (OSError, ValueError, KeyError) as exc:
        return {'ok': False, 'reason': str(exc)}


class Collection:
    def __init__(self):
        self.lock = threading.RLock()
        self.shutdown = threading.Event()
        self.stop_record = threading.Event()
        self.monitor = None
        self.worker = None
        self.bridge = None
        self.bridge_log = None
        self.trace = None
        self.trace_received = 0
        self.active = None
        self.last = None
        self.error = None

    def listen(self):
        import zmq
        sub = zmq.Context.instance().socket(zmq.SUB)
        sub.setsockopt(zmq.CONFLATE, 1)
        sub.setsockopt_string(zmq.SUBSCRIBE, '')
        sub.connect('tcp://127.0.0.1:5557')
        try:
            while not self.shutdown.is_set():
                if not sub.poll(100):
                    continue
                try:
                    trace = sub.recv_json()
                    if trace.get('trace_schema') != 2:
                        continue
                    vector(trace.get('state_before', trace.get('pos', {})))
                    with self.lock:
                        self.trace, self.trace_received = trace, time.monotonic()
                except (ValueError, KeyError, TypeError):
                    continue
        finally:
            sub.close(linger=0)

    def ensure_monitor(self):
        with self.lock:
            if self.monitor is None:
                self.monitor = threading.Thread(target=self.listen, daemon=True, name='episode-telemetry')
                self.monitor.start()

    def telemetry(self):
        with self.lock:
            if self.trace is None or time.monotonic()-self.trace_received > .5:
                return None
            return self.trace

    def camera_check(self):
        profile = require_collection_profile()
        for role in ('top', 'wrist'):
            stream = live_cameras.capture(role)
            packet = stream.latest(200, verified=True)
            expected = profile['cameras'][role].get('resolution', profile['raw_resolution'])
            if [packet.rgb.shape[1], packet.rgb.shape[0]] != expected or stream.device != profile['cameras'][role]['device']:
                raise ValueError(f'{role}: 확인된 카메라 설정과 다릅니다.')
        return profile

    def status(self):
        self.ensure_monitor()
        blockers = []
        camera_ready = True
        try:
            self.camera_check()
        except (ValueError, OSError, live_cameras.FrameUnavailable) as exc:
            blockers.append(str(exc))
            camera_ready = False
        trace = self.telemetry()
        if trace is None or trace.get('mode') != 'teleop':
            blockers.append('텔레옵 관절·명령 수신 대기. 두 팔을 연결한 뒤 텔레옵을 시작하세요.')
        elif trace.get('ramp_active') is not False:
            blockers.append('텔레옵 시작 자세 정렬 중입니다.')
        if trace is not None and trace.get('mode') == 'teleop':
            command = trace.get('command_ns', [0, 0])
            if len(command) != 2 or not 0 <= (time.monotonic_ns()-command[-1])/1e6 <= 500:
                blockers.append('관절 명령 데이터가 만료됐습니다.')
        with self.lock:
            active = dict(self.active) if self.active else None
            if active:
                active['elapsed_s'] = time.monotonic()-active.pop('started_mono')
            bridge_running = self.bridge is not None and self.bridge.poll() is None
            if self.bridge is not None and self.bridge.poll() not in (None, 0):
                self.error = '텔레옵 시작/통신 실패. outputs/collection/teleop.log를 확인하세요.'
            return {'ready': not blockers, 'camera_ready': camera_ready, 'blockers': blockers, 'active': active,
                    'last': self.last, 'error': self.error, 'teleop_owned': bridge_running,
                    'telemetry': {'connected': trace is not None,
                                  'mode': trace.get('mode') if trace else None,
                                  'state': vector(trace.get('state_before', trace.get('pos', {}))) if trace else None},
                    'storage_free_gb': round(shutil.disk_usage(ROOT).free/1024**3, 2)}

    def start_teleop(self, ready):
        if not ready:
            raise ValueError('두 팔 자세와 작업 공간을 직접 확인하고 체크하세요.')
        # Manual teleoperation does not consume images. Recording has its own
        # camera/profile checks; a failed camera must not prevent manual control.
        from .hardware import _ports_by_usb_serial
        ports = _ports_by_usb_serial()
        for role in ('leader', 'follower'):
            port = ports.get(role)
            if not port or not os.access(port, os.R_OK|os.W_OK):
                raise ValueError(f'{role}: USB 연결·전원·포트 권한을 확인하세요.')
            if not shutil.which('fuser'):
                raise ValueError('포트 점유 확인 도구 fuser가 없습니다.')
            used = subprocess.run(['fuser', port], capture_output=True, text=True)
            if used.returncode != 1 or used.stdout.strip():
                raise ValueError(f'{role}: 다른 프로그램이 포트를 사용 중이거나 점유 확인에 실패했습니다.')
        with self.lock:
            if self.active or (self.bridge is not None and self.bridge.poll() is None):
                raise ValueError('수집/텔레옵이 이미 실행 중입니다.')
            with socket.socket() as sock:
                sock.settimeout(.2)
                if sock.connect_ex(('127.0.0.1', 5557)) == 0:
                    raise ValueError('다른 텔레옵이 실행 중입니다. 기존 연결을 사용하세요.')
            output = ROOT/'outputs/collection'
            output.mkdir(parents=True, exist_ok=True)
            self.bridge_log = (output/'teleop.log').open('ab', buffering=0)
            self.bridge = subprocess.Popen(['bash', 'scripts/run_teleop.sh'], cwd=ROOT,
                    stdout=self.bridge_log, stderr=subprocess.STDOUT, start_new_session=True)
            self.error = None

    def stop_teleop(self):
        self.stop()
        with self.lock:
            if self.bridge is not None and self.bridge.poll() is None:
                self.bridge.send_signal(signal.SIGINT)
                try:
                    self.bridge.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    raise ValueError('텔레옵 종료 대기 중입니다. 팔 상태와 로그를 확인하세요.')
            if self.bridge_log:
                self.bridge_log.close()
                self.bridge_log = None

    def start(self, task, workpiece, seconds):
        if not task.strip() or workpiece not in ('corner3_pac', 't_plate_pac') or not 1 <= seconds <= 600:
            raise ValueError('작업 설명·실물 형상·최대 녹화 시간(1~600초)을 확인하세요.')
        self.ensure_monitor()
        with self.lock:
            if self.active or (self.worker and self.worker.is_alive()):
                raise ValueError('이미 녹화 중입니다.')
            state = self.status()
            if state['blockers']:
                raise ValueError(' / '.join(state['blockers']))
            if state['storage_free_gb'] < 1:
                raise ValueError('저장 공간이 1 GB 미만입니다.')
            profile = self.camera_check()
            profile['workpiece'] = {'kind': workpiece, 'source': 'operator_declaration'}
            name = datetime.now().strftime('episode_%Y%m%d_%H%M%S_%f')
            path = ROOT/'datasets/teleop_raw'/name
            episode = RawEpisode(path, profile, task.strip())
            self.active = {'episode': name, 'started_mono': time.monotonic(), 'frames': 0,
                           'rejected': {}, 'limit_s': seconds, 'task': task.strip()}
            self.stop_record.clear()
            self.error = None
            self.worker = threading.Thread(target=self.record, args=(episode, seconds), daemon=True, name='episode-recorder')
            self.worker.start()
            return name

    def record(self, episode, seconds):
        deadline = time.monotonic()+seconds
        last_ok = time.monotonic()
        last_camera = {}
        last_session = None
        error = None
        try:
            while not self.stop_record.is_set() and time.monotonic() < deadline:
                trace = self.telemetry()
                if trace is None or trace.get('mode') != 'teleop':
                    raise ValueError('텔레옵 통신이 끊겨 녹화를 종료했습니다.')
                session = trace.get('session_id')
                if last_session is not None and session != last_session:
                    raise ValueError('텔레옵이 재연결돼 녹화를 종료했습니다. 새 에피소드를 시작하세요.')
                last_session = session
                try:
                    sample = live_cameras.model_input(after=last_camera, consumer='gui_recorder')
                    metadata = sample.metadata()
                    for role, packet in sample.packets.items():
                        metadata['frames'][role]['jpeg_b64'] = base64.b64encode(packet.jpeg).decode('ascii')
                    if episode.append(trace, metadata):
                        last_ok = time.monotonic()
                        last_camera = {r: f'{p.stream_id}:{p.frame_id}' for r,p in sample.packets.items()}
                except live_cameras.FrameUnavailable as exc:
                    episode.rejected[str(exc)] += 1
                if time.monotonic()-last_ok > 2:
                    raise ValueError('2초 동안 유효한 영상·관절 쌍이 없어 녹화를 종료했습니다.')
                with self.lock:
                    self.active.update(frames=episode.count, rejected=dict(episode.rejected))
                if episode.count and episode.count % 20 == 0:
                    episode._write_summary()
                self.stop_record.wait(.025)
        except Exception as exc:
            error = str(exc)
        finally:
            episode.close()
            report = quality(episode.path)
            episode.summary.update(quality=report, recording_error=error)
            if error:
                episode.summary['training_approved'] = False
            atomic_json(episode.path/'manifest.json', episode.summary)
            with self.lock:
                self.last = {'episode': episode.path.name, 'frames': episode.count, 'quality': report, 'error': error}
                self.active = None
                self.error = error

    def stop(self):
        self.stop_record.set()
        worker = self.worker
        if worker and worker.is_alive():
            worker.join(timeout=5)
            if worker.is_alive():
                raise ValueError('녹화 파일 정리 중입니다. 잠시 후 다시 확인하세요.')

    def close(self):
        self.shutdown.set()
        self.stop()
        self.stop_teleop()
        if self.monitor:
            self.monitor.join(timeout=2)


collection = Collection()
atexit.register(collection.close)


def api_error(call):
    try:
        return call()
    except (ValueError, OSError, live_cameras.FrameUnavailable) as exc:
        raise HTTPException(409, str(exc)) from exc


@router.get('/status')
def status():
    return collection.status()


class StartRequest(BaseModel):
    task: str = Field(min_length=1, max_length=500)
    workpiece: str
    seconds: int = Field(default=60, ge=1, le=600)


@router.post('/start')
def start(req: StartRequest):
    from .server import core
    snapshot = core.snapshot()
    if snapshot.get('exec') is not None or snapshot.get('real', {}).get('connected'):
        raise HTTPException(409, '백엔드의 실물 연결·실행을 먼저 종료하세요.')
    return api_error(lambda: {'episode': collection.start(req.task, req.workpiece, req.seconds)})


@router.post('/stop')
def stop():
    api_error(collection.stop)
    return collection.status()


class TeleopRequest(BaseModel):
    operator_ready: bool = False


@router.post('/teleop/start')
def teleop_start(req: TeleopRequest):
    from .server import core
    snapshot = core.snapshot()
    if snapshot.get('exec') is not None or snapshot.get('real', {}).get('connected'):
        raise HTTPException(409, '백엔드의 실물 연결·실행을 먼저 종료하세요.')
    api_error(lambda: collection.start_teleop(req.operator_ready))
    return {'started': True}


@router.post('/teleop/stop')
def teleop_stop():
    api_error(collection.stop_teleop)
    return collection.status()


@router.get('/episodes')
def episodes():
    items = []
    for path in sorted((ROOT/'datasets/teleop_raw').glob('episode_*/manifest.json'), reverse=True):
        try:
            m = json.loads(path.read_text())
            if m.get('source') != 'physical_teleoperation':
                continue
            items.append({'episode': path.parent.name, **{key: m.get(key) for key in
                ('frames', 'task', 'created', 'finished', 'quality', 'success_review', 'training_approved', 'review_note', 'recording_error')}})
        except (OSError, ValueError):
            continue
    return {'episodes': items, 'successful': sum(i['training_approved'] is True for i in items),
            'directory': str(ROOT/'datasets/teleop_raw')}


@router.get('/episodes/{name}/frames')
def frames(name: str):
    def read():
        path = episode_path(name)
        rows = [json.loads(line) for line in (path/'frames.jsonl').read_text().splitlines() if line]
        return {'frames': [{k: row[k] for k in ('index', 'state', 'action', 'images', 'state_read_ns')} for row in rows]}
    return api_error(read)


@router.get('/episodes/{name}/images/{filename}')
def image(name: str, filename: str):
    def read():
        path = episode_path(name)
        if not re.fullmatch(r'(top|wrist)_[0-9a-f]{12}_\d{9,}\.jpg', filename):
            raise ValueError('올바른 이미지 이름이 아닙니다.')
        target = (path/'images'/filename).resolve()
        if target.parent != (path/'images').resolve() or not target.is_file():
            raise ValueError('이미지를 찾을 수 없습니다.')
        return FileResponse(target, media_type='image/jpeg')
    return api_error(read)


class ReviewRequest(BaseModel):
    success: bool
    note: str = Field(min_length=1, max_length=1000)


@router.post('/episodes/{name}/review')
def review(name: str, req: ReviewRequest):
    def save():
        with collection.lock:
            if collection.active and collection.active['episode'] == name:
                raise ValueError('녹화 종료 후 검토하세요.')
            path = episode_path(name)
            manifest = json.loads((path/'manifest.json').read_text())
            if not manifest.get('finished') or manifest.get('source') != 'physical_teleoperation':
                raise ValueError('정상 종료한 실물 에피소드만 검토할 수 있습니다.')
            report = quality(path)
            if not req.note.strip():
                raise ValueError('검토 메모를 입력하세요.')
            if req.success and (not report['ok'] or manifest.get('recording_error')):
                raise ValueError('시간 정렬/수집 오류가 있어 학습 승인할 수 없습니다. 다시 녹화하세요.')
            manifest.update(success_review=req.success, training_approved=req.success,
                            review_note=req.note.strip(), reviewed_at=time.time(), quality=report)
            atomic_json(path/'manifest.json', manifest)
            return manifest
    return api_error(save)
