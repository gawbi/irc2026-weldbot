"""Exercise the recording lifecycle with synchronized synthetic telemetry, never real motors."""
import base64
from copy import deepcopy
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import cv2
from fastapi import FastAPI
from fastapi.testclient import TestClient
import numpy as np
import pytest

from weldbot import episode_collection as module
from weldbot.image_preprocessing import training_image
from weldbot.observation_sync import JOINTS


@pytest.fixture
def studio(monkeypatch, tmp_path):
    monkeypatch.setattr(module, 'ROOT', tmp_path)
    service = module.Collection()
    monkeypatch.setattr(service, 'ensure_monitor', lambda: None)
    profile = {'raw_resolution': [16, 12], 'camera_age_budget_ms': 200,
               'camera_state_skew_budget_ms': 80, 'physical_mount_and_focus_confirmed': True,
               'training_resize': [16, 12], 'training_resize_method': 'letterbox',
               'cameras': {'top': {'resolution': [16, 12]}, 'wrist': {'resolution': [32, 18]}}}
    monkeypatch.setattr(service, 'camera_check', lambda: deepcopy(profile))
    tick = {'frame': 0, 'stamp': 0}

    def trace():
        now = time.monotonic_ns()
        tick['stamp'] = now-10_000_000
        return {'mode': 'teleop', 'trace_schema': 2, 'session_id': 'synthetic-only',
                'ramp_active': False, 'state_read_ns': [now-5_000_000, now-4_000_000],
                'command_ns': [now-3_000_000, now-2_000_000],
                'state_before': dict.fromkeys(JOINTS, 1), 'sent': dict.fromkeys(JOINTS, 2)}

    monkeypatch.setattr(service, 'telemetry', trace)

    def sample(**kwargs):
        tick['frame'] += 1
        packets = {}
        frames = {}
        for role, (w, h) in [('top', (16,12)), ('wrist', (32,18))]:
            _, jpeg = cv2.imencode('.jpg', np.full((h,w,3), 120, np.uint8))
            packets[role] = SimpleNamespace(jpeg=jpeg.tobytes(), frame_id=tick['frame'], stream_id=role)
            frames[role] = {'timestamp_verified': True, 'capture_mono_ns': tick['stamp'],
                            'stream_id': role, 'frame_id': tick['frame']}
        return SimpleNamespace(packets=packets, metadata=lambda: {'frames': frames})

    monkeypatch.setattr(module.live_cameras, 'model_input', sample)
    monkeypatch.setattr(module, 'collection', service)
    monkeypatch.setitem(sys.modules, 'weldbot.server', SimpleNamespace(core=SimpleNamespace(snapshot=lambda: {'exec':None,'real':{}})))
    app = FastAPI()
    app.include_router(module.router)
    with TestClient(app) as client:
        yield service, client, tmp_path
    service.close()


def test_record_stop_replay_and_explicit_success_review(studio):
    service, client, root = studio
    start = client.post('/api/collection/start', json={'task':'fixture only', 'workpiece':'corner3_pac','seconds':2})
    assert start.status_code == 200
    name = start.json()['episode']
    assert client.post('/api/collection/start', json={'task':'duplicate','workpiece':'corner3_pac'}).status_code == 409
    assert client.post(f'/api/collection/episodes/{name}/review', json={'success':True,'note':'too early'}).status_code == 409
    deadline = time.monotonic()+3
    while service.active and service.active['frames'] < 22 and time.monotonic() < deadline:
        time.sleep(.02)
    assert client.post('/api/collection/stop', json={}).status_code == 200
    manifest = json.loads((module.episode_path(name)/'manifest.json').read_text())
    assert manifest['frames'] >= 20 and manifest['quality']['ok']
    assert manifest['success_review'] is None and not manifest['training_approved']
    assert manifest['camera_profile']['cameras']['wrist']['resolution'] == [32,18]
    rows = client.get(f'/api/collection/episodes/{name}/frames').json()['frames']
    assert rows[0]['state'] == [1]*7 and rows[0]['action'] == [2]*7
    for role in ('top','wrist'):
        filename = Path(rows[0]['images'][role]).name
        image = client.get(f'/api/collection/episodes/{name}/images/{filename}')
        assert image.status_code == 200 and image.content[:2] == b'\xff\xd8'
    assert client.post(f'/api/collection/episodes/{name}/review',json={'success':True,'note':'checked fixture'}).status_code == 200
    assert client.get('/api/collection/episodes').json()['successful'] == 1
    assert client.post(f'/api/collection/episodes/{name}/review',json={'success':False,'note':'exclude fixture'}).status_code == 200
    assert client.get('/api/collection/episodes').json()['successful'] == 0
    assert (root/'datasets/teleop_raw'/name/'frames.jsonl').is_file()


def test_no_camera_confirmation_prevents_creating_episode(studio, monkeypatch):
    service, client, root = studio
    def blocked():
        raise ValueError('카메라 확인 필요')
    monkeypatch.setattr(service, 'camera_check', blocked)
    response = client.post('/api/collection/start',json={'task':'fixture','workpiece':'corner3_pac'})
    assert response.status_code == 409 and '카메라' in response.json()['detail']
    assert not (root/'datasets/teleop_raw').exists()


def test_stream_loss_closes_episode_and_blocks_training_approval(studio, monkeypatch):
    service, client, root = studio
    name = service.start('fixture', 'corner3_pac', 2)
    monkeypatch.setattr(service, 'telemetry', lambda: None)
    service.worker.join(timeout=3)
    assert service.active is None and '끊겨' in service.error
    m = json.loads((module.episode_path(name)/'manifest.json').read_text())
    assert m['finished'] and m['recording_error'] and not m['training_approved']
    assert client.post(f'/api/collection/episodes/{name}/review',json={'success':True,'note':'invalid'}).status_code == 409


def test_path_escape_and_non_episode_paths_rejected(studio):
    _, client, root = studio
    with pytest.raises(ValueError):
        module.episode_path('../outside')
    outside = root/'outside'
    outside.mkdir()
    datasets = root/'datasets/teleop_raw'
    datasets.mkdir(parents=True)
    name = 'episode_20261106_123456_123456'
    (datasets/name).symlink_to(outside, target_is_directory=True)
    assert client.get(f'/api/collection/episodes/{name}/frames').status_code == 409


def test_widescreen_letterbox_preserves_full_width_and_aspect_ratio():
    image = np.full((720,1280,3), 200, np.uint8)
    image[:,0:64] = (0,0,255)
    image[:,-64:] = (0,255,0)
    result = training_image(image,(320,240),'letterbox')
    assert result.shape == (240,320,3)
    assert np.all(result[:30] == 0) and np.all(result[210:] == 0)
    assert result[120,0].tolist() == [0,0,255]
    assert result[120,-1].tolist() == [0,255,0]


def test_start_teleop_requires_operator_confirmation(studio):
    service, _, _ = studio
    with pytest.raises(ValueError, match='직접 확인'):
        service.start_teleop(False)
    assert service.bridge is None


def test_camera_readiness_is_separate_from_teleop_readiness(studio, monkeypatch):
    service, _, _ = studio
    monkeypatch.setattr(service, 'telemetry', lambda: None)
    state=service.status()
    assert state['camera_ready'] is True
    assert state['ready'] is False


def test_policy_image_rotates_like_the_camera_page_and_swaps_portrait_size():
    from weldbot.image_preprocessing import camera_training_size, policy_image
    image = np.zeros((720,1280,3), np.uint8)
    image[:,:64] = (0,0,255)          # sensor left edge, red in BGR
    profile = {'training_resize':[320,240],'training_resize_method':'letterbox',
               'cameras':{'top':{'training_rotation_deg':180},'wrist':{'training_rotation_deg':270}}}
    assert camera_training_size(profile,'wrist') == (240,320)
    wrist = policy_image(image,profile,'wrist')   # 270° clockwise: left edge -> bottom
    assert wrist.shape == (320,240,3)
    assert wrist[-1,120].tolist() == [255,0,0] and wrist[0,120].tolist() == [0,0,0]
    top = policy_image(image[:480,:640],profile,'top')   # 180°: left edge -> right
    assert top.shape == (240,320,3) and top[120,-1].tolist() == [255,0,0]
    assert policy_image(image[:480,:640],{**profile,'cameras':{}},'top')[120,0].tolist() == [255,0,0]


def test_native_training_size_keeps_each_camera_unchanged():
    from weldbot.image_preprocessing import camera_training_size, policy_image
    profile = {'training_resize':'native','training_resize_method':'letterbox','raw_resolution':[640,480],
               'cameras':{'top':{'resolution':[640,480]},'wrist':{'resolution':[1280,720]}}}
    assert camera_training_size(profile,'top') == (640,480)
    assert camera_training_size(profile,'wrist') == (1280,720)
    image = np.random.default_rng(0).integers(0,255,(720,1280,3),dtype=np.uint8)
    assert np.array_equal(policy_image(image,profile,'wrist'), image[...,::-1])
