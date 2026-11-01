"""An offline/stale simulator must not be presented as a live robot view."""
import json
import time
from fastapi import FastAPI
from fastapi.testclient import TestClient
from weldbot import isaac_view


def test_missing_simulator_is_offline(tmp_path, monkeypatch):
    monkeypatch.setattr(isaac_view, "OUTPUT", tmp_path)
    app = FastAPI()
    app.include_router(isaac_view.router)
    with TestClient(app) as c:
        assert c.get("/api/isaac/status").json()["running"] is False
        assert c.get("/api/isaac/frame.jpg").status_code == 503


def test_stale_frame_is_rejected(tmp_path, monkeypatch):
    monkeypatch.setattr(isaac_view, "OUTPUT", tmp_path)
    (tmp_path / "status.json").write_text(json.dumps({"time": time.time() - 30}))
    (tmp_path / "frame.jpg").write_bytes(b"old")
    app = FastAPI()
    app.include_router(isaac_view.router)
    with TestClient(app) as c:
        assert c.get("/api/isaac/status").json()["running"] is False
        assert c.get("/api/isaac/frame.jpg").status_code == 503


def test_browser_mode_cannot_serve_old_rtx_frame(tmp_path, monkeypatch):
    monkeypatch.setattr(isaac_view, 'OUTPUT', tmp_path)
    (tmp_path / 'status.json').write_text(json.dumps({'time': time.time(), 'visualization': 'browser_3d'}))
    (tmp_path / 'frame.jpg').write_bytes(b'previous RTX session')
    app = FastAPI()
    app.include_router(isaac_view.router)
    with TestClient(app) as c:
        assert c.get('/api/isaac/status').json()['running'] is True
        assert c.get('/api/isaac/frame.jpg').status_code == 503


def test_third_camera_cannot_reuse_a_previous_recordings_frame(tmp_path,monkeypatch):
    monkeypatch.setattr(isaac_view,'SIM_COLLECTION',tmp_path)
    (tmp_path/'side.jpg').write_bytes(b'old side frame')
    (tmp_path/'status.json').write_text(json.dumps({'time':time.time(),'last_capture_time':time.time(),
        'phase':'capturing','preview_roles':['top','wrist']}))
    app=FastAPI();app.include_router(isaac_view.router)
    with TestClient(app) as c:assert c.get('/api/sim-collection/frame/side.jpg').status_code==503


def test_only_completed_published_recording_can_be_streamed(tmp_path,monkeypatch):
    monkeypatch.setattr(isaac_view,'RECORDINGS',tmp_path)
    app=FastAPI();app.include_router(isaac_view.router)
    with TestClient(app) as c:
        assert c.get('/api/sim-recording/latest').json()=={'available':False}
        assert c.get('/api/sim-recording/video.mp4').status_code==503
        (tmp_path/'demo.mp4').write_bytes(b'completed recording')
        (tmp_path/'latest.json').write_text(json.dumps({'filename':'demo.mp4','duration_s':1}))
        assert c.get('/api/sim-recording/latest').json()['available']
        assert c.get('/api/sim-recording/video.mp4').content==b'completed recording'
        (tmp_path/'latest.json').write_text(json.dumps({'filename':'../not-public.mp4'}))
        assert not c.get('/api/sim-recording/latest').json()['available']
