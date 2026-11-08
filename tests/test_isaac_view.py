"""An offline/stale simulator must not be presented as a live robot view."""
import json
import time
import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient
from weldbot import isaac_view


@pytest.fixture(autouse=True)
def isolate_simulation_monitor(tmp_path,monkeypatch):
    monkeypatch.setattr(isaac_view,'SIM_COLLECTION',tmp_path/'collection')


def test_missing_simulator_is_offline(tmp_path, monkeypatch):
    monkeypatch.setattr(isaac_view, "OUTPUT", tmp_path)
    app = FastAPI()
    app.include_router(isaac_view.router)
    with TestClient(app) as c:
        assert c.get("/api/isaac/status").json()["running"] is False
        assert c.get("/api/isaac/frame.jpg").status_code == 503


def test_demo_controls_require_a_fresh_simulator_and_scope_commands_to_its_session(tmp_path,monkeypatch):
    monkeypatch.setattr(isaac_view,'SIM_COLLECTION',tmp_path)
    app=FastAPI();app.include_router(isaac_view.router)
    with TestClient(app) as client:
        assert client.post('/api/sim-demo/start').status_code==409
        state={'time':time.time(),'phase':'preview','demo_available':True,'dataset':'session-a','last_capture_time':time.time()}
        (tmp_path/'status.json').write_text(json.dumps(state))
        for action in ('start','stop'):
            response=client.post('/api/sim-demo/'+action)
            assert response.json()['scope']=='isaac_simulation_only'
            command=json.loads((tmp_path/'demo_request.json').read_text())
            assert command['action']==action and command['dataset']=='session-a'
        assert client.post('/api/sim-demo/real').status_code==404
        state['last_capture_time']=time.time()-10
        (tmp_path/'status.json').write_text(json.dumps(state))
        assert client.post('/api/sim-demo/start').status_code==409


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


@pytest.mark.parametrize('role',['side','front'])
def test_third_camera_cannot_reuse_a_previous_recordings_frame(tmp_path,monkeypatch,role):
    monkeypatch.setattr(isaac_view,'SIM_COLLECTION',tmp_path)
    (tmp_path/(role+'.jpg')).write_bytes(b'old third-camera frame')
    (tmp_path/'status.json').write_text(json.dumps({'time':time.time(),'last_capture_time':time.time(),
        'phase':'capturing','preview_roles':['top','wrist']}))
    app=FastAPI();app.include_router(isaac_view.router)
    with TestClient(app) as c:assert c.get('/api/sim-collection/frame/'+role+'.jpg').status_code==503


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


@pytest.mark.parametrize('capture_age,running',[(0,True),(10,False)])
def test_live_preview_requires_fresh_real_render_frames(tmp_path,monkeypatch,capture_age,running):
    monkeypatch.setattr(isaac_view,'OUTPUT',tmp_path/'native')
    monitor=tmp_path/'collection';monitor.mkdir()
    (monitor/'status.json').write_text(json.dumps({'time':time.time(),'last_capture_time':time.time()-capture_age,
        'purpose':'live_preview','phase':'preview','dataset':'live-view','preview_frame':9,
        'saved_frames':0,'visualization':'browser_3d','preview_roles':['top','wrist']}))
    app=FastAPI();app.include_router(isaac_view.router)
    with TestClient(app) as c:
        state=c.get('/api/isaac/status').json()
        assert state['running'] is running
        if running:assert state['saved_frames']==0 and state['frames']==9


def test_web_act_start_launches_only_the_fixed_simulation_entrypoint(tmp_path,monkeypatch):
    import subprocess
    monkeypatch.setattr(isaac_view,'ROOT',tmp_path)
    outputs=tmp_path/'outputs';run=outputs/'trained';checkpoint=run/'training/checkpoints/last/pretrained_model';checkpoint.mkdir(parents=True)
    (checkpoint/'model.safetensors').write_bytes(b'model');(run/'deployment_contract.json').write_text('{}')
    (outputs/'act_xyz30_job.json').write_text(json.dumps({'run':str(run)}))
    calls=[]
    def launch(command,**kwargs):
        calls.append(command);return subprocess.CompletedProcess(command,0,'','')
    monkeypatch.setattr(subprocess,'run',launch)
    app=FastAPI();app.include_router(isaac_view.router)
    with TestClient(app) as client:
        response=client.post('/api/policy/simulation/start')
        assert response.json()['scope']=='isaac_simulation_only'
        assert len(calls)==1 and calls[0][-1]==str(tmp_path/'scripts/start_act_simulation.py')
        assert not any('follower' in arg or 'teleop' in arg for arg in calls[0])
        (outputs/'policy_runtime_status.json').write_text(json.dumps({'phase':'initializing','time':time.time()}))
        assert client.post('/api/policy/simulation/start').status_code==409
        assert len(calls)==1


def test_web_act_start_rejects_checkpoint_outside_project_outputs(tmp_path,monkeypatch):
    monkeypatch.setattr(isaac_view,'ROOT',tmp_path)
    outputs=tmp_path/'outputs';outputs.mkdir()
    (outputs/'act_xyz30_job.json').write_text(json.dumps({'run':'/tmp/external-model'}))
    app=FastAPI();app.include_router(isaac_view.router)
    with TestClient(app) as client:assert client.post('/api/policy/simulation/start').status_code==503


def test_changed_tool_rejects_old_act_before_starting_any_process(tmp_path,monkeypatch):
    import subprocess
    monkeypatch.setattr(isaac_view,'ROOT',tmp_path)
    (tmp_path/'config').mkdir()
    (tmp_path/'config/laser_tool_assembly.json').write_text('{"enabled":true}')
    def forbidden(*args,**kwargs):raise AssertionError('No process may be started')
    monkeypatch.setattr(subprocess,'run',forbidden)
    app=FastAPI();app.include_router(isaac_view.router)
    with TestClient(app) as client:
        assert client.post('/api/policy/simulation/start').status_code==409
        assert client.get('/api/policy/status').json()['simulation_start_blocked']
