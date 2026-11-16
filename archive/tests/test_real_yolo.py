import base64
import json
import time
from types import SimpleNamespace
import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient
from weldbot import real_yolo,live_cameras


@pytest.mark.parametrize('age,session,verified,expected',[
    (100,'a',True,True),(600,'a',True,False),(-10,'a',True,False),
    (100,'old',True,False),(100,'a',False,False),
])
def test_real_results_reject_expired_unverified_and_reconnected_frames(age,session,verified,expected):
    result={'ready':True,'timestamp_verified':verified,'stream_id':session,'capture_mono_ns':int((1000-age)*1e6)}
    assert real_yolo.fresh_result(result,'a',now_ns=int(1000e6)) is expected


def test_real_overlay_is_bound_to_its_own_source_frame_and_session(tmp_path,monkeypatch):
    monkeypatch.setattr(real_yolo,'OUTPUT',tmp_path)
    monkeypatch.setattr(live_cameras,'capture',lambda role:SimpleNamespace(latest=lambda:SimpleNamespace(stream_id='current')))
    result={'ready':True,'timestamp_verified':True,'stream_id':'current','frame_id':17,
        'capture_mono_ns':time.monotonic_ns(),'jpeg_b64':base64.b64encode(b'exact-source-jpeg').decode(),
        'detections':{'drawn_segments':2},'inference_ms':{'inference':42}}
    path=tmp_path/'top.json';path.write_text(json.dumps(result))
    app=FastAPI();app.include_router(real_yolo.router)
    with TestClient(app) as client:
        response=client.get('/api/cameras/yolo/top.jpg')
        assert response.content==b'exact-source-jpeg'
        assert response.headers['x-frame-id']=='17'
        assert response.headers['x-inference-state']=='detected'
        assert 'jpeg_b64' not in client.get('/api/cameras/yolo/status').json()['cameras']['top']
        result['stream_id']='old';path.write_text(json.dumps(result))
        assert client.get('/api/cameras/yolo/top.jpg').status_code==503
        assert client.get('/api/cameras/yolo/status').json()['cameras']['top']['ready'] is False
        assert client.get('/api/cameras/yolo/unknown.jpg').status_code==404


def test_camera_disconnect_is_not_reported_as_no_detection(monkeypatch):
    def missing():raise live_cameras.FrameUnavailable('unplugged')
    monkeypatch.setattr(live_cameras,'capture',lambda role:SimpleNamespace(latest=missing))
    assert real_yolo.latest('top')=={'ready':False,'reason':'camera_unavailable'}
