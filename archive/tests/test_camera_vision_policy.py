"""No CAD/virtual substitution for the camera-required T-plate demo."""
import json
import threading
import time
from types import SimpleNamespace

import numpy as np
from fastapi import FastAPI
from fastapi.testclient import TestClient
from weldbot import live_cameras
from weldbot.vision_policy import planning_error, execution_error


def test_auto_plan_requires_visual_seams():
    assert planning_error('t_plate_pac','auto',None,'sim',False)
    assert planning_error('t_plate_pac','vision',[object()],'sim',True)
    assert planning_error('t_plate_pac','auto',[object()],'camera',True) is None
    assert planning_error('t_plate_pac','cad',None,'sim',False) is None
    assert planning_error('fillet','auto',None,'sim',False) is None


def test_real_t_plate_cannot_use_cad_or_virtual_plan():
    for source in ('cad','cad_jig','vision_sim',None):
        assert execution_error('t_plate_pac','real',source)
    assert execution_error('t_plate_pac','real','vision_camera') is None
    assert execution_error('t_plate_pac','sim','cad') is None


def test_stale_usb_frame_is_not_served(monkeypatch):
    stream = object.__new__(live_cameras.Capture)
    stream.role='top';stream.config={'top':{'label':'상단'}};stream.device='/dev/test'
    stream.lock=threading.Lock();stream.frames=1;stream.error=None
    stream.times=[];stream.consumers={}
    old = time.monotonic_ns()-10_000_000_000
    stream.packet=live_cameras.FramePacket('test',1,b'stale',np.zeros((20,20,3),np.uint8),
        {'capture_mono_ns':old,'received_mono_ns':old,'timestamp_verified':True},old,time.time()-10,0,0)
    monkeypatch.setattr(live_cameras,'capture',lambda role:stream)
    app=FastAPI();app.include_router(live_cameras.router)
    with TestClient(app) as client:
        assert client.get('/api/cameras/live/status').json()['cameras'][0]['connected'] is False
        assert client.get('/api/cameras/live/top.jpg').status_code == 503


def test_unknown_camera_is_rejected():
    app=FastAPI();app.include_router(live_cameras.router)
    with TestClient(app) as client:
        assert client.get('/api/cameras/live/laptop.jpg').status_code == 404
