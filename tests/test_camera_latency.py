"""Freshness and latest-only behavior under slow perception/display consumers."""
import threading
import time

import numpy as np
import pytest
from weldbot import live_cameras as cameras
from weldbot import v4l2_capture as v4l2


def stream(role, age_ms=30, frame_id=1, verified=True):
    now=time.monotonic_ns();stamp=now-int(age_ms*1e6)
    rgb=np.zeros((10,10,3),np.uint8);rgb.flags.writeable=False
    packet=cameras.FramePacket('session',frame_id,b'jpeg',rgb,
        {'capture_mono_ns':stamp if verified else None,'received_mono_ns':now,
         'timestamp_verified':verified,'driver_sequence':frame_id},now,time.time(),0,0)
    obj=object.__new__(cameras.Capture)
    obj.packet=packet;obj.lock=threading.Lock();obj.config={};obj.consumers={};obj.error=None
    return obj


def setup(monkeypatch, streams):
    monkeypatch.setattr(cameras,'capture',lambda role:streams[role])
    monkeypatch.setattr(cameras,'configuration',lambda:{'model_max_age_ms':200,'model_max_skew_ms':80})


def test_slow_consumer_skips_intermediate_frames(monkeypatch):
    s=stream('wrist',frame_id=1);setup(monkeypatch,{'wrist':s})
    first=cameras.model_input(('wrist',))
    s.packet=stream('wrist',frame_id=16).packet
    current=cameras.model_input(('wrist',),after={'wrist':'session:1'})
    assert current.packets['wrist'].frame_id==16
    assert first.packets['wrist'].frame_id==1
    assert s.consumers['policy']['skipped']==14
    assert len(current.packets)==1
    with pytest.raises(ValueError):
        current.packets['wrist'].rgb[0,0,0]=255


def test_stale_or_unverified_input_is_rejected(monkeypatch):
    for age,verified in ((250,True),(20,False),(-10,True)):
        setup(monkeypatch,{'wrist':stream('wrist',age_ms=age,verified=verified)})
        with pytest.raises(cameras.FrameUnavailable):cameras.model_input(('wrist',))


def test_duplicate_and_unsynchronized_pair_rejected(monkeypatch):
    setup(monkeypatch,{'top':stream('top',20),'wrist':stream('wrist',130)})
    with pytest.raises(cameras.FrameUnavailable,match='시간차'):cameras.model_input()
    with pytest.raises(cameras.FrameUnavailable,match='중복'):
        cameras.model_input(('wrist',),after={'wrist':'session:1'})


def test_slow_inference_output_expires(monkeypatch):
    s=stream('wrist');setup(monkeypatch,{'wrist':s})
    sample=cameras.model_input(('wrist',))
    origin=s.packet.timing['capture_mono_ns']
    monkeypatch.setattr(cameras.time,'monotonic_ns',lambda:origin+201_000_000)
    with pytest.raises(cameras.FrameUnavailable,match='모델 결과 만료'):sample.assert_fresh()


def test_driver_ready_buffers_drained_before_requeue(monkeypatch):
    import struct
    c=object.__new__(v4l2.MjpegCapture);c.fd=1;c.maps=[b'old',b'new'];c.buffer_count=2;c.drained=0;c.negotiated_fps=30
    events=[]
    monkeypatch.setattr(v4l2.select,'select',lambda *a:([1],[],[]))
    def ioctl(fd,request,b):
        nr=request&255;events.append(nr)
        if nr==17:
            index=events.count(17)-1
            struct.pack_into('=IIII',b,0,index,1,3,0x2000)
            now=time.monotonic_ns()-30_000_000
            struct.pack_into('=qq',b,24,now//1_000_000_000,(now%1_000_000_000)//1000)
            struct.pack_into('=I',b,56,index+5)
    monkeypatch.setattr(v4l2.fcntl,'ioctl',ioctl)
    jpeg,meta=c.read_latest()
    assert jpeg==b'new' and meta['driver_sequence']==6
    assert events==[17,17,15,15]
    assert meta['driver_drained_total']==1 and meta['timestamp_verified']
