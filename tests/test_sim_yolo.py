import json
import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient
from weldbot.sim_yolo import current_packet
from weldbot import isaac_view


@pytest.mark.parametrize('age,session,phase,expected',[
    (.5,'current','preview',True),
    (3,'current','preview',False),
    (-1,'current','preview',False),
    (.5,'previous','preview',False),
    (.5,'current','paused',False),
    (float('nan'),'current','preview',False),
])
def test_overlay_requires_fresh_source_in_the_current_session(age,session,phase,expected):
    packet={'capture_time':100-age,'dataset':session,'frame_id':1}
    assert current_packet(packet,{'dataset':'current','phase':phase},now=100)==expected


def test_api_does_not_serve_an_old_overlay_or_a_previous_session(tmp_path,monkeypatch):
    import time
    monkeypatch.setattr(isaac_view,'SIM_COLLECTION',tmp_path)
    packet={'ready':True,'capture_time':time.time(),'dataset':'a','frame_id':1,'images':{'top':'test','wrist':'test'}}
    (tmp_path/'status.json').write_text(json.dumps({'time':time.time(),'dataset':'a','phase':'preview'}))
    app=FastAPI();app.include_router(isaac_view.router)
    with TestClient(app) as client:
        for age,session,expected in [(0,'a',True),(10,'a',False),(0,'b',False)]:
            packet.update(capture_time=time.time()-age,dataset=session)
            (tmp_path/'yolo_packet.json').write_text(json.dumps(packet))
            response=client.get('/api/sim-yolo/latest')
            assert response.headers['cache-control']=='no-store'
            assert response.json()['ready'] is expected
            if not expected:assert 'images' not in response.json()
