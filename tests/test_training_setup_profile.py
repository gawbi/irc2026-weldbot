import json
import pytest
from weldbot import training_setup as setup


def fixture(monkeypatch,tmp_path):
    (tmp_path/'config').mkdir()
    (tmp_path/'config/camera_sources.json').write_text('{}')
    profile={'raw_resolution':[640,480],'physical_mount_and_focus_confirmed':False,
             'cameras':{r:{'device':r} for r in ('top','wrist')}}
    path=tmp_path/'config/imitation_setup.json';path.write_text(json.dumps(profile))
    monkeypatch.setattr(setup,'ROOT',tmp_path);monkeypatch.setattr(setup,'PROFILE',path)
    status={'cameras':[{'role':r,'device':r,'size':[640,480],'connected':True,'error':None,
                       'age_ms':40,'capture_fps':30,'timestamp_verified':True} for r in ('top','wrist')]}
    return path,status


def test_confirmed_profile_detects_later_camera_configuration_change(monkeypatch,tmp_path):
    path,status=fixture(monkeypatch,tmp_path)
    with pytest.raises(ValueError):setup.require_collection_profile()
    setup.confirm_cameras(status,dict.fromkeys(('top','wrist'),b'\xff\xd8reference'),True,True)
    assert setup.require_collection_profile()['physical_mount_and_focus_confirmed']
    (tmp_path/'config/camera_sources.json').write_text('{"changed":true}')
    with pytest.raises(ValueError,match='변경'):setup.require_collection_profile()


def test_unhealthy_camera_cannot_be_confirmed(monkeypatch,tmp_path):
    path,status=fixture(monkeypatch,tmp_path)
    status['cameras'][0]['error']='USB failure'
    with pytest.raises(ValueError):setup.confirm_cameras(status,{},True,True)
    assert json.loads(path.read_text())['physical_mount_and_focus_confirmed'] is False


def test_explicit_lower_capture_rate_still_requires_fresh_verified_frames(monkeypatch,tmp_path):
    path,status=fixture(monkeypatch,tmp_path)
    data=json.loads(path.read_text());data['minimum_capture_fps']=15
    data['cameras']['wrist']['resolution']=[1280,720]
    path.write_text(json.dumps(data))
    status['cameras'][0]['capture_fps']=15.8
    status['cameras'][1]['size']=[1280,720]
    status['cameras'][0]['age_ms']=201
    with pytest.raises(ValueError,match='수신 상태'):
        setup.confirm_cameras(status,{},True,True)
    status['cameras'][0]['age_ms']=60
    status['cameras'][0]['capture_fps']=14
    with pytest.raises(ValueError,match='최소 15 fps'):
        setup.confirm_cameras(status,{},True,True)
    status['cameras'][0]['capture_fps']=15.8
    result=setup.confirm_cameras(status,dict.fromkeys(('top','wrist'),b'\xff\xd8reference'),True,True)
    assert result['physical_mount_and_focus_confirmed']
