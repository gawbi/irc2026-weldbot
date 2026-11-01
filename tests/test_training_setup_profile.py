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
