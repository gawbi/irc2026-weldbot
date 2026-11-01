import base64
import json
import time
import cv2
import numpy as np
import pytest
from weldbot.raw_demonstrations import RawEpisode
from weldbot.observation_sync import JOINTS
from weldbot import training_setup
from scripts.export_teleop_lerobot import resample


def example():
    now=time.monotonic_ns()
    ok,jpg=cv2.imencode('.jpg',np.zeros((12,16,3),np.uint8));assert ok
    profile={'raw_resolution':[16,12],'camera_age_budget_ms':200,'camera_state_skew_budget_ms':80}
    frame={'timestamp_verified':True,'capture_mono_ns':now-50_000_000,'stream_id':'test','frame_id':1,'jpeg_b64':base64.b64encode(jpg).decode()}
    sample={'frames':{'top':dict(frame),'wrist':dict(frame)}}
    trace={'mode':'teleop','trace_schema':2,'ramp_active':False,'state_read_ns':[now-10_000_000,now-9_000_000],
           'command_ns':[now-8_000_000,now-7_000_000],'state_before':dict.fromkeys(JOINTS,1),
           'sent':{j+'.pos':2 for j in JOINTS},'requested':dict.fromkeys(JOINTS,999)}
    return profile,sample,trace


def test_recorder_labels_actual_sent_action_and_exact_camera_image(tmp_path):
    p,s,t=example();episode=RawEpisode(tmp_path/'episode',p,'fixture only')
    assert episode.append(t,s)
    assert not episode.append(t,s)
    episode.close()
    row=json.loads((episode.path/'frames.jsonl').read_text())
    assert row['state']==[1]*7 and row['action']==[2]*7
    assert (episode.path/row['images']['top']).read_bytes()==base64.b64decode(s['frames']['top']['jpeg_b64'])
    assert json.loads((episode.path/'manifest.json').read_text())['training_approved'] is False


def test_read_only_and_startup_ramp_cannot_be_demonstrations(tmp_path):
    p,s,t=example();episode=RawEpisode(tmp_path/'episode',p,'fixture only')
    t['mode']='read_only';assert not episode.append(t,s)
    t.update(mode='teleop',ramp_active=True);assert not episode.append(t,s)
    episode.close();assert episode.count==0


def test_resampling_preserves_elapsed_time_and_rejects_gaps():
    rows=[{'state_read_ns':[1_000_000_000+i*33_333_333]*2} for i in range(31)]
    indices,lag=resample(rows,fps=20)
    assert len(indices)==20 and max(lag)<34
    rows[20]['state_read_ns']=[rows[19]['state_read_ns'][0]+200_000_000]*2
    with pytest.raises(ValueError):resample(rows)


def test_physical_confirmation_is_required():
    with pytest.raises(ValueError):training_setup.confirm_cameras({}, {},False,True)
