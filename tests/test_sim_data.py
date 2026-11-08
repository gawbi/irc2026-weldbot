import json
from pathlib import Path
import numpy as np
import pytest
from weldbot.sim_data import JOINTS,native_from_rad,rad_from_native,laser_gripper_trajectory,validate_capture
from weldbot.hardware import JointCalib,lerobot_pos_to_rad


def calibration():
    return json.loads((Path(__file__).resolve().parents[1]/'config/arm_calibration.json').read_text())


def test_simulation_uses_the_same_calibrated_units_as_physical_demonstrations():
    c=calibration();joints=[JointCalib(**j) for j in c['joints']]
    for value in (10,50,90):
        state=dict.fromkeys(JOINTS,0.0);state['gripper']=value
        q=lerobot_pos_to_rad(state,joints)
        assert np.allclose(native_from_rad(q,c),list(state.values()),atol=1e-6)
        assert np.allclose(rad_from_native(list(state.values()),c),q,atol=1e-6)


def test_laser_demonstration_closes_before_welding_and_reopens_before_travel():
    from types import SimpleNamespace
    c=calibration();laser=json.loads((Path(__file__).resolve().parents[1]/'config/laser_pointer.json').read_text())
    arm=np.array(rad_from_native([0]*6+[30],c))[:6];moved=arm.copy();moved[0]+=.03
    plan=SimpleNamespace(q=np.array([arm,moved,moved,arm,arm]),
        phase=['move','arc_start','weld','retract','return'],seam_idx=[-1,0,0,0,-1],arc=[False,True,True,False,False])
    q,phase,seams,arc,t=laser_gripper_trajectory(plan,c,laser)
    native=np.array([native_from_rad(row,c) for row in q])
    assert np.allclose(native[arc,-1],laser['gripper_closed_percent'])
    travel=(~arc)&(~np.isin(phase,['laser_close','laser_open']))
    assert np.allclose(native[travel,-1],laser['gripper_open_percent'])
    assert native[0,-1]==pytest.approx(30) and native[-1,-1]==pytest.approx(30)
    assert np.max(np.abs(np.diff(native[:,:6],axis=0)))<=.50001
    assert np.max(np.abs(np.diff(native[:,-1])))<=laser['gripper_speed_percent_s']/20+.00001


def test_simulation_does_not_silently_clip_unreachable_physical_targets():
    c=calibration();q=lerobot_pos_to_rad(dict.fromkeys(JOINTS,0),[JointCalib(**j) for j in c['joints']])
    q[0]=3.0
    with pytest.raises(ValueError,match='physical range'):native_from_rad(q,c)


def test_synchronized_capture_rejects_old_or_empty_sensor_images():
    image=np.zeros((480,640,3),np.uint8);image[:240]=180
    pair={'top':image,'wrist':image}
    validate_capture([0]*7,[0]*7,pair,.05,dict.fromkeys(pair,.05),previous_time=0)
    with pytest.raises(ValueError,match='time mismatch'):
        validate_capture([0]*7,[0]*7,pair,.05,{'top':0,'wrist':.05})
    with pytest.raises(ValueError,match='not increasing'):
        validate_capture([0]*7,[0]*7,pair,.05,dict.fromkeys(pair,.05),previous_time=.05)
    with pytest.raises(ValueError,match='nearly uniform'):
        validate_capture([0]*7,[0]*7,{r:np.zeros_like(image) for r in pair},.05,dict.fromkeys(pair,.05))


def test_lower_preview_resolution_requires_explicit_opt_in():
    image=np.zeros((360,480,3),np.uint8);image[:180]=180
    pair={'top':image,'wrist':image}
    with pytest.raises(ValueError,match='invalid RGB'):
        validate_capture([0]*7,[0]*7,pair,0,dict.fromkeys(pair,0))
    validate_capture([0]*7,[0]*7,pair,0,dict.fromkeys(pair,0),resolution=(480,360))
