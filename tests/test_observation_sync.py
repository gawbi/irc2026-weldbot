import pytest
from weldbot.observation_sync import alignment,vector


def frames(a=950_000_000,b=955_000_000):
    return {'top':{'timestamp_verified':True,'capture_mono_ns':a},'wrist':{'timestamp_verified':True,'capture_mono_ns':b}}


def test_pre_command_measurement_and_images_have_bounded_skew():
    r=alignment(frames(),[990_000_000,1_000_000_000],[1_001_000_000,1_003_000_000],now_ns=1_010_000_000)
    assert r['camera_pair_skew_ms']==5
    assert r['image_state_max_skew_ms']==45
    assert r['joint_read_uncertainty_ms']==5


@pytest.mark.parametrize('images,state,action',[
    (frames(700_000_000,950_000_000),[990_000_000,1_000_000_000],None),
    (frames(970_000_000,1_001_000_000),[990_000_000,1_000_000_000],None),
    (frames(),[990_000_000,1_000_000_000],[980_000_000,1_003_000_000]),
])
def test_stale_future_or_action_before_observation_rejected(images,state,action):
    with pytest.raises(ValueError):alignment(images,state,action,now_ns=1_010_000_000)


def test_incomplete_joint_vector_is_not_silently_padded():
    with pytest.raises(KeyError):vector({'shoulder_pan':0})
