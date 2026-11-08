import json
from pathlib import Path
import numpy as np
import pytest
from weldbot.policy_runtime import PolicyLimiter,command_for_frame
from weldbot.sim_data import native_from_rad


def calibration():return json.loads((Path(__file__).resolve().parents[1]/'config/arm_calibration.json').read_text())


def test_command_must_match_the_exact_frozen_observation():
    observation={'dataset':'run-a','frame_id':7,'capture_time':100}
    message={'source_dataset':'run-a','source_frame_id':7,'target_q_rad':[0.]*7}
    assert command_for_frame(message,observation,now=100.1)==[0.]*7
    for changed in ({'source_dataset':'other'},{'source_frame_id':6},{'target_q_rad':[float('nan')]*7}):
        with pytest.raises(ValueError):command_for_frame({**message,**changed},observation,now=100.1)
    for now in (99,103):
        with pytest.raises(ValueError):command_for_frame(message,observation,now=now)


def test_policy_limits_rate_and_measured_error_without_accumulating_hidden_goals():
    cal=calibration();initial=[0.]*6+[30.];limiter=PolicyLimiter(initial,cal)
    target,q=limiter.limit([90.]*6+[0.],initial,.05)
    assert np.allclose(target[:6],.5) and target[-1]==pytest.approx(28)
    assert np.allclose(native_from_rad(q,cal),target,atol=1e-5)
    for _ in range(100):
        limiter.accept(target);target,_=limiter.limit([90.]*6+[0.],initial,.05)
    assert np.allclose(target[:6],[2,5,5,2,2,2])
    assert target[-1]==pytest.approx(28)
    limiter.accept(target)
    hold,_=limiter.limit(initial,initial,.05)
    assert np.allclose(np.array(target[:6])-hold[:6],.5)


def test_policy_rejects_nonfinite_targets_and_wraparound_jump():
    limiter=PolicyLimiter([0.]*6+[30.],calibration())
    with pytest.raises(ValueError):limiter.limit([float('inf')]*7,[0.]*6+[30.],.05)
    with pytest.raises(ValueError,match='seam jump'):limiter.limit([0.]*5+[181.,30.],[0.]*6+[30.],.05)


def test_bounded_smoke_constrains_total_motion_and_holds_gripper():
    from weldbot.policy_runtime import bounded_smoke_request
    initial=[1,2,3,4,5,6,7]
    assert bounded_smoke_request([100,-100,3,4,5,6,100],initial,1)==[2,1,3,4,5,6,7]
    with pytest.raises(ValueError):bounded_smoke_request([float('nan')]*7,initial,1)
    with pytest.raises(ValueError):bounded_smoke_request([float('inf')]*7,initial,1)
    with pytest.raises(ValueError):bounded_smoke_request(initial,initial,3)
