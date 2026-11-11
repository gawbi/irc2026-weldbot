"""The CAD tool must share one TCP and lever pivot in every renderer."""
import numpy as np
import mujoco
from weldbot.scene import build_model, ALL_JOINTS
from weldbot.laser_tool import assembly


def test_new_tool_tcp_and_relocated_lever():
    cfg=assembly()
    assert cfg and cfg['fit_coupon_excluded']
    m=build_model(save=False)
    d=mujoco.MjData(m)
    for q in ([0,0,.8,-1,0,0,0],[.2,.1,.6,-.7,.3,-.2,.3]):
        for name,value in zip(ALL_JOINTS,q):d.qpos[m.jnt_qposadr[m.joint(name).id]]=value
        mujoco.mj_forward(m,d)
        grip=d.body('gripper_link');rot=grip.xmat.reshape(3,3)
        np.testing.assert_allclose(d.site('torch_tip').xpos,grip.xpos+rot@cfg['laser_front_link_m'],atol=1e-6)
        np.testing.assert_allclose(d.site('torch_tip').xmat.reshape(3,3)[:,0],rot@cfg['laser_direction_link'],atol=1e-6)
        np.testing.assert_allclose(d.body('jaw_link').xpos,grip.xpos+rot@cfg['jaw_pos'],atol=1e-6)
    assert m.njnt==7
    assert m.geom('laser_pointer_body').size[0]==.0065
    assert not any((m.mesh(i).name or '').startswith('moving_jaw') for i in range(m.nmesh))


def test_old_tool_plan_is_rejected_and_matching_plan_is_allowed():
    import pytest
    from weldbot.laser_tool import validate_plan_tool,assembly_id
    with pytest.raises(ValueError,match='geometry differs'):validate_plan_tool({})
    with pytest.raises(ValueError):validate_plan_tool({'tool_assembly_id':'stale'})
    validate_plan_tool({'tool_assembly_id':assembly_id()})
