"""An extra preview camera must not silently replace a policy camera."""
import inspect
from weldbot.live_cameras import camera_roles,model_input


def test_extra_front_role_does_not_replace_missing_top_or_change_policy_pair():
    config={'top':{'device':'missing-top'},'wrist':{'device':'wrist-usb'},'front':{'device':'logitech-c270'}}
    assert camera_roles(config)==('top','wrist','front')
    assert inspect.signature(model_input).parameters['roles'].default==('top','wrist')
    assert camera_roles({'top':{},'wrist':{}})==('top','wrist')
