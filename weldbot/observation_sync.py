"""Audit host-time alignment of raw images, measured joints, and applied targets.

Serial measurement time is an interval, not a hardware exposure timestamp.
Joint/action vectors use native SO-102 degrees, except gripper percentage.
"""
import math

JOINTS=['shoulder_pan','shoulder_lift','elbow_flex','wrist_flex','wrist_yaw','wrist_roll','gripper']


def vector(values):
    out=[float(values[name] if name in values else values[name+'.pos']) for name in JOINTS]
    if not all(math.isfinite(v) for v in out):
        raise ValueError('Non-finite joint value')
    return out


def alignment(cameras, state_interval, action_interval=None, max_skew_ms=80, max_age_ms=200, now_ns=None):
    """Validate timestamps for an observation and the command sent after that state.

    This checks time consistency; it does not certify clock synchronization at
    the sensor hardware or verify the correctness of the motor calibration.
    """
    lo,hi=state_interval
    if not 0 < lo <= hi:
        raise ValueError('Invalid joint-read interval')
    mid=(lo+hi)//2
    stamps=[];ages=[];state_skew=[]
    for role in ('top','wrist'):
        c=cameras[role]
        if not c.get('timestamp_verified') or not c.get('capture_mono_ns'):
            raise ValueError(f'{role}: capture timestamp unverified')
        stamp=int(c['capture_mono_ns']);stamps.append(stamp)
        age=((now_ns if now_ns is not None else hi)-stamp)/1e6;ages.append(age)
        state_skew.append(abs(mid-stamp)/1e6)
        if age < 0 or age>max_age_ms:
            raise ValueError(f'{role}: stale/future frame {age:.1f}ms')
        if stamp>hi:
            raise ValueError(f'{role}: future image would leak past the state observation')
    pair_skew=(max(stamps)-min(stamps))/1e6
    if pair_skew>max_skew_ms or max(state_skew)>max_skew_ms:
        raise ValueError('Image/joint timing skew exceeds budget')
    if action_interval is not None:
        if not hi <= action_interval[0] <= action_interval[1]:
            raise ValueError('Action was sent before state observation completed')
    return {'camera_pair_skew_ms':pair_skew,'image_state_max_skew_ms':max(state_skew),
            'joint_read_uncertainty_ms':(hi-lo)/2e6,'image_age_max_ms':max(ages),
            'state_mono_ns_estimate':mid,'action_after_state':action_interval is not None}
