"""Shared native-unit ACT command limits and causal simulator IPC checks."""
import math
from pathlib import Path
from .observation_sync import JOINTS
from .sim_data import native_from_rad,rad_from_native
from .teleop_setup import CommandSlew

ROOT=Path(__file__).resolve().parents[1]
STOP_FILE=ROOT/'outputs/policy.stop'


def bounded_smoke_request(predicted,initial,budget):
    """Constrain a policy output around the test start without hiding invalid data."""
    if (not 0<budget<=2 or len(predicted)!=7 or len(initial)!=7 or
        not all(math.isfinite(float(v)) for v in [*predicted,*initial])):
        raise ValueError('Invalid bounded ACT request')
    return [max(start-budget,min(start+budget,value)) for start,value in zip(initial[:6],predicted[:6])]+[initial[-1]]


def request_policy_stop():
    import json,time
    STOP_FILE.parent.mkdir(exist_ok=True,parents=True);STOP_FILE.write_text(str(time.time_ns()))
    try:
        state=json.loads((ROOT/'outputs/sim_collection/status.json').read_text())
        path=Path(state['policy_session']).resolve()
        if state.get('policy_active') and (ROOT/'outputs').resolve() in path.parents:
            (path/'stop').write_text('web_stop')
    except (OSError,KeyError,ValueError,TypeError):pass


def policy_stop_requested(started_ns):
    try:return STOP_FILE.stat().st_mtime_ns>=started_ns
    except FileNotFoundError:return False


def command_for_frame(message,observation,max_age_s=2,now=None):
    import time
    now=time.time() if now is None else now
    if (message.get('source_dataset')!=observation.get('dataset') or
        message.get('source_frame_id')!=observation.get('frame_id')):
        raise ValueError('Policy action does not match the current observation')
    age=now-float(observation['capture_time'])
    if not math.isfinite(age) or not 0<=age<=max_age_s:raise ValueError('Expired policy observation')
    q=message.get('target_q_rad')
    if not isinstance(q,list) or len(q)!=7 or not all(math.isfinite(v) for v in q):
        raise ValueError('Invalid seven-joint policy command')
    return q


class PolicyLimiter:
    """Use saved degree/percent units and the existing tested teleop slew limiter.

    Slew follows the actual sent command, so gravity error cannot accumulate a
    hidden target. Calibration and current-position bounds apply independently.
    """
    def __init__(self,initial,calibration,fps=20,arm_speed=10,gripper_speed=40):
        self.calibration=calibration
        self.keys=[name+'.pos' for name in JOINTS]
        self.slew=CommandSlew(dict(zip(self.keys,initial)),arm_speed,gripper_speed,2/fps)
        self.caps=[2,5,5,2,2,2,2]

    def limit(self,predicted,measured,dt):
        if len(predicted)!=7 or len(measured)!=7 or not all(math.isfinite(float(x)) for x in [*predicted,*measured]):
            raise ValueError('Invalid model or measured state')
        if any(abs(float(a)-float(b))>180 for a,b in zip(predicted[:6],measured[:6])):
            raise ValueError('Policy requested an angular seam jump')
        bounded=[]
        for i,(x,c) in enumerate(zip(predicted,self.calibration['joints'])):
            lo,hi=(0,100) if i==6 else (-(c['max_tick']-c['min_tick'])*180/4095,(c['max_tick']-c['min_tick'])*180/4095)
            bounded.append(max(lo,min(hi,float(x))))
        limited=self.slew.limit(dict(zip(self.keys,bounded)),dt)
        result=[max(measured[i]-self.caps[i],min(measured[i]+self.caps[i],limited[n])) for i,n in enumerate(self.keys)]
        q=rad_from_native(result,self.calibration)
        native_from_rad(q,self.calibration)  # refuse nonphysical calibration targets
        return result,q

    def accept(self,sent):
        self.slew.accept(dict(zip(self.keys,sent)))
