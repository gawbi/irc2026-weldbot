"""Audit a slow initial-pose alignment; physical movement requires --execute.

Default only reads measured joints and checks the complete candidate path in the
nominal simulation model. Execute also requires the camera setup confirmation.
The gripper opens before arm movement, per the mock-laser operating convention.
"""
import argparse,hashlib,json,sys,time,signal
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from weldbot.policy_runtime import PolicyLimiter,policy_stop_requested
from weldbot.observation_sync import JOINTS,vector
from weldbot.sim_data import rad_from_native,collisions_with_gripper


def atomic(path,data):
 path.parent.mkdir(exist_ok=True,parents=True);tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(data));tmp.replace(path)


def main():
 ap=argparse.ArgumentParser(description=__doc__)
 ap.add_argument('--contract',type=Path,required=True);ap.add_argument('--output',type=Path,required=True)
 ap.add_argument('--execute',action='store_true');a=ap.parse_args()
 if a.output.exists():ap.error('Output already exists')
 a.output.mkdir(parents=True);started_ns=time.time_ns()
 import numpy as np
 from lerobot_robot_so102 import SO102Follower,SO102FollowerConfig
 from weldbot.hardware import _ports_by_usb_serial
 from weldbot.scene import build_model,make_workpiece,HOME_Q
 from weldbot.weld_planner import WeldPlanner
 from weldbot.training_setup import require_collection_profile
 contract=json.loads(a.contract.read_text());cal_path=ROOT/'config/arm_calibration.json';cal=json.loads(cal_path.read_text())
 if hashlib.sha256(cal_path.read_bytes()).hexdigest()!=contract['calibration_sha256']:raise ValueError('Calibration changed')
 if a.execute:require_collection_profile()
 port=_ports_by_usb_serial().get('follower')
 if not port:raise ValueError('Follower port not found')
 follower=SO102Follower(SO102FollowerConfig(port=port,id='so102_follower',disable_torque_on_disconnect=False,max_relative_target=dict(zip(JOINTS,[2,5,5,2,2,2,2]))))
 activated=False;commands=0;reason='audit_only';report={}
 def stop(*_):raise KeyboardInterrupt
 signal.signal(signal.SIGTERM,stop)
 try:
  follower.bus.connect()
  if not follower.is_calibrated:raise ValueError('Servo calibration mismatch')
  initial=vector(follower.bus.sync_read('Present_Position'));reference=contract['initial_native_state']
  planner=WeldPlanner(build_model(make_workpiece('corner3_pac',**contract['fixture_pose']),save=False),HOME_Q)
  limiter=PolicyLimiter(initial,cal,arm_speed=5);state=list(initial);path=[];hits=[]
  for index in range(1200):
   goal=list(reference) if state[-1]>=20 else [*state[:6],reference[-1]]
   target,q=limiter.limit(goal,state,.05)
   collision=collisions_with_gripper(planner,q)
   if collision:hits.append({'index':index,'contacts':collision});break
   path.append(target);state=target;limiter.accept(target)
   if max(abs(x-y) for x,y in zip(target[:6],reference[:6]))<.05 and abs(target[-1]-reference[-1])<.5:break
  report={'mode':'alignment_audit','initial':initial,'reference':reference,'arm_max_difference_deg':max(abs(x-y) for x,y in zip(initial[:6],reference[:6])),
   'nominal_model_collision_free':not hits,'collision_details':hits,'frames':len(path),'nominal_duration_s':len(path)/20,'motor_commands':0,
   'physical_scene_calibrated':False,'hardware_movement_requested':a.execute}
  atomic(a.output/'audit.json',report);atomic(a.output/'planned_native_targets.json',path)
  if not a.execute:return 0 if not hits else 2
  if hits:raise ValueError('Candidate initial-pose path collides in the nominal model')
  if policy_stop_requested(started_ns):raise ValueError('Stopped before movement')
  held=follower.bus.sync_read('Present_Position',normalize=False);follower.bus.sync_write('Goal_Position',held,normalize=False);commands+=1;follower.configure();activated=True
  limiter=PolicyLimiter(initial,cal,arm_speed=5);began=time.monotonic();previous=time.perf_counter();reason='alignment_timeout'
  with (a.output/'trace.jsonl').open('x',buffering=1) as log:
   while time.monotonic()-began<30:
    if policy_stop_requested(started_ns):reason='web_stop';break
    tick=time.perf_counter();state=vector(follower.bus.sync_read('Present_Position'))
    goal=list(reference) if state[-1]>=20 else [*state[:6],reference[-1]]
    target,q=limiter.limit(goal,state,tick-previous);previous=tick
    measured=np.asarray(rad_from_native(state,cal));proposed=np.asarray(q)
    if any(collisions_with_gripper(planner,measured+(proposed-measured)*f) for f in (0,.5,1)):raise ValueError('Measured alignment path predicts a collision')
    sent=follower.send_action(dict(zip([n+'.pos' for n in JOINTS],target)));commands+=1;limiter.accept(vector(sent))
    log.write(json.dumps({'state':state,'target':target,'time':time.time()})+'\n')
    atomic(ROOT/'outputs/policy_runtime_status.json',{'phase':'running','mode':'real_align','time':time.time(),'motor_commands':commands})
    if max(abs(x-y) for x,y in zip(state[:6],reference[:6]))<2 and abs(state[-1]-reference[-1])<5:reason='aligned';break
    time.sleep(max(0,.05-(time.perf_counter()-tick)))
 except BaseException as exc:reason=f'{type(exc).__name__}: {exc}'
 finally:
  if activated:
   try:
    held=follower.bus.sync_read('Present_Position',normalize=False);follower.bus.sync_write('Goal_Position',held,normalize=False);commands+=1
   except Exception as exc:reason+='; hold_error: '+str(exc)
  try:follower.bus.port_handler.closePort()
  except Exception:pass
  summary={**report,'stop_reason':reason,'motor_commands':commands};atomic(a.output/'summary.json',summary)
  if a.execute:atomic(ROOT/'outputs/policy_runtime_status.json',{'phase':'complete','mode':'real_align','time':time.time(),**summary})
  print(json.dumps(summary),flush=True)
 return 0 if reason=='aligned' else 2


if __name__=='__main__':raise SystemExit(main())
