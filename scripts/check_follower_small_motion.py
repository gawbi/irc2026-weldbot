"""Audit, or explicitly execute, a 2-degree out-and-back base joint check.

Default reads only. Only shoulder_pan torque/goal may be written in execute
mode. Other torque states remain unchanged, and the original base torque state
is restored. No ACT policy, teleoperation or camera setup is involved.
"""
import argparse,json,sys,time,signal
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))

def main():
 ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--output',type=Path,required=True);ap.add_argument('--execute',action='store_true');a=ap.parse_args()
 if a.output.exists():ap.error('Choose a new output directory')
 a.output.mkdir(parents=True);started_ns=time.time_ns()
 import numpy as np
 from lerobot_robot_so102 import SO102Follower,SO102FollowerConfig
 from weldbot.hardware import _ports_by_usb_serial
 from weldbot.observation_sync import JOINTS,vector
 from weldbot.policy_runtime import policy_stop_requested
 from weldbot.sim_data import rad_from_native,collisions_with_gripper
 from weldbot.scene import make_workpiece,build_model,HOME_Q
 from weldbot.weld_planner import WeldPlanner
 port=_ports_by_usb_serial().get('follower')
 if not port:raise ValueError('Follower not connected')
 follower=SO102Follower(SO102FollowerConfig(port=port,id='so102_follower',disable_torque_on_disconnect=False))
 bus=follower.bus;name='shoulder_pan';writes=0;activated=False;initial_torque=None;report={};reason='audit_only';observed=[]
 cal=json.loads((ROOT/'config/arm_calibration.json').read_text())
 if not all(j['zero_verified'] for j in cal['joints']):raise ValueError('Saved joint zero is unverified')
 planner=WeldPlanner(build_model(make_workpiece('corner3_pac'),save=False),HOME_Q)
 def publish(phase,**fields):
  obj={'phase':phase,'mode':'real_jog','time':time.time(),'motor_commands':writes,**fields};p=ROOT/'outputs/policy_runtime_status.json';tmp=p.with_suffix('.tmp');tmp.write_text(json.dumps(obj));tmp.replace(p)
 def interrupted(*_):raise KeyboardInterrupt
 signal.signal(signal.SIGTERM,interrupted)
 try:
  bus.connect()
  if not follower.is_calibrated:raise ValueError('Servo calibration mismatch')
  initial=vector(bus.sync_read('Present_Position'));initial_torque=bus.sync_read('Torque_Enable',normalize=False)[name]
  mode=bus.read('Operating_Mode',name,normalize=False)
  if mode!=0:raise ValueError('Base motor is not in position mode')
  collisions=[]
  for offset in np.linspace(0,2,41):
   state=list(initial);state[0]+=float(offset);contacts=collisions_with_gripper(planner,rad_from_native(state,cal))
   if contacts:collisions.append({'offset_deg':float(offset),'contacts':contacts})
  report={'initial':initial,'joint':name,'outward_delta_deg':2,'speed_deg_s':2,'original_base_torque':initial_torque,'nominal_collision_free':not collisions,'collisions':collisions,'execute_requested':a.execute,'physical_scene_calibrated':False}
  (a.output/'audit.json').write_text(json.dumps(report,indent=2))
  if collisions:raise ValueError('Nominal small-motion path collides')
  if not a.execute:return 0
  if policy_stop_requested(started_ns):raise ValueError('Stopped before movement')
  raw=bus.sync_read('Present_Position',normalize=False)[name]
  bus.write('Goal_Position',name,raw,normalize=False);writes+=1
  if not initial_torque:bus.write('Torque_Enable',name,1,normalize=False);writes+=1
  activated=True;command=initial[0];previous=time.monotonic();began=previous;phase='outward';reason='timeout';settling_since=None
  with (a.output/'trace.jsonl').open('x',buffering=1) as log:
   while time.monotonic()-began<10:
    tick=time.monotonic()
    if policy_stop_requested(started_ns):reason='web_stop';break
    state=vector(bus.sync_read('Present_Position'));observed.append(state[0]-initial[0])
    if abs(state[0]-initial[0])>2.5 or max(abs(x-y) for x,y in zip(state[1:],initial[1:]))>3:
     raise ValueError('Measured motion exceeded the bounded test envelope')
    goal=initial[0]+(2 if phase=='outward' else 0);dt=min(.1,tick-previous);previous=tick
    command+=max(-2*dt,min(2*dt,goal-command))
    if abs(command-state[0])>2:raise ValueError('Base failed to track the small target')
    candidate=list(state);candidate[0]=command
    if collisions_with_gripper(planner,rad_from_native(candidate,cal)):raise ValueError('Measured candidate predicts collision')
    if policy_stop_requested(started_ns):reason='web_stop';break
    bus.write('Goal_Position',name,command);writes+=1
    log.write(json.dumps({'elapsed_s':tick-began,'phase':phase,'state':state,'target':command})+'\n');publish('running',joint=name,delta_deg=state[0]-initial[0])
    if abs(goal-command)<.01:
     if settling_since is None:settling_since=tick
     # Return even when static friction leaves a small outward tracking error.
     # Waiting indefinitely for a sub-degree match can prevent the return leg.
     if tick-settling_since>=1:
      if phase=='outward':phase='return';settling_since=None
      else:reason='returned' if abs(state[0]-goal)<=.6 else 'return_tracking_error';break
    time.sleep(max(0,.05-(time.monotonic()-tick)))
 except BaseException as exc:reason=f'{type(exc).__name__}: {exc}'
 finally:
  if activated:
   try:
    raw=bus.sync_read('Present_Position',normalize=False)[name];bus.write('Goal_Position',name,raw,normalize=False);writes+=1
   except Exception as exc:reason+='; hold_error: '+str(exc)
   try:
    if not initial_torque:bus.write('Torque_Enable',name,0,normalize=False);writes+=1
   except Exception as exc:reason+='; torque_restore_error: '+str(exc)
  try:bus.port_handler.closePort()
  except Exception:pass
  result={**report,'stop_reason':reason,'motor_register_writes':writes,'measured_delta_deg_min':min(observed) if observed else None,'measured_delta_deg_max':max(observed) if observed else None}
  (a.output/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
  if a.execute:publish('complete',**result)
 return 0 if reason=='returned' else 2

if __name__=='__main__':raise SystemExit(main())
