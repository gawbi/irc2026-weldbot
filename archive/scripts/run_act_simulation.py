"""Causal closed-loop ACT test using native Isaac RGB + measured PhysX joints.

Launch this worker first, wait for status=ready, then launch the native preview
with --policy-session matching --output and --preview-fps 20. No hardware imports.
"""
import argparse,base64,json,os,sys,time,signal
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from weldbot.policy_runtime import PolicyLimiter
from weldbot.sim_data import native_from_rad,rad_from_native,collisions_with_gripper,JOINTS
from scripts.predict_policy import load_policy


def atomic(path,data):
 tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(data));tmp.replace(path)


def main():
 ap=argparse.ArgumentParser(description=__doc__)
 ap.add_argument('--checkpoint',type=Path,required=True);ap.add_argument('--output',type=Path,required=True)
 ap.add_argument('--contract',type=Path,required=True)
 ap.add_argument('--frames',type=int,default=1130);ap.add_argument('--device',choices=['cuda','cpu'],default='cuda')
 ap.add_argument('--record-observations',action='store_true',help='Save the exact raw RGB observations, including the terminal failure frame')
 a=ap.parse_args();a.output=a.output.resolve();a.output.mkdir(exist_ok=True,parents=True)
 if (a.output/'summary.json').exists():ap.error('Output already contains a completed run')
 if not 1<=a.frames<=5000:ap.error('frames must be 1..5000')
 import cv2,numpy as np,torch
 from weldbot.scene import make_workpiece,build_model,HOME_Q
 from weldbot.weld_planner import WeldPlanner
 torch.set_num_threads(2);cv2.setNumThreads(1)
 cfg=json.loads((a.checkpoint/'config.json').read_text())
 if cfg['type']!='act':ap.error('ACT checkpoint required')
 cal=json.loads((ROOT/'config/arm_calibration.json').read_text());contract=json.loads(a.contract.read_text())
 policy,pre,post=load_policy(a.checkpoint,a.device)
 wp=make_workpiece('corner3_pac',**contract['fixture_pose']);model=build_model(wp,save=False);planner=WeldPlanner(model,HOME_Q)
 atomic(a.output/'initial_state.json',contract['initial_native_state'])
 atomic(a.output/'status.json',{'phase':'ready','checkpoint':str(a.checkpoint),'motor_commands':False})
 def stop(*_):raise KeyboardInterrupt
 signal.signal(signal.SIGTERM,stop)
 limiter=None;previous=None;dataset=None;rows=[];reason='frame_limit';start=time.monotonic()
 coverage={s.id:set() for s in wp.seams}
 try:
  with (a.output/'trace.jsonl').open('a',buffering=1) as log:
   while len(rows)<a.frames:
    if time.monotonic()-start>1800:raise TimeoutError('Simulator input timeout')
    try:p=json.loads((ROOT/'outputs/sim_collection/camera_packet.json').read_text())
    except (OSError,ValueError):time.sleep(.01);continue
    if (a.output/'stop').exists():reason='web_stop';break
    if not p.get('native_state'):time.sleep(.01);continue
    monitor=json.loads((ROOT/'outputs/sim_collection/status.json').read_text())
    if monitor.get('policy_session')==str(a.output) and monitor.get('phase')=='failed':raise RuntimeError(monitor.get('detail'))
    if (not monitor.get('policy_active') or str(a.output)!=str(monitor.get('policy_session')) or
        p.get('dataset')!=monitor.get('dataset') or p.get('frame_id')!=monitor.get('preview_frame')):time.sleep(.01);continue
    key=(p['dataset'],p['frame_id'])
    if key==previous:time.sleep(.005);continue
    if not 0<=time.time()-p['capture_time']<5:time.sleep(.01);continue
    if dataset is not None and p['dataset']!=dataset:raise ValueError('Simulator session changed')
    dataset=p['dataset'];previous=key;state=p['native_state'];q=np.asarray(p['q_rad'])
    if a.record_observations:
     paths={}
     for role in ('top','wrist'):
      folder=a.output/'observations'/role;folder.mkdir(parents=True,exist_ok=True)
      path=folder/f'{p["frame_id"]:06d}.jpg';path.write_bytes(base64.b64decode(p['images'][role]));paths[role]=str(path.relative_to(a.output))
     with (a.output/'observations.jsonl').open('a') as recorded:
      recorded.write(json.dumps({'frame_id':p['frame_id'],'sim_time_s':p['sim_time_s'],
       'capture_time':p['capture_time'],'state':state,'laser':p.get('laser',{}),'images':paths})+'\n')
    measured_contacts=collisions_with_gripper(planner,q)
    if measured_contacts:
     atomic(a.output/'measured_collision.json',{'source_frame_id':p['frame_id'],
      'native_state':state,'q_rad':q.tolist(),'contacts':measured_contacts,'physical_motor_commands':False})
     reason='measured_collision';break
    if limiter is None:limiter=PolicyLimiter(state,cal)
    obs={'observation.state':torch.tensor(state,dtype=torch.float32),'task':contract['task']}
    for role in ('top','wrist'):
     image=cv2.imdecode(np.frombuffer(base64.b64decode(p['images'][role]),np.uint8),cv2.IMREAD_COLOR)
     if image is None:raise ValueError('Invalid camera image')
     rgb=cv2.cvtColor(cv2.resize(image,(320,240),interpolation=cv2.INTER_AREA),cv2.COLOR_BGR2RGB)
     obs['observation.images.'+role]=torch.from_numpy(rgb.copy()).permute(2,0,1).float()/255
    if a.device=='cuda':torch.cuda.synchronize()
    began=time.perf_counter()
    with torch.inference_mode(),torch.autocast(device_type=a.device,enabled=policy.config.use_amp):predicted=post(policy.select_action(pre(obs))).detach().cpu().numpy().reshape(-1)
    if a.device=='cuda':torch.cuda.synchronize()
    latency=(time.perf_counter()-began)*1000
    target,target_q=limiter.limit(predicted.tolist(),state,1/20)
    collision_checks=[{'fraction':fraction,'contacts':collisions_with_gripper(planner,q+(np.asarray(target_q)-q)*fraction)} for fraction in (.5,1.)]
    if any(check['contacts'] for check in collision_checks):
     atomic(a.output/'rejected_command.json',{'source_frame_id':p['frame_id'],'state':state,
      'prediction':predicted.tolist(),'guarded_target':target,'target_q_rad':list(target_q),
      'collision_checks':collision_checks,'physical_motor_commands':False})
     reason='predicted_collision';break
    limiter.accept(target)
    command={'source_dataset':p['dataset'],'source_frame_id':p['frame_id'],'target_q_rad':list(target_q),'checkpoint':str(a.checkpoint)}
    atomic(a.output/'action.json',command)
    laser=p.get('laser',{})
    if laser.get('on') and laser.get('hit'):
     point=np.asarray(laser['hit_position_m'])
     for seam in wp.seams:
      begin,end=np.asarray(seam.points);axis=end-begin;t=float((point-begin)@axis/(axis@axis));distance=float(np.linalg.norm(point-(begin+np.clip(t,0,1)*axis)))
      if distance<=.002 and 0<=t<=1:coverage[seam.id].add(min(99,int(t*100)))
    row={'frame':len(rows),'source_frame_id':p['frame_id'],'state':state,'prediction':predicted.tolist(),'sent':target,'q_rad':q.tolist(),'inference_ms':latency,'laser':laser,'sim_time_s':p['sim_time_s']}
    log.write(json.dumps(row)+'\n');rows.append(row)
    status={'phase':'running','mode':'simulation','time':time.time(),'frames':len(rows),'coverage_percent':{k:len(v) for k,v in coverage.items()},'motor_commands':False}
    atomic(a.output/'status.json',status);atomic(ROOT/'outputs/policy_runtime_status.json',status)
   if rows and reason=='frame_limit' and len(rows)>=a.frames:
    deadline=time.monotonic()+5
    while time.monotonic()<deadline:
     monitor=json.loads((ROOT/'outputs/sim_collection/status.json').read_text())
     if monitor.get('policy_last_applied_frame_id',0)>=rows[-1]['source_frame_id']:break
     if monitor.get('phase')=='failed':raise RuntimeError(monitor.get('detail'))
     time.sleep(.01)
    else:raise TimeoutError('Final policy command acknowledgement missing')
 except BaseException as exc:
  reason=f'{type(exc).__name__}: {exc}'
 finally:
  (a.output/'stop').write_text(reason)
  summary={'mode':'native_isaac_closed_loop','frames':len(rows),'stop_reason':reason,'physical_motor_commands':False,
   'coverage_percent':{k:len(v) for k,v in coverage.items()},'inference_ms_median':float(np.median([r['inference_ms'] for r in rows])) if rows else None,
   'all_outputs_finite':all(np.isfinite(r['prediction']).all() for r in rows),'success_validated':False,'checkpoint':str(a.checkpoint)}
  atomic(a.output/'summary.json',summary);atomic(a.output/'status.json',{'phase':'complete',**summary});print(json.dumps(summary),flush=True)
  atomic(ROOT/'outputs/policy_runtime_status.json',{'phase':'complete','time':time.time(),**summary,'mode':'simulation'})
 return 0 if rows and reason=='frame_limit' else 2


if __name__=='__main__':raise SystemExit(main())
