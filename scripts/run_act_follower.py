"""ACT on live USB images and a measured SO-102 follower.

Default: read-only shadow inference (no Goal_Position or torque writes).
--execute additionally requires confirmed camera setup, matching motor calibration,
a close match to the recorded initial pose, bounded commands and collision gates.
"""
import argparse,base64,hashlib,json,sys,time,signal
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from weldbot.observation_sync import JOINTS,alignment,vector
from weldbot.policy_runtime import PolicyLimiter,policy_stop_requested,bounded_smoke_request
from weldbot.sim_data import collisions_with_gripper
from scripts.predict_policy import load_policy


def atomic(path,data):
 path.parent.mkdir(exist_ok=True,parents=True);tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(data));tmp.replace(path)


def main():
 ap=argparse.ArgumentParser(description=__doc__)
 ap.add_argument('--checkpoint',type=Path,required=True);ap.add_argument('--contract',type=Path,required=True)
 ap.add_argument('--output',type=Path,required=True);ap.add_argument('--seconds',type=float,default=30)
 ap.add_argument('--execute',action='store_true');ap.add_argument('--port');ap.add_argument('--server',default='http://127.0.0.1:5000')
 ap.add_argument('--motion-budget-deg',type=float,help='Optional 0..2 degree total excursion limit for a short physical smoke test; hold the gripper')
 a=ap.parse_args()
 if not 1<=a.seconds<=600:ap.error('seconds must be 1..600')
 if a.motion_budget_deg is not None and (not a.execute or not 0<a.motion_budget_deg<=2 or a.seconds>3):
  ap.error('A motion budget requires --execute, a positive budget <=2 degrees, and <=3 seconds')
 if a.output.exists():ap.error('Output exists; choose a new directory')
 from urllib.parse import urlsplit
 if urlsplit(a.server).hostname not in ('localhost','127.0.0.1'):ap.error('Run on the camera host')
 a.output.mkdir(parents=True);started_ns=time.time_ns();began=time.monotonic()
 mode='real_execute' if a.execute else 'real_shadow'
 global_status=ROOT/'outputs/policy_runtime_status.json'
 def publish(phase,**fields):
  state={'phase':phase,'mode':mode,'time':time.time(),'checkpoint':str(a.checkpoint),'motor_commands':a.execute,**fields}
  atomic(a.output/'status.json',state);atomic(global_status,state)
 publish('initializing')
 import cv2,numpy as np,torch,httpx
 from weldbot.image_preprocessing import policy_image
 from lerobot_robot_so102 import SO102Follower,SO102FollowerConfig
 from weldbot.hardware import _ports_by_usb_serial
 from weldbot.training_setup import require_collection_profile
 from weldbot.scene import make_workpiece,build_model,HOME_Q
 from weldbot.weld_planner import WeldPlanner
 torch.set_num_threads(2);cv2.setNumThreads(1)
 contract=json.loads(a.contract.read_text());cal_path=ROOT/'config/arm_calibration.json';cal=json.loads(cal_path.read_text())
 if hashlib.sha256(cal_path.read_bytes()).hexdigest()!=contract['calibration_sha256']:raise ValueError('Calibration changed since training')
 profile=require_collection_profile() if a.execute else json.loads((ROOT/'config/imitation_setup.json').read_text())
 port=a.port or _ports_by_usb_serial().get('follower')
 if not port:raise ValueError('Follower USB port not found')
 policy,pre,post=load_policy(a.checkpoint,'cuda')
 if policy_stop_requested(started_ns):raise ValueError('Stopped before hardware connection')
 limits=dict(zip(JOINTS,[2,5,5,2,2,2,2]))
 follower=SO102Follower(SO102FollowerConfig(port=port,id='so102_follower',max_relative_target=limits,disable_torque_on_disconnect=False))
 motor_commands=0;rows=0;rejected=0;consecutive=0;reason='duration_limit';after={};limiter=None;activated=False
 def stop(*_):raise KeyboardInterrupt
 signal.signal(signal.SIGTERM,stop)
 try:
  follower.bus.connect()
  if not follower.is_calibrated:raise ValueError('Follower servo calibration does not match saved calibration')
  initial=vector(follower.bus.sync_read('Present_Position'))
  reference=contract['initial_native_state'];difference=(np.array(initial)-reference).tolist()
  atomic(a.output/'initial_pose.json',{'measured':initial,'reference':reference,'difference':difference,'units':['deg']*6+['percent']})
  if a.execute:
   if max(abs(x) for x in difference[:6])>5 or abs(difference[-1])>10:
    raise ValueError('Follower is outside the recorded start pose; align it before execution. See initial_pose.json')
   # Replace old goals BEFORE enabling/configuring torque, as in teleop startup.
   held=follower.bus.sync_read('Present_Position',normalize=False)
   follower.bus.sync_write('Goal_Position',held,normalize=False);motor_commands+=1
   follower.configure();activated=True
  wp=make_workpiece('corner3_pac',**contract['fixture_pose']);planner=WeldPlanner(build_model(wp,save=False),HOME_Q)
  limiter=PolicyLimiter(initial,cal,arm_speed=1 if a.motion_budget_deg is not None else 10);last_command=time.perf_counter();active_start=time.monotonic();publish('ready',initial_pose_difference=difference)
  with (a.output/'trace.jsonl').open('x',buffering=1) as out,httpx.Client(base_url=a.server,timeout=1,trust_env=False) as client:
   while time.monotonic()-active_start<a.seconds:
    if policy_stop_requested(started_ns):reason='web_stop';break
    loop_start=time.perf_counter()
    try:
     response=client.post('/api/cameras/observation/sample',json={'after':after});response.raise_for_status();frames=response.json()['frames']
     lo=time.monotonic_ns();state=vector(follower.bus.sync_read('Present_Position'));hi=time.monotonic_ns()
     aligned=alignment(frames,[lo,hi],max_skew_ms=profile['camera_state_skew_budget_ms'],max_age_ms=profile['camera_age_budget_ms'],now_ns=time.monotonic_ns())
     obs={'observation.state':torch.tensor(state,dtype=torch.float32),'task':contract['task']}
     for role in ('top','wrist'):
      f=frames[role];image=cv2.imdecode(np.frombuffer(base64.b64decode(f['jpeg_b64']),np.uint8),cv2.IMREAD_COLOR)
      if image is None or [image.shape[1],image.shape[0]]!=profile['cameras'][role].get('resolution',profile['raw_resolution']):raise ValueError('Raw camera resolution mismatch')
      rgb=policy_image(image,profile,role)
      obs['observation.images.'+role]=torch.from_numpy(rgb.copy()).permute(2,0,1).float()/255
      after[role]=f"{f['stream_id']}:{f['frame_id']}"
     torch.cuda.synchronize();t=time.perf_counter()
     with torch.inference_mode(),torch.autocast('cuda',enabled=policy.config.use_amp):predicted=post(policy.select_action(pre(obs))).detach().cpu().numpy().reshape(-1)
     torch.cuda.synchronize();latency=(time.perf_counter()-t)*1000
     alignment(frames,[lo,hi],max_skew_ms=profile['camera_state_skew_budget_ms'],max_age_ms=profile['camera_age_budget_ms'],now_ns=time.monotonic_ns())
     request=predicted.tolist()
     if a.motion_budget_deg is not None:
      if max(abs(x-y) for x,y in zip(state[:6],initial[:6]))>a.motion_budget_deg+.5:
       reason='motion_budget_exceeded';break
      request=bounded_smoke_request(request,initial,a.motion_budget_deg)
     now=time.perf_counter();target,target_q=limiter.limit(request,state,now-last_command)
     if a.execute:
      from weldbot.sim_data import rad_from_native
      measured_q=rad_from_native(state,cal)
      if any(collisions_with_gripper(planner,np.array(measured_q)+(np.array(target_q)-measured_q)*f) for f in (0,.5,1)):
       raise ValueError('Nominal model predicts a collision; refusing physical target')
      if policy_stop_requested(started_ns):reason='web_stop';break
      sent=follower.send_action(dict(zip([n+'.pos' for n in JOINTS],target)));motor_commands+=1;limiter.accept(vector(sent));last_command=now
     else:limiter.accept(state);last_command=now
     row={'mode':mode,'state':state,'prediction':predicted.tolist(),'guarded_target':target,'inference_ms':latency,'state_read_ns':[lo,hi],'camera_ids':after,'alignment':aligned,'motor_commands':motor_commands}
     out.write(json.dumps(row)+'\n');rows+=1;consecutive=0;publish('running',frames=rows,rejected=rejected)
    except (ValueError,KeyError,httpx.HTTPError) as exc:
     rejected+=1;consecutive+=1;policy.reset();pre.reset();post.reset();last_command=time.perf_counter()
     out.write(json.dumps({'rejected':str(exc),'mode':mode})+'\n');publish('running',frames=rows,rejected=rejected,last_rejection=str(exc))
     if a.execute and consecutive>=5:reason='repeated_rejection';break
    time.sleep(max(0,.05-(time.perf_counter()-loop_start)))
 except BaseException as exc:reason=f'{type(exc).__name__}: {exc}'
 finally:
  if activated:
   try:
    held=follower.bus.sync_read('Present_Position',normalize=False);follower.bus.sync_write('Goal_Position',held,normalize=False);motor_commands+=1
   except Exception as exc:reason+='; hold_error: '+str(exc)
  # Close only the host port. Read-only mode must never toggle torque.
  try:follower.bus.port_handler.closePort()
  except Exception:pass
  summary={'mode':mode,'fresh_outputs':rows,'rejected':rejected,'motor_commands':motor_commands,'stop_reason':reason,'elapsed_s':time.monotonic()-began,'task_success_evaluated':False,'physical_scene_calibrated':False,'motion_budget_deg':a.motion_budget_deg}
  atomic(a.output/'summary.json',summary);publish('complete',**summary);print(json.dumps(summary),flush=True)
 return 0 if rows>0 and reason in ('duration_limit','web_stop') else 2


if __name__=='__main__':raise SystemExit(main())
