"""Launch only the fixed local ACT checkpoint in native Isaac from the web UI.

Runs as a user systemd unit. No hardware modules or real control entrypoints.
"""
import json,subprocess,time,uuid,fcntl
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]

def command(args):subprocess.run(args,cwd=ROOT,check=True)
def stop_preview():
 subprocess.run(['systemctl','--user','stop','--no-block','wang-isaac'],cwd=ROOT)
 deadline=time.monotonic()+12
 while time.monotonic()<deadline:
  state=subprocess.run(['systemctl','--user','show','wang-isaac','--property=ActiveState','--value'],capture_output=True,text=True).stdout.strip()
  if state not in ('active','activating','deactivating'):return
  time.sleep(.2)
 subprocess.run(['systemctl','--user','kill','--signal=SIGKILL','wang-isaac'],cwd=ROOT)
 time.sleep(1)
def main():
 if (ROOT/'config/laser_tool_assembly.json').exists() and json.loads((ROOT/'config/laser_tool_assembly.json').read_text()).get('enabled'):
  raise RuntimeError('Tool assembly changed: the existing ACT checkpoint has not been validated for the new TCP')
 lock=(ROOT/'outputs/act_simulation_launch.lock').open('w');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 run=Path(json.loads((ROOT/'outputs/act_xyz30_job.json').read_text())['run']).resolve()
 if (ROOT/'outputs').resolve() not in run.parents:raise ValueError('Invalid run')
 session=run/('sim_web_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6]);started_ns=time.time_ns()
 checkpoint=run/'training/checkpoints/last/pretrained_model';contract=run/'deployment_contract.json'
 if not (checkpoint/'model.safetensors').is_file() or not contract.is_file():raise ValueError('Missing model')
 status=ROOT/'outputs/policy_runtime_status.json'
 def publish(phase,**extra):
  data={'phase':phase,'mode':'simulation','time':time.time(),'session':str(session),'motor_commands':False,**extra};tmp=status.with_suffix('.launch.tmp');tmp.write_text(json.dumps(data));tmp.replace(status)
 def stopped():
  try:return (ROOT/'outputs/policy.stop').stat().st_mtime_ns>=started_ns
  except FileNotFoundError:return False
 try:
  publish('initializing')
  stop_preview()
  if subprocess.run(['systemctl','--user','is-active','--quiet','wang-isaac']).returncode==0:
   raise RuntimeError('Existing Isaac process did not stop')
  command(['systemd-run','--user','--collect','--unit=wang-act-sim','--property=WorkingDirectory='+str(ROOT),'--property=MemoryHigh=4G','--property=MemoryMax=6G','--property=CPUQuota=200%','--setenv=OMP_NUM_THREADS=1','--setenv=OPENBLAS_NUM_THREADS=1',str(ROOT/'.venv/bin/python'),'scripts/run_act_simulation.py','--checkpoint',str(checkpoint),'--contract',str(contract),'--output',str(session),'--frames','1130','--record-observations'])
  deadline=time.monotonic()+90
  while time.monotonic()<deadline:
   if stopped():raise InterruptedError('web_stop')
   if (session/'status.json').exists() and json.loads((session/'status.json').read_text()).get('phase')=='ready':break
   time.sleep(.2)
  else:raise TimeoutError('ACT initialization timed out')
  if stopped():raise InterruptedError('web_stop')
  command(['bash','scripts/run_isaac_preview.sh','--policy-session',str(session),'--preview-fps','20'])
  deadline=time.monotonic()+180
  while time.monotonic()<deadline:
   if stopped():raise InterruptedError('web_stop')
   state=json.loads((session/'status.json').read_text())
   if state.get('phase') in ('running','complete'):return
   publish('initializing');time.sleep(.3)
  raise TimeoutError('Isaac startup timed out')
 except BaseException as exc:
  # Terminate simulation workers only; this launcher cannot address real motors.
  subprocess.run(['systemctl','--user','stop','wang-act-sim','wang-isaac'],cwd=ROOT)
  publish('complete',stop_reason='web_stop' if isinstance(exc,InterruptedError) else str(exc),frames=0)
  raise

if __name__=='__main__':main()
