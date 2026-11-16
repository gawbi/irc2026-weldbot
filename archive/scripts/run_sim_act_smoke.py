"""Collect full Isaac XYZ episodes, audit, split, train ACT and reload for inference.

No web server, motor interfaces, uploads, or physical camera inputs are started.
Every stage must succeed before the next starts. The final portable model and
inference report are copied to the requested Downloads directory only on success.
"""
import argparse,json,os,shutil,signal,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run',type=Path,required=True)
    ap.add_argument('--raw',type=Path,required=True)
    ap.add_argument('--plans',type=Path,required=True)
    ap.add_argument('--dataset',type=Path,required=True)
    ap.add_argument('--model-output',type=Path,required=True)
    ap.add_argument('--repo',default='local/weldbot_sim_xyz_smoke')
    ap.add_argument('--episodes',type=int,default=50)
    ap.add_argument('--steps',type=int,default=200)
    ap.add_argument('--batch',type=int,default=2)
    a=ap.parse_args()
    if a.episodes<5 or min(a.steps,a.batch)<1:ap.error('At least five episodes and positive training steps/batch required')
    for key in ('run','raw','plans','dataset','model_output'):setattr(a,key,getattr(a,key).resolve())
    for path in (a.run,a.raw,a.plans,a.dataset,a.model_output,a.model_output.with_suffix('.zip')):
        if path.exists():ap.error(f'Output exists; choose a new path: {path}')
    model=ROOT/'outputs/isaacsim/model.json'
    if not model.is_file() or 'robot_base_world_m' not in json.loads(model.read_text()):
        ap.error('Export an Isaac scene with base-position metadata before running without a web server')
    a.run.mkdir(parents=True)
    child=None;stage='starting'
    state={'started_time':time.time(),'phase':stage,'episodes_requested':a.episodes,
        'training_steps':a.steps,'batch_size':a.batch,'raw_dataset':str(a.raw),
        'lerobot_dataset':str(a.dataset),'model_output':str(a.model_output),
        'web_server_started':False,'real_robot_commands':False,'history':[],
        'git_commit':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()}
    def publish(**fields):
        state.update(fields,time=time.time());p=a.run/'status.json';tmp=p.with_suffix('.json.tmp')
        tmp.write_text(json.dumps(state,ensure_ascii=False,indent=2));tmp.replace(p)
    def stop(*_):
        if child and child.poll() is None:child.terminate()
        raise KeyboardInterrupt('Pipeline interrupted')
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    env=dict(os.environ,OMNI_KIT_ACCEPT_EULA='YES',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',
        MKL_NUM_THREADS='1',TOKENIZERS_PARALLELISM='false',MUJOCO_GL='egl')
    def run(name,command):
        nonlocal child,stage
        stage=name;entry={'stage':name,'command':list(map(str,command)),'started_time':time.time()}
        state['history'].append(entry);publish(phase=name)
        print('STAGE',name,flush=True)
        with (a.run/(name+'.log')).open('w') as log:
            child=subprocess.Popen(list(map(str,command)),cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT)
            deadline=time.monotonic()+8*3600
            while child.poll() is None:
                if time.monotonic()>deadline:
                    child.terminate();raise TimeoutError(name+' exceeded eight hours')
                fields={'child_pid':child.pid}
                if name=='capturing':
                    try:
                        c=json.loads((ROOT/'outputs/sim_collection/status.json').read_text())
                        if c.get('dataset')==str(a.raw):fields.update(completed_episodes=c['completed_episodes'],saved_frames=c['saved_frames'])
                    except (OSError,KeyError,ValueError):pass
                publish(**fields);time.sleep(5)
        entry.update(finished_time=time.time(),returncode=child.returncode)
        if child.returncode:raise subprocess.CalledProcessError(child.returncode,command)
        publish()
    python=ROOT/'.venv/bin/python';isaac=ROOT/'.venv-isaacsim/bin/python'
    try:
        publish()
        run('preparing',[python,'scripts/prepare_xyz_demonstrations.py','--output',a.plans,'--episodes',a.episodes])
        run('camera_check',[python,'scripts/check_sim_gripper_view.py','--output',a.run/'gripper_view.json'])
        run('capturing',[isaac,'scripts/collect_sim_demonstrations.py','--plans',a.plans,'--output',a.raw,'--episodes',a.episodes])
        run('validating',[python,'scripts/validate_sim_demonstrations.py','--raw',a.raw,'--expected-episodes',a.episodes,'--approve-for-sim-training'])
        run('exporting',[python,'scripts/export_sim_lerobot.py','--raw',a.raw,'--output',a.dataset,'--repo',a.repo])
        run('training',[python,'scripts/train_policy_local.py','--policy','act','--dataset-root',a.dataset/'train',
            '--repo',a.repo+'_train','--output',a.run/'training','--steps',a.steps,'--batch',a.batch])
        checkpoint=a.run/'training/checkpoints/last/pretrained_model'
        validation=json.loads((a.dataset/'validation/meta/info.json').read_text())
        # Entire held-out first episode, rather than only the initial home frames.
        manifest=json.loads((a.raw/'episode_000/manifest.json').read_text())
        frames=min(validation['total_frames'],manifest['frames'])
        run('inference',[python,'scripts/predict_policy.py','--checkpoint',checkpoint,'--dataset-root',a.dataset/'validation',
            '--repo',a.repo+'_validation','--output',a.run/'inference.json','--frames',frames])
        result=json.loads((a.run/'inference.json').read_text())
        if result['frames']!=frames:raise ValueError('Incomplete held-out inference')
        publish(phase='packaging')
        shutil.copytree(checkpoint,a.model_output)
        for source,name in [(a.run/'inference.json','smoke_inference.json'),(a.raw/'quality_report.json','simulation_quality.json'),
                            (a.dataset/'export_report.json','dataset_split.json'),(a.run/'training/weldbot_dataset_contract.json','dataset_contract.json')]:
            shutil.copy2(source,a.model_output/name)
        provenance={'source':'Isaac Sim 5.1 RTX full XYZ demonstrations','raw_episodes':a.episodes,
            'training_steps':a.steps,'batch_size':a.batch,'seed':42,'held_out_frames':frames,
            'physical_robot_success_evaluated':False,'closed_loop_policy_success_evaluated':False,
            'smoke_test_only':True,'fixed_fixture_lighting_variation_only':True,'git_commit':state['git_commit']}
        (a.model_output/'smoke_provenance.json').write_text(json.dumps(provenance,indent=2))
        reference=a.model_output/'collection_config';reference.mkdir()
        for name in ('arm_calibration.json','booth.json','robot_appearance.json','sim_cameras.json','laser_pointer.json'):
            shutil.copy2(ROOT/'config'/name,reference/name)
        summary={k:v for k,v in result.items() if k not in ('predictions','dataset')}
        (a.model_output/'inference_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
        (a.model_output/'README.txt').write_text(f'ACT simulation smoke checkpoint\n\n{a.episodes} full XYZ simulation episodes, episode-wise 80/20 split.\n'
            'RGB top/wrist 320x240, measured state/action: six joint degrees + gripper percent.\n'
            'Load saved normalization and pre/postprocessors with the model.\n'
            f'Training: {a.steps} updates, batch {a.batch}. Inference: {frames} held-out frames.\n'
            'Inference timing includes a cold start; it does not include camera capture or motor control.\n'
            'This is a short training/reload/offline-inference check; real-robot and closed-loop task success were not evaluated.\n')
        archive=shutil.make_archive(str(a.model_output),'zip',root_dir=a.model_output.parent,base_dir=a.model_output.name)
        publish(phase='complete',completed_episodes=a.episodes,model_archive=archive,inference_frames=frames,
            inference_latency_ms_median=result['latency_ms_median'],finished_time=time.time(),child_pid=None)
        shutil.copy2(a.run/'status.json',a.model_output/'pipeline_status.json')
        print('COMPLETE',a.model_output,archive,flush=True)
    except BaseException as exc:
        publish(phase='failed',failed_stage=stage,error=f'{type(exc).__name__}: {exc}')
        raise


if __name__=='__main__':main()
