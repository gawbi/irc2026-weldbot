"""Run a trained policy on live USB images + measured joints without motor output.

Run locally alongside teleop_bridge.py --read-only (or an attended teleop).
There is intentionally no execution flag or motor interface in this process.
Late predictions are discarded, never queued for later robot use.
"""
import argparse
import base64
import json
from pathlib import Path
import sys
import time
from urllib.parse import urlsplit

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from weldbot.observation_sync import alignment,vector
from weldbot.training_setup import require_collection_profile
from weldbot.image_preprocessing import policy_image
from scripts.predict_policy import load_policy


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--checkpoint',type=Path,required=True)
    ap.add_argument('--task',required=True)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--seconds',type=float,default=30)
    ap.add_argument('--server',default='http://127.0.0.1:5000')
    a=ap.parse_args()
    if a.output.exists():ap.error('Output already exists')
    if not 1<=a.seconds<=600:ap.error('--seconds must be 1..600')
    if urlsplit(a.server).hostname not in ('localhost','127.0.0.1'):
        ap.error('Run on the capture host; monotonic timestamp comparison requires the same host')
    profile=require_collection_profile()
    import cv2
    import httpx
    import numpy as np
    import torch
    import zmq
    policy,pre,post=load_policy(a.checkpoint,'cuda')
    sub=zmq.Context.instance().socket(zmq.SUB);sub.setsockopt(zmq.CONFLATE,1)
    sub.setsockopt_string(zmq.SUBSCRIBE,'');sub.connect('tcp://127.0.0.1:5557')
    a.output.parent.mkdir(parents=True,exist_ok=True)
    started=time.monotonic();after={};counts={'fresh_shadow_outputs':0,'rejected':0,'motor_commands':0}
    try:
        with a.output.open('x',buffering=1) as out,httpx.Client(base_url=a.server,timeout=1,trust_env=False) as client:
            while time.monotonic()-started<a.seconds:
                if not sub.poll(100):continue
                trace=sub.recv_json()
                try:
                    if trace.get('trace_schema')!=2 or trace.get('mode') not in ('read_only','teleop'):
                        raise ValueError('Measured joint trace is unavailable')
                    state=vector(trace['state_before'] if trace['mode']=='teleop' else trace['pos'])
                    r=client.post('/api/cameras/observation/sample',json={'after':after});r.raise_for_status()
                    frames=r.json()['frames']
                    alignment(frames,trace['state_read_ns'],max_skew_ms=profile['camera_state_skew_budget_ms'],
                              max_age_ms=profile['camera_age_budget_ms'],now_ns=time.monotonic_ns())
                    obs={'observation.state':torch.tensor(state,dtype=torch.float32),'task':a.task}
                    for role,f in frames.items():
                        image=cv2.imdecode(np.frombuffer(base64.b64decode(f['jpeg_b64']),np.uint8),cv2.IMREAD_COLOR)
                        expected=profile['cameras'][role].get('resolution',profile['raw_resolution'])
                        if image is None or [image.shape[1],image.shape[0]]!=expected:
                            raise ValueError('Camera image decode/resolution mismatch')
                        rgb=policy_image(image,profile,role)
                        obs['observation.images.'+role]=torch.from_numpy(rgb.copy()).permute(2,0,1).float()/255
                        after[role]=f"{f['stream_id']}:{f['frame_id']}"
                    torch.cuda.synchronize();t=time.perf_counter()
                    with torch.inference_mode(),torch.autocast('cuda',enabled=policy.config.use_amp):
                        action=post(policy.select_action(pre(obs))).detach().cpu().numpy().reshape(-1)
                    torch.cuda.synchronize();latency=(time.perf_counter()-t)*1000
                    if action.shape!=(7,) or not np.isfinite(action).all():raise ValueError('Invalid policy output')
                    age=max((time.monotonic_ns()-f['capture_mono_ns'])/1e6 for f in frames.values())
                    state_age=(time.monotonic_ns()-trace['state_read_ns'][0])/1e6
                    fresh=max(age,state_age)<=profile['camera_age_budget_ms']
                    if not fresh:policy.reset();pre.reset();post.reset()
                    counts['fresh_shadow_outputs' if fresh else 'rejected']+=1
                    out.write(json.dumps({'mode':'shadow_no_motor_commands','fresh':fresh,'state':state,
                        'predicted_target':action.tolist(),'input_age_at_finish_ms':age,'state_age_ms':state_age,
                        'inference_ms':latency,'camera_ids':after,'state_read_ns':trace['state_read_ns']})+'\n')
                except (ValueError,KeyError,httpx.HTTPError) as exc:
                    counts['rejected']+=1;policy.reset();pre.reset();post.reset()
                    out.write(json.dumps({'mode':'shadow_no_motor_commands','rejected':str(exc)})+'\n')
    except KeyboardInterrupt:pass
    finally:sub.close(linger=0)
    summary={**counts,'elapsed_s':time.monotonic()-started,'output':str(a.output),
             'measured_joint_input_required':True,'hardware_execution_validated':False}
    a.output.with_suffix(a.output.suffix+'.summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary,ensure_ascii=False,indent=2))
    return 0 if counts['fresh_shadow_outputs'] else 2


if __name__=='__main__':raise SystemExit(main())
