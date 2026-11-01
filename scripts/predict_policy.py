"""Offline inference on a saved dataset. Never imports or commands a robot.

Load a trained checkpoint, apply its saved normalization/processors, predict
native seven-joint targets, and report timing and held-out action error.
Action error is not a robot success rate. Dataset/episode selection is explicit.
"""
import argparse
import json
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from weldbot.learning import dataset_contract


def load_policy(checkpoint,device):
    if (Path(checkpoint)/'weldbot_base_provenance.json').exists():
        raise ValueError('This is an unfinetuned base. Use a trained checkpoint with saved dataset statistics.')
    from lerobot.configs import PreTrainedConfig
    from lerobot.policies.factory import get_policy_class,make_pre_post_processors
    config=PreTrainedConfig.from_pretrained(checkpoint)
    config.device=device
    policy=get_policy_class(config.type).from_pretrained(checkpoint,config=config).to(device).eval()
    pre,post=make_pre_post_processors(config,pretrained_path=checkpoint,
        preprocessor_overrides={'device_processor':{'device':device}})
    policy.reset();return policy,pre,post


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--checkpoint',type=Path,required=True)
    ap.add_argument('--dataset-root',type=Path,required=True)
    ap.add_argument('--repo',required=True)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--frames',type=int,default=20)
    ap.add_argument('--device',default='cuda',choices=['cuda','cpu'])
    a=ap.parse_args()
    if a.output.exists():ap.error('Output exists; choose a new file')
    if a.frames<1:ap.error('--frames must be positive')
    contract=dataset_contract(a.dataset_root)
    import numpy as np
    import torch
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    ds=LeRobotDataset(a.repo,root=a.dataset_root)
    policy,pre,post=load_policy(a.checkpoint,a.device)
    rows=[];previous_episode=None
    for i in range(min(a.frames,len(ds))):
        item=ds[i];episode=int(item['episode_index'])
        if previous_episode!=episode:policy.reset();pre.reset();post.reset()
        previous_episode=episode
        obs={k:v for k,v in item.items() if k.startswith('observation.') or k=='task'}
        if a.device=='cuda':torch.cuda.synchronize()
        started=time.perf_counter()
        with torch.inference_mode(),torch.autocast(device_type=a.device,enabled=policy.config.use_amp):
            predicted=post(policy.select_action(pre(obs))).detach().cpu().numpy().reshape(-1)
        if a.device=='cuda':torch.cuda.synchronize()
        if predicted.shape!=(7,) or not np.isfinite(predicted).all():raise ValueError('Invalid seven-joint policy output')
        target=item['action'].numpy().reshape(-1)
        rows.append({'index':i,'episode':episode,'prediction':predicted.tolist(),'recorded_action':target.tolist(),
                     'latency_ms':(time.perf_counter()-started)*1000})
    errors=np.abs(np.array([r['prediction'] for r in rows])-np.array([r['recorded_action'] for r in rows]))
    report={'mode':'offline_no_motor_commands','policy_type':policy.config.type,'checkpoint':str(a.checkpoint),
        'dataset':contract,'frames':len(rows),'joint_names':contract['joint_names'],'units':contract['units'],
        'mae_per_joint':errors.mean(axis=0).tolist(),'latency_ms_median':float(np.median([r['latency_ms'] for r in rows])),
        'latency_ms_max':max(r['latency_ms'] for r in rows),'robot_success_evaluated':False,'predictions':rows}
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='predictions'},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
