"""Shared local ACT/SmolVLA dataset contract. No robot/device imports."""
import json
from pathlib import Path

from .observation_sync import JOINTS


def dataset_contract(root):
    root = Path(root).resolve()
    info = json.loads((root/'meta/info.json').read_text())
    features = info['features']
    for key in ('observation.state', 'action'):
        f = features[key]
        if list(f['shape']) != [7] or f.get('names') != JOINTS:
            raise ValueError(f'{key}: expected our seven joints in canonical order')
    for role in ('top', 'wrist'):
        f = features['observation.images.'+role]
        if f['dtype'] not in ('image', 'video') or list(f['shape']) != [240, 320, 3]:
            raise ValueError(f'{role}: expected RGB 320x240 training images')
    if info['fps'] != 20 or info.get('total_episodes', 0) < 1:
        raise ValueError('Expected nonempty 20 Hz demonstration dataset')
    return {'root': str(root), 'fps': info['fps'], 'episodes': info['total_episodes'],
            'frames': info['total_frames'], 'joint_names': JOINTS,
            'units': ['deg']*6+['percent'], 'camera_roles': ['top', 'wrist']}


def training_command(policy, root, repo, output, *, steps=20000, batch=None, seed=42, workers=0):
    if policy not in ('act', 'smolvla'):
        raise ValueError('Choose act or smolvla')
    if steps < 1 or (batch is not None and batch < 1):
        raise ValueError('steps and batch must be positive')
    if not 0 <= workers <= 8:
        raise ValueError('workers must be between 0 and 8')
    cmd = [str(Path(__file__).resolve().parents[1]/'.venv/bin/lerobot-train'),
           f'--dataset.repo_id={repo}', f'--dataset.root={Path(root).resolve()}',
           '--policy.device=cuda', '--policy.push_to_hub=false',
           f'--batch_size={batch or (4 if policy == "act" else 1)}',
           f'--steps={steps}', f'--num_workers={workers}', '--env_eval_freq=0',
           '--wandb.enable=false', f'--seed={seed}',
           f'--save_freq={min(2000, steps)}', '--log_freq=1',
           f'--output_dir={Path(output).resolve()}', f'--job_name={policy}_mock_welding']
    if policy == 'act':
        cmd += ['--policy.type=act', '--policy.chunk_size=30', '--policy.n_action_steps=1',
                '--policy.temporal_ensemble_coeff=0.01']
    else:
        base=Path(__file__).resolve().parents[1]/'outputs/pretrained/smolvla_so102'
        cmd += [f'--policy.path={base}',
                '--policy.n_action_steps=1', '--policy.use_amp=true',
                '--policy.freeze_vision_encoder=true', '--policy.train_expert_only=true',
                f'--policy.scheduler_warmup_steps={min(1000,max(1,steps//10))}',
                f'--policy.scheduler_decay_steps={max(steps,2)}']
    return cmd
