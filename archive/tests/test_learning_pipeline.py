import copy
import json
import pytest
from weldbot.learning import dataset_contract,training_command
from weldbot.observation_sync import JOINTS


def example():
    features={k:{'dtype':'float32','shape':[7],'names':JOINTS} for k in ('observation.state','action')}
    features.update({'observation.images.'+r:{'dtype':'image','shape':[240,320,3]} for r in ('top','wrist')})
    return {'features':features,'fps':20,'total_frames':100,'total_episodes':5}


@pytest.mark.parametrize('corrupt',['joints','dimensions','camera','fps','empty'])
def test_incompatible_sim_real_dataset_is_rejected(tmp_path,corrupt):
    m=copy.deepcopy(example())
    if corrupt=='joints':m['features']['action']['names']=JOINTS[::-1]
    if corrupt=='dimensions':m['features']['observation.state']['shape']=[6]
    if corrupt=='camera':m['features']['observation.images.wrist']['shape']=[480,640,3]
    if corrupt=='fps':m['fps']=30
    if corrupt=='empty':m['total_episodes']=0
    (tmp_path/'meta').mkdir();(tmp_path/'meta/info.json').write_text(json.dumps(m))
    with pytest.raises(ValueError):dataset_contract(tmp_path)


def test_dataset_metadata_is_compatible_with_both_policies(tmp_path):
    (tmp_path/'meta').mkdir();(tmp_path/'meta/info.json').write_text(json.dumps(example()))
    assert dataset_contract(tmp_path)['joint_names']==JOINTS
    for name in ('act','smolvla'):
        cmd=training_command(name,tmp_path,'local/test',tmp_path/'output',steps=2)
        assert '--env_eval_freq=0' in cmd and '--policy.push_to_hub=false' in cmd
        assert not any(c.startswith('--eval_freq=') for c in cmd)
    smol=training_command('smolvla',tmp_path,'local/test',tmp_path/'output')
    assert any(c.startswith('--policy.path=') and c.endswith('/outputs/pretrained/smolvla_so102') for c in smol)


def test_no_invalid_or_zero_step_training_configuration(tmp_path):
    with pytest.raises(ValueError):training_command('act',tmp_path,'local/test',tmp_path/'output',steps=0)
    with pytest.raises(ValueError):training_command('unknown',tmp_path,'local/test',tmp_path/'output')


def test_unfinetuned_base_is_not_accepted_as_deployable_policy(tmp_path):
    from scripts.predict_policy import load_policy
    (tmp_path/'weldbot_base_provenance.json').write_text('{}')
    with pytest.raises(ValueError,match='unfinetuned'):
        load_policy(tmp_path,'cuda')


def test_collection_start_requires_present_operator_before_any_device_access():
    import subprocess
    import sys
    from pathlib import Path
    root=Path(__file__).resolve().parents[1]
    result=subprocess.run([sys.executable,str(root/'scripts/collect_real_session.py'),'--start'],
                          cwd=root,capture_output=True,text=True,timeout=10)
    assert result.returncode==2
    assert '--operator-ready' in result.stderr
