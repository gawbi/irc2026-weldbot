"""Adapt base SmolVLA metadata to SO-102 without modifying pretrained weights.

The base checkpoint uses 32-wide padded state/action projections, so seven native
joints fit without resizing weights. Fresh dataset statistics must be supplied
by training; the original robot's six-dimensional statistics are not reused.
"""
import argparse
import hashlib
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output',type=Path,default=ROOT/'outputs/pretrained/smolvla_so102')
    a=ap.parse_args();out=a.output.resolve()
    if out.exists():raise SystemExit('Output exists; inspect/reuse it or choose a new output path')
    from huggingface_hub import snapshot_download
    source=Path(snapshot_download('lerobot/smolvla_base'))
    config=json.loads((source/'config.json').read_text())
    assert config['max_state_dim']>=7 and config['max_action_dim']>=7
    inputs={'observation.state':{'type':'STATE','shape':[7]}}
    for role in ('top','wrist'):
        inputs['observation.images.'+role]={'type':'VISUAL','shape':[3,240,320]}
    outputs={'action':{'type':'ACTION','shape':[7]}}
    config.update(input_features=inputs,output_features=outputs,load_vlm_weights=False,
                  empty_cameras=0,push_to_hub=False,n_action_steps=1)
    # The complete SmolVLA checkpoint already contains VLM weights. Constructing
    # its backbone from config avoids loading a second, redundant VLM checkpoint.
    out.mkdir(parents=True,exist_ok=False)
    (out/'config.json').write_text(json.dumps(config,indent=2))
    (out/'model.safetensors').symlink_to((source/'model.safetensors').resolve())
    for name in ('policy_preprocessor.json','policy_postprocessor.json'):
        pipeline=json.loads((source/name).read_text())
        for step in pipeline['steps']:
            if step['registry_name'] in ('normalizer_processor','unnormalizer_processor'):
                step['config']['features']=({**inputs,**outputs} if step['registry_name']=='normalizer_processor' else outputs)
                step.pop('state_file',None)
        (out/name).write_text(json.dumps(pipeline,indent=2))
    with (out/'model.safetensors').open('rb') as weights:
        digest=hashlib.file_digest(weights,'sha256').hexdigest()
    provenance={'source_repo':'lerobot/smolvla_base','source_revision':source.name,'source_path':str(source),
                'weights_sha256':digest,'weights_modified':False,'metadata_adapted_for':'SO-102 seven native joints and top/wrist RGB',
                'requires_finetuning':True,'requires_training_dataset_statistics':True,'robot_execution_validated':False}
    (out/'weldbot_base_provenance.json').write_text(json.dumps(provenance,indent=2))
    print(out)


if __name__=='__main__':main()
