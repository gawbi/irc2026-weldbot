"""Train ACT or fine-tune SmolVLA on the same reviewed local dataset.

--dry-run validates and prints the command without training or making an output.
Does not upload data, start a robot, or overwrite an existing run.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from weldbot.learning import dataset_contract, training_command


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--policy',choices=['act','smolvla'],required=True)
    ap.add_argument('--dataset-root',type=Path,required=True)
    ap.add_argument('--repo',required=True)
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--steps',type=int,default=20000)
    ap.add_argument('--batch',type=int)
    ap.add_argument('--seed',type=int,default=42)
    ap.add_argument('--workers',type=int,default=0)
    ap.add_argument('--dry-run',action='store_true')
    a=ap.parse_args()
    a.output=a.output.resolve()
    try:
        contract=dataset_contract(a.dataset_root)
        if a.output.exists():raise ValueError('Output already exists; choose a new run directory')
        if a.policy=='smolvla' and not (ROOT/'outputs/pretrained/smolvla_so102/weldbot_base_provenance.json').is_file():
            raise ValueError('Run .venv/bin/python scripts/prepare_smolvla_local.py first')
        cmd=training_command(a.policy,a.dataset_root,a.repo,a.output,steps=a.steps,batch=a.batch,seed=a.seed,workers=a.workers)
    except (ValueError,OSError,KeyError) as exc:raise SystemExit(str(exc))
    print(json.dumps({'dataset':contract,'command':cmd,'dry_run':a.dry_run},ensure_ascii=False,indent=2),flush=True)
    if a.dry_run:return 0
    env=dict(os.environ,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1',TOKENIZERS_PARALLELISM='false')
    result=subprocess.run(cmd,cwd=ROOT,env=env)
    if result.returncode==0:
        (a.output/'weldbot_dataset_contract.json').write_text(json.dumps(contract,ensure_ascii=False,indent=2))
    return result.returncode


if __name__=='__main__':raise SystemExit(main())
