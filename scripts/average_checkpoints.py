"""같은 학습의 체크포인트 여러 개를 가중치 평균해 정책 폴더 하나로 만든다 (11-13).

    .venv/bin/python scripts/average_checkpoints.py outputs/avg_act_real_tplate_v4_70-100k \
        outputs/hf_act_real_tplate_v4_step-070000 outputs/hf_act_real_tplate_v4_step-080000 \
        outputs/hf_act_real_tplate_v4_step-090000 outputs/hf_act_real_tplate_v4_step-100000

학습 끝부분의 체크포인트들은 손실 바닥 근처를 조금씩 흔들리며 돌아다닌다. 그 가중치를 평균하면(SWA) 한 점보다
바닥 가운데에 가까워져 입력이 조금 달라져도 덜 흔들리는 경우가 많다. 효과는 반드시 재서 확인한다:
    .venv/bin/python scripts/remote_act/eval_offline.py --suite stress --policy <평균 폴더> <마지막 체크포인트> ...
- 실수(float) 가중치만 평균하고, 정수 버퍼는 마지막 체크포인트 것을 쓴다. ACT 의 ResNet 은 FrozenBatchNorm 이라
  배치 정규화 통계를 다시 잴 필요가 없다.
- config.json, 전처리·후처리(정규화 통계) 파일은 마지막 체크포인트에서 복사한다(같은 학습이면 모두 같다).
- 서로 다른 학습의 체크포인트를 섞으면 안 된다(키·모양이 같아도 의미가 다름) — train_config 의 output_dir 로 확인.
"""
import argparse
import json
from pathlib import Path
import shutil
import sys


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", type=Path)
    ap.add_argument("checkpoints", type=Path, nargs="+", help="pretrained_model 폴더들(마지막 것이 기준)")
    ap.add_argument("--force", action="store_true", help="다른 학습이어도 진행")
    a = ap.parse_args()
    if len(a.checkpoints) < 2:
        sys.exit("체크포인트를 2개 이상 주세요")
    import torch
    from safetensors import safe_open
    from safetensors.torch import load_file, save_file
    runs = set()
    for c in a.checkpoints:
        if not (c / "model.safetensors").exists():
            sys.exit(f"정책 폴더가 아님: {c}")
        try:
            runs.add(json.loads((c / "train_config.json").read_text())["output_dir"])
        except (OSError, ValueError, KeyError):
            runs.add(None)
    if len(runs) > 1 and not a.force:
        sys.exit(f"서로 다른 학습의 체크포인트임: {sorted(map(str, runs))} — 섞지 않음(--force 로 무시)")
    last = a.checkpoints[-1]
    total, n = None, len(a.checkpoints)
    for c in a.checkpoints:
        sd = load_file(str(c / "model.safetensors"))
        if total is None:
            total = {k: v.clone().double() if v.is_floating_point() else v for k, v in sd.items()}
            dtypes = {k: v.dtype for k, v in sd.items()}
        else:
            if sd.keys() != total.keys():
                sys.exit(f"가중치 이름이 다름: {c}")
            for k, v in sd.items():
                if v.is_floating_point():
                    total[k] += v.double()
                else:
                    total[k] = v                      # 정수 버퍼: 마지막 것
    avg = {k: (v / n).to(dtypes[k]) if dtypes[k].is_floating_point else v for k, v in total.items()}
    with safe_open(str(last / "model.safetensors"), framework="pt") as f:
        meta = f.metadata()
    a.out.mkdir(parents=True, exist_ok=True)
    for f in last.iterdir():
        if f.is_file() and f.name != "model.safetensors":
            shutil.copy2(f, a.out / f.name)
    save_file(avg, str(a.out / "model.safetensors"), metadata=meta)
    (a.out / "averaged_from.json").write_text(json.dumps({"checkpoints": [str(c) for c in a.checkpoints]}, ensure_ascii=False, indent=1))
    ref = load_file(str(last / "model.safetensors"))
    moved = max(float((avg[k].double() - ref[k].double()).abs().max()) for k in avg if dtypes[k].is_floating_point)
    print(f"평균 {n}개 → {a.out} (가중치 {len(avg)}개, 마지막 체크포인트와 가장 큰 차 {moved:.4f})")


if __name__ == "__main__":
    main()
