#!/usr/bin/env bash
# ACT 미세조정(DAgger 등): 기존 체크포인트에서 이어 학습. 데이터·정규화 통계는 새 데이터셋 기준.
#   INIT=outputs/act_weld_v3/checkpoints/015000/pretrained_model REPO=weldbot/fillet_sim_dagger STEPS=6000 OUT=outputs/act_weld_v5 scripts/train_act_finetune.sh
set -e
cd "$(dirname "$0")/.."
OUT=${OUT:-outputs/act_weld_v5}
REPO=${REPO:-weldbot/fillet_sim_dagger}
INIT=${INIT:-outputs/act_weld_v3/checkpoints/015000/pretrained_model}
rm -rf "$OUT"
exec scripts/lerobot_docker.sh lerobot-train \
  --dataset.repo_id=$REPO --dataset.root=/workspace/IRC2026/datasets/$REPO \
  --policy.path=/workspace/IRC2026/$INIT --policy.device=cuda --policy.push_to_hub=false \
  --batch_size=${BATCH:-32} --steps=${STEPS:-6000} --num_workers=8 \
  --save_freq=${SAVE:-2000} --log_freq=200 --eval_freq=0 --wandb.enable=false \
  --output_dir=/workspace/IRC2026/$OUT --job_name=act_weld_dagger
