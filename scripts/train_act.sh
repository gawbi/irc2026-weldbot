#!/usr/bin/env bash
# ACT 모방학습 (LeRobot 0.5.2, Thor GPU, 도커). 데이터: datasets/weldbot/fillet_sim (scripts/to_lerobot.py)
#   STEPS=20000 BATCH=32 scripts/train_act.sh
set -e
cd "$(dirname "$0")/.."
OUT=${OUT:-outputs/act_weld}
REPO=${REPO:-weldbot/fillet_sim}
rm -rf "$OUT"
exec scripts/lerobot_docker.sh lerobot-train \
  --dataset.repo_id=$REPO --dataset.root=/workspace/IRC2026/datasets/$REPO \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false \
  --policy.chunk_size=50 --policy.n_action_steps=1 --policy.temporal_ensemble_coeff=0.01 \
  --batch_size=${BATCH:-32} --steps=${STEPS:-20000} --num_workers=8 \
  --save_freq=${SAVE:-5000} --log_freq=200 --eval_freq=0 --wandb.enable=false \
  --output_dir=/workspace/IRC2026/$OUT --job_name=act_weld
