#!/usr/bin/env bash
# E76b: 델타 행동(목표 − 현재 관절각) 데이터로 SmolVLA·ACT 재학습 → 평가. E76 파이프라인이 끝난 뒤 실행.
cd "$(dirname "$0")/.."
LOG=experiments/E76_pipeline.txt
D="scripts/lerobot_docker.sh env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026"
say() { echo "[$(date '+%m-%d %H:%M')] $*" | tee -a $LOG; }
until grep -q "완료" $LOG 2>/dev/null; do sleep 60; done
say "E76b SmolVLA-델타 학습 12k"
POLICY=smolvla REPO=weldbot/weld_multi_delta OUT=outputs/vla_smolvla_delta STEPS=12000 BATCH=32 SAVE=6000 scripts/train_vla.sh > experiments/E76b_train_smolvla_delta.log 2>&1
$D python scripts/eval_vla.py --ckpt outputs/vla_smolvla_delta/checkpoints/last/pretrained_model --n-action-steps 10 \
   --per-task 3 --holdout 2 --out experiments/E76b_eval_smolvla_delta.json > experiments/E76b_eval_smolvla_delta.txt 2>&1
say "SmolVLA-델타 $(grep -o 'SUMMARY.*' experiments/E76b_eval_smolvla_delta.txt | cut -c1-300)"
say "E76b ACT-델타 학습 30k"
POLICY=act REPO=weldbot/weld_multi_delta OUT=outputs/vla_act_delta STEPS=30000 BATCH=32 SAVE=10000 scripts/train_vla.sh > experiments/E76b_train_act_delta.log 2>&1
$D python scripts/eval_vla.py --ckpt outputs/vla_act_delta/checkpoints/last/pretrained_model \
   --per-task 3 --holdout 2 --out experiments/E76b_eval_act_delta.json > experiments/E76b_eval_act_delta.txt 2>&1
say "ACT-델타 $(grep -o 'SUMMARY.*' experiments/E76b_eval_act_delta.txt | cut -c1-300)"
say "E76b 완료"
