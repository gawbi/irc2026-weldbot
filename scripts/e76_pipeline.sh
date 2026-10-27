#!/usr/bin/env bash
# E76 이어달리기: (SmolVLA 학습 끝나길 기다림) → SmolVLA 평가 → ACT 학습·평가 → π0.5 학습·평가. GPU 하나라 순서대로.
cd "$(dirname "$0")/.."
LOG=experiments/E76_pipeline.txt
D="scripts/lerobot_docker.sh env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026"
say() { echo "[$(date '+%m-%d %H:%M')] $*" | tee -a $LOG; }
until grep -qE "End of training|Traceback" experiments/E76_train_smolvla.log 2>/dev/null; do sleep 60; done
say "SmolVLA 학습 끝 → 평가(청크 10 스텝마다 재추론)"
$D python scripts/eval_vla.py --ckpt outputs/vla_smolvla/checkpoints/last/pretrained_model --n-action-steps 10 \
   --per-task 3 --holdout 2 --out experiments/E76_eval_smolvla.json > experiments/E76_eval_smolvla.txt 2>&1
say "SmolVLA $(grep -o 'SUMMARY.*' experiments/E76_eval_smolvla.txt | cut -c1-300)"
say "ACT 학습 30k"
POLICY=act STEPS=30000 BATCH=32 SAVE=10000 scripts/train_vla.sh > experiments/E76_train_act.log 2>&1
say "ACT 평가"
$D python scripts/eval_vla.py --ckpt outputs/vla_act/checkpoints/last/pretrained_model \
   --per-task 3 --holdout 2 --out experiments/E76_eval_act.json > experiments/E76_eval_act.txt 2>&1
say "ACT $(grep -o 'SUMMARY.*' experiments/E76_eval_act.txt | cut -c1-300)"
say "π0.5 학습 8k (bf16, 행동 전문가만)"
POLICY=pi05 STEPS=8000 BATCH=16 SAVE=4000 scripts/train_vla.sh > experiments/E76_train_pi05.log 2>&1
say "π0.5 평가"
$D python scripts/eval_vla.py --ckpt outputs/vla_pi05/checkpoints/last/pretrained_model --n-action-steps 10 \
   --per-task 3 --holdout 2 --out experiments/E76_eval_pi05.json > experiments/E76_eval_pi05.txt 2>&1
say "π0.5 $(grep -o 'SUMMARY.*' experiments/E76_eval_pi05.txt | cut -c1-300)"
say "완료"
