#!/usr/bin/env bash
# E76c: π0.5(로컬 사본 — pi05_base 의 '꺼진' relative/absolute_actions 단계가 LeRobot 0.5.2 에 없어 뺌) 학습·평가.
# 데이터는 E76b 결과로 고름: SmolVLA 델타의 in 피복률이 절대값보다 높으면 델타 데이터.
cd "$(dirname "$0")/.."
LOG=experiments/E76_pipeline.txt
D="scripts/lerobot_docker.sh env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026"
say() { echo "[$(date '+%m-%d %H:%M')] $*" | tee -a $LOG; }
until grep -q "E76b 완료" $LOG 2>/dev/null; do sleep 60; done
REPO=$(python3 -c "
import json
try:
    a=json.load(open('experiments/E76_eval_smolvla.json'))['summary']['in']['coverage']
    b=json.load(open('experiments/E76b_eval_smolvla_delta.json'))['summary']['in']['coverage']
    print('weldbot/weld_multi_delta' if b > a else 'weldbot/weld_multi')
except Exception:
    print('weldbot/weld_multi_delta')")
say "E76c π0.5 학습 8k — 데이터 $REPO"
POLICY=pi05 REPO=$REPO STEPS=8000 BATCH=16 SAVE=4000 scripts/train_vla.sh > experiments/E76c_train_pi05.log 2>&1
$D python scripts/eval_vla.py --ckpt outputs/vla_pi05/checkpoints/last/pretrained_model --n-action-steps 10 \
   --per-task 3 --holdout 2 --out experiments/E76c_eval_pi05.json > experiments/E76c_eval_pi05.txt 2>&1
say "π0.5 $(grep -o 'SUMMARY.*' experiments/E76c_eval_pi05.txt | cut -c1-300)"
say "E76c 완료"
