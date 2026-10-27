#!/usr/bin/env bash
# E77: 용접선 좌표계 행동(토치 끝 위치·축 → IK) 데이터로 ACT·SmolVLA 학습 → 오프라인 진단 → 폐루프 평가.
cd "$(dirname "$0")/.."
LOG=experiments/E77_pipeline.txt
D="scripts/lerobot_docker.sh env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026"
R=weldbot/weld_multi_seamframe
say() { echo "[$(date '+%m-%d %H:%M')] $*" | tee -a $LOG; }
until grep -q "LeRobotDataset $R" experiments/E77_convert.txt 2>/dev/null; do sleep 30; done
for P in act smolvla; do
  case $P in act) ST=30000; SV=10000; NA=0;; smolvla) ST=12000; SV=6000; NA=10;; esac
  say "E77 $P 학습 ${ST}"
  POLICY=$P REPO=$R OUT=outputs/e77_$P STEPS=$ST BATCH=32 SAVE=$SV scripts/train_vla.sh > experiments/E77_train_$P.log 2>&1
  $D python scripts/diag_offline.py --ckpt outputs/e77_$P/checkpoints/last/pretrained_model --repo $R --n 200 \
     --out experiments/E77_diag_$P.json > experiments/E77_diag_$P.txt 2>&1
  say "$P 오프라인 $(grep -o 'SUMMARY.*' experiments/E77_diag_$P.txt | cut -c1-200)"
  $D python scripts/eval_vla.py --ckpt outputs/e77_$P/checkpoints/last/pretrained_model --n-action-steps $NA \
     --per-task 3 --holdout 2 --out experiments/E77_eval_$P.json > experiments/E77_eval_$P.txt 2>&1
  say "$P 폐루프 $(grep -o 'SUMMARY.*' experiments/E77_eval_$P.txt | cut -c1-300)"
done
say "E77 완료"
