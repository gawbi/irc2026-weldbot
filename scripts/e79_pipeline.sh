#!/usr/bin/env bash
# E79: 다양화 시범(DART 흔들기 + 화면 무작위화)으로 ACT·SmolVLA 재학습 → 기본·강건(무작위화 + 5 mm 밀기) 평가, E77 정책과 비교.
# 평가 시드는 모두 같아(기본 90000) 같은 위치 표본에서 비교된다.
cd "$(dirname "$0")/.."
LOG=experiments/E79_pipeline.txt
D="scripts/lerobot_docker.sh env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026"
R=weldbot/weld_multi_seamframe_dr
ROB="--rand 1 --push-mm 5"
say() { echo "[$(date '+%m-%d %H:%M')] $*" | tee -a $LOG; }
ev() {  # 이름 체크포인트 n_action_steps 추가옵션
  $D python scripts/eval_vla.py --ckpt $2 --n-action-steps $3 --per-task 3 --holdout 2 $4 \
     --out experiments/E79_eval_$1.json > experiments/E79_eval_$1.txt 2>&1
  say "$1 $(grep -o 'SUMMARY.*' experiments/E79_eval_$1.txt | cut -c1-320)"
}
until grep -q "^episodes" experiments/E79_gen.txt 2>/dev/null; do sleep 60; done
say "생성 $(grep '^episodes' experiments/E79_gen.txt)"
$D python scripts/to_lerobot_seamframe.py --raw datasets/raw_multi_dr --repo $R > experiments/E79_convert.txt 2>&1
say "변환 $(grep LeRobotDataset experiments/E79_convert.txt)"
taskset -c 8-13 .venv/bin/python scripts/eval_vla.py --expert --per-task 3 --holdout 2 $ROB \
   --out experiments/E79_eval_expert_robust.json > experiments/E79_eval_expert_robust.txt 2>&1
say "expert_robust $(grep -o 'SUMMARY.*' experiments/E79_eval_expert_robust.txt | cut -c1-320)"
until grep -q "E77 완료" experiments/E77_pipeline.txt 2>/dev/null; do sleep 60; done
ev e77act_robust outputs/e77_act/checkpoints/last/pretrained_model 0 "$ROB"
ev e77smolvla_robust outputs/e77_smolvla/checkpoints/last/pretrained_model 10 "$ROB"
for P in act smolvla; do
  case $P in act) ST=30000; SV=10000; NA=0;; smolvla) ST=12000; SV=6000; NA=10;; esac
  say "E79 $P 학습 ${ST}"
  POLICY=$P REPO=$R OUT=outputs/e79_$P STEPS=$ST BATCH=32 SAVE=$SV scripts/train_vla.sh > experiments/E79_train_$P.log 2>&1
  C=outputs/e79_$P/checkpoints/last/pretrained_model
  ev e79${P}_nominal $C $NA ""
  ev e79${P}_robust $C $NA "$ROB"
done
say "E79 완료"
