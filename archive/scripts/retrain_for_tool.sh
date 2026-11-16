#!/usr/bin/env bash
# E61b: 공구가 바뀌었을 때 ACT 를 자동 재학습(전문가 시연 + DAgger → 미세조정 → 평가). 사람 개입 없음.
#   TOOL=mig_mini scripts/retrain_for_tool.sh
set -e
cd "$(dirname "$0")/.."
TOOL=${TOOL:-mig_mini}
INIT=${INIT:-outputs/act_weld_v6/checkpoints/006000/pretrained_model}
OUT=outputs/act_weld_${TOOL}
D=scripts/lerobot_docker.sh
PY="env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026 python"
echo "[$(date +%H:%M)] 1) 전문가 시연 60 (공구 $TOOL)"
rm -rf datasets/raw_${TOOL}; OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/gen_demos.py --n 60 --workers 8 --seed 1000 --tool $TOOL --out datasets/raw_${TOOL} | tail -3
echo "[$(date +%H:%M)] 2) DAgger 60 (v6 정책을 새 공구로 실행, 전문가 정답)"
rm -rf datasets/raw_dagger_${TOOL}
$D env DAGGER_IDX0=600 DAGGER_STATS=experiments/E61b_dagger_${TOOL}.json PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026 \
  python scripts/dagger_collect.py --ckpt $INIT --n 60 --seed 7000 --tool $TOOL --out datasets/raw_dagger_${TOOL} > experiments/E61b_dagger_${TOOL}.log 2>&1
echo "[$(date +%H:%M)] 3) LeRobot 데이터셋 변환"
rm -rf datasets/weldbot/fillet_sim_${TOOL}
$D $PY scripts/to_lerobot.py --raw datasets/raw_${TOOL},datasets/raw_dagger_${TOOL} --repo weldbot/fillet_sim_${TOOL} --time-feature --seam-feature > experiments/E61b_convert_${TOOL}.log 2>&1
echo "[$(date +%H:%M)] 4) 미세조정 6k"
INIT=$INIT REPO=weldbot/fillet_sim_${TOOL} STEPS=6000 OUT=$OUT scripts/train_act_finetune.sh > experiments/E61b_train_${TOOL}.log 2>&1
echo "[$(date +%H:%M)] 5) 평가"
$D $PY scripts/eval_policy.py --ckpt $OUT/checkpoints/006000/pretrained_model --n 10 --tool $TOOL --out experiments/E61b_act_${TOOL}.json > experiments/E61b_eval_${TOOL}.log 2>&1
$D $PY scripts/eval_policy.py --ckpt $OUT/checkpoints/006000/pretrained_model --n 10 --tool mock_torch --out experiments/E61b_act_${TOOL}_on_mock.json > experiments/E61b_eval_${TOOL}_on_mock.log 2>&1
echo "[$(date +%H:%M)] 완료"
