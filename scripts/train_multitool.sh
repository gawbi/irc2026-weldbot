#!/usr/bin/env bash
# E69: 공구 조건부 ACT — state 에 공구 길이를 넣고 여러 봉(135·150·170 mm) 데이터로 한 번 학습 → 본 적 없는 길이(180·200 mm)까지 평가.
set -e
cd "$(dirname "$0")/.."
D=scripts/lerobot_docker.sh
PY="env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026 python"
T=smaw_26
echo "[$(date +%H:%M)] 1) $T 시연 60 + DAgger 60"
[ -d datasets/raw_$T ] || OPENBLAS_NUM_THREADS=1 .venv/bin/python scripts/gen_demos.py --n 60 --workers 8 --seed 1000 --tool $T --out datasets/raw_$T | tail -2
[ -d datasets/raw_dagger_$T ] || $D env DAGGER_IDX0=700 DAGGER_STATS=experiments/E69_dagger_$T.json PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026 \
  python scripts/dagger_collect.py --ckpt outputs/act_weld_v6/checkpoints/006000/pretrained_model --n 60 --seed 7100 --tool $T --out datasets/raw_dagger_$T > experiments/E69_dagger_$T.log 2>&1
echo "[$(date +%H:%M)] 2) 변환(공구 길이 관측)"
rm -rf datasets/weldbot/fillet_sim_multitool
$D $PY scripts/to_lerobot.py --raw datasets/raw,datasets/raw_dagger,datasets/raw_dagger2,datasets/raw_mig_mini,datasets/raw_dagger_mig_mini,datasets/raw_$T,datasets/raw_dagger_$T \
  --repo weldbot/fillet_sim_multitool --time-feature --seam-feature \
  --tool-map datasets/raw=0.135,datasets/raw_dagger=0.135,datasets/raw_dagger2=0.135,datasets/raw_mig_mini=0.150,datasets/raw_dagger_mig_mini=0.150,datasets/raw_$T=0.170,datasets/raw_dagger_$T=0.170 \
  > experiments/E69_convert.log 2>&1
tail -1 experiments/E69_convert.log
echo "[$(date +%H:%M)] 3) 학습 15k(처음부터)"
OUT=outputs/act_weld_multitool REPO=weldbot/fillet_sim_multitool STEPS=15000 SAVE=5000 scripts/train_act.sh > experiments/E69_train.log 2>&1
echo "[$(date +%H:%M)] 4) 평가"
for tool in mock_torch mig_mini smaw_26 tig_filler_16 smaw_32; do
  $D $PY scripts/eval_policy.py --ckpt outputs/act_weld_multitool/checkpoints/015000/pretrained_model --n 10 --tool $tool \
    --out experiments/E69_multitool_$tool.json > experiments/E69_eval_$tool.log 2>&1
  echo "  $tool $(grep SUMMARY experiments/E69_eval_$tool.log | head -c 300)"
done
echo "[$(date +%H:%M)] 완료"
