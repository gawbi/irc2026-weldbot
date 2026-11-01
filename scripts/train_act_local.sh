#!/usr/bin/env bash
# Local ACT baseline for the newly collected camera/teleop dataset.
set -euo pipefail
cd "$(dirname "$0")/.."
: "${DATASET_ROOT:?Set DATASET_ROOT to the verified LeRobot dataset directory}"
: "${DATASET_REPO:?Set DATASET_REPO to its repo_id}"
act_run_stamp="$(TZ=Asia/Seoul date +%Y%m%d_%H%M%S)"
act_output="${ACT_OUTPUT:-outputs/act_real_${act_run_stamp}}"
if [[ -e "$act_output" ]]; then
  echo "Output already exists: $act_output. Choose a new ACT_OUTPUT." >&2
  exit 1
fi
if [[ ! -f "$DATASET_ROOT/meta/info.json" ]]; then
  echo "LeRobot metadata missing: $DATASET_ROOT/meta/info.json" >&2
  exit 1
fi
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
exec .venv/bin/lerobot-train \
  --dataset.repo_id="$DATASET_REPO" --dataset.root="$DATASET_ROOT" \
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false \
  --policy.chunk_size=30 --policy.n_action_steps=1 --policy.temporal_ensemble_coeff=0.01 \
  --batch_size="${BATCH:-4}" --steps="${STEPS:-20000}" --num_workers=2 \
  --save_freq="${SAVE:-2000}" --log_freq=100 --env_eval_freq=0 --wandb.enable=false \
  --output_dir="$act_output" --job_name=act_real_welding
