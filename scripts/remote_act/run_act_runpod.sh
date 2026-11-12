#!/usr/bin/env bash
# RunPod(A100 80 GB, 11-12)에서 ACT 학습. HF 토큰은 Pod에 올리지 않는다 → 업로드 없음, 체크포인트는 노트북이
# Jupyter /files/ 로 받아 온다(README "RunPod"). /root/irc2026_act 에 이 파일을 두고:
#   NAME=act_real_corner3_v4_cut_100k DATASET=real_corner3_v4_cut nohup setsid bash run_act_runpod.sh > /dev/null 2>&1 &
# 설정은 run_act_3090.sh 와 같다(batch 8, chunk 100, n_action_steps 100, seed 1000, 100k / 10k 저장) — 비교가 되게.
# 이어 학습: RESUME=1 로 같은 명령.
set -euo pipefail
NAME=${NAME:?}; DATASET=${DATASET:?}
STEPS=${STEPS:-100000}; SAVE=${SAVE:-10000}; RESUME=${RESUME:-0}
BASE=${BASE:-/root/irc2026_act}
ENV=${ENV:-$BASE/.venv}; OUTS=${OUTS:-$BASE/outputs}; DATA=${DATA:-$BASE/datasets}
BATCH=${BATCH:-8}; WORKERS=${WORKERS:-12}
mkdir -p "$OUTS"
OUT=$OUTS/$NAME
if [[ $RESUME == 1 ]]; then
  args=(--config_path="$OUT/checkpoints/last/pretrained_model/train_config.json" --resume=true)
else
  [[ -e $OUT ]] && { echo "$OUT 이 이미 있음 — 이어 학습은 RESUME=1" >&2; exit 1; }
  args=(--dataset.repo_id="weldbot/$DATASET" --dataset.root="$DATA/$DATASET"
        --dataset.video_backend=pyav
        --policy.type=act --policy.device=cuda --policy.push_to_hub=false
        --policy.chunk_size=100 --policy.n_action_steps=100
        --batch_size="$BATCH" --steps="$STEPS" --save_freq="$SAVE" --num_workers="$WORKERS" --seed=1000 --log_freq=100
        --output_dir="$OUT" --job_name="$NAME" --wandb.enable=false)
fi
"$ENV/bin/lerobot-train" "${args[@]}" >> "$OUTS/$NAME.log" 2>&1 &
TRAIN=$!
echo "$TRAIN" > "$OUTS/$NAME.pid"
code=0; wait "$TRAIN" || code=$?
echo "$(date '+%m-%d %H:%M:%S') lerobot-train 종료 코드 $code" >> "$OUTS/$NAME.log"
