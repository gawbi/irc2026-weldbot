#!/usr/bin/env bash
# 3090 Ti 에서 ACT 학습 + SAVE 스텝마다 체크포인트를 HF 에 올림. /data/danny/irc2026_act 에 이 폴더를 복사해서 실행:
#   NAME=act_real_tplate_v4_100k DATASET=real_tplate_v4 REPO=danny1002/act_real_tplate_v4 \
#     nohup setsid bash run_act_3090.sh > /dev/null 2>&1 &
# 설정은 3090 act_real_tplate_v1_100k(11-11)와 같다: batch 8, chunk 100, n_action_steps 100, lr 1e-5, resnet18, seed 1000.
# HF 에서 이어 학습: RESUME_HUB=danny1002/act_... (그 저장소의 가장 큰 checkpoints/<step>, 업로드도 --full)
# 이어 학습(꺼졌을 때): RESUME=1 로 같은 명령 — checkpoints/last 에서 이어 가고, 업로더는 올린 step 을 건너뛴다.
# 다른 컴퓨터: ENV(lerobot 환경), OUTS(결과), DATA(데이터셋 상위 폴더), BATCH, WORKERS 를 바꿔서 같은 스크립트를 쓴다(README).
#
# 검증 분리·영상 변형 (11-13, README "검증"):
#   VAL_SPLIT=splits/real_tplate_v4.json VAL_NAME=pos1   학습에서 검증 에피소드를 빼고(--dataset.episodes), 체크포인트마다
#       val_watch.py 가 뺀 에피소드로 오차를 재서 <OUT>/val.jsonl 에 적는다. LPO 는 VAL_NAME=lpo VAL_PARTS=val_seen,val_unseen.
#       VAL_DEVICE=cpu: 학습 GPU 메모리가 빠듯한 컴퓨터(OMEN 8 GB).
#       VAL_WATCH=0: 이 컴퓨터에서는 검증을 안 돌림(3090 은 학습만 — 11-13 사용자 요청). 그때는 노트북의
#       scripts/val_pull_hf.py 가 HF 에 올라온 체크포인트를 받아서 잰다.
#   AUG=1   가벼운 영상 변형(aug_light.json: 밝기·대비·색·선명도·흐림·잡음·작은 가림, 이동·회전 없음).
#   UPLOAD=0   HF 에 안 올림(실험용 학습). 이때 REPO 는 없어도 된다.
set -euo pipefail
NAME=${NAME:?}; DATASET=${DATASET:?}
STEPS=${STEPS:-100000}; SAVE=${SAVE:-10000}; RESUME=${RESUME:-0}
UPLOAD=${UPLOAD:-1}; AUG=${AUG:-0}
VAL_SPLIT=${VAL_SPLIT:-}; VAL_NAME=${VAL_NAME:-pos1}; VAL_PARTS=${VAL_PARTS:-val}
VAL_DEVICE=${VAL_DEVICE:-cuda}; VAL_SUITE=${VAL_SUITE:-mini}; VAL_WATCH=${VAL_WATCH:-1}
if [[ $UPLOAD == 1 ]]; then REPO=${REPO:?}; else REPO=${REPO:-}; fi
HERE=$(cd "$(dirname "$0")" && pwd)
ENV=${ENV:-/data/danny/envs/lerobot060}
OUTS=${OUTS:-/data/danny/outputs/irc2026}
DATA=${DATA:-/data/danny/datasets/irc2026}
BATCH=${BATCH:-8}; WORKERS=${WORKERS:-8}
mkdir -p "$OUTS"
OUT=$OUTS/$NAME
[[ -n $VAL_SPLIT && $VAL_SPLIT != /* ]] && VAL_SPLIT=$HERE/$VAL_SPLIT
# W&B 끔: 3090 에 wandb 키가 없고, lerobot 은 offline 모드에서도 wandb.login() 을 불러 키가 없으면 바로 멈춘다(11-12).
# 손실 등은 $OUTS/$NAME.log 에 남는다.
FULL=()
if [[ -n ${RESUME_HUB:-} ]]; then
  # HF 저장소의 checkpoints/<가장 큰 step> 에서 이어 학습(예: RunPod 에서 40k 까지 올린 것). 데이터·출력·worker 는 이 컴퓨터 것.
  [[ -e $OUT ]] && { echo "$OUT 이 이미 있음 — 그 폴더에서 이어 가려면 RESUME=1" >&2; exit 1; }
  HF_TOKEN=$(grep -E '^HF_TOKEN=' "$HERE/.env.hf" | cut -d= -f2- | tr -d "\"'"); export HF_TOKEN
  args=(--config_path="$RESUME_HUB" --resume=true --dataset.root="$DATA/$DATASET" --output_dir="$OUT"
        --num_workers="$WORKERS" --job_name="$NAME")
  FULL=(--full)
  # 이미 HF 에 있는 step 은 다시 올리지 않음
  mkdir -p "$OUT"
  "$ENV/bin/python" - "$RESUME_HUB" "$OUT/.hf_uploaded.json" <<'PY'
import json, re, sys
from huggingface_hub import HfApi
steps = sorted({int(m.group(1)) for f in HfApi().list_repo_files(sys.argv[1]) if (m := re.match(r"checkpoints/(\d{6})/", f))})
open(sys.argv[2], "w").write(json.dumps(steps))
PY
elif [[ $RESUME == 1 ]]; then
  args=(--config_path="$OUT/checkpoints/last/pretrained_model/train_config.json" --resume=true)
  [[ -n ${REPO_FULL:-} ]] && FULL=(--full)
else
  [[ -e $OUT ]] && { echo "$OUT 이 이미 있음 — 이어 학습은 RESUME=1" >&2; exit 1; }
  args=(--dataset.repo_id="danny1002/$DATASET" --dataset.root="$DATA/$DATASET"
        --dataset.video_backend=pyav
        --policy.type=act --policy.device=cuda --policy.push_to_hub=false
        --policy.chunk_size=100 --policy.n_action_steps=100
        --batch_size="$BATCH" --steps="$STEPS" --save_freq="$SAVE" --num_workers="$WORKERS" --seed=1000 --log_freq=100
        --output_dir="$OUT" --job_name="$NAME" --wandb.enable=false)
  if [[ -n $VAL_SPLIT ]]; then  # 검증 에피소드를 뺀 학습 목록(이 데이터셋 번호로 환산)
    EPISODES=$("$ENV/bin/python" "$HERE/eval_offline.py" --dataset-root "$DATA/$DATASET" --split "$VAL_SPLIT" \
               --name "$VAL_NAME" --part train --print-episodes)
    [[ $EPISODES == \[*\] ]] || { echo "학습 에피소드 목록을 못 구함: $EPISODES" >&2; exit 1; }
    args+=(--dataset.episodes="$EPISODES")
  fi
  if [[ $AUG == 1 ]]; then
    args+=(--dataset.image_transforms.enable=true --dataset.image_transforms.max_num_transforms=2
           --dataset.image_transforms.random_order=true
           --dataset.image_transforms.tfs="$(tr -d '\n' < "$HERE/aug_light.json")")
  fi
fi
"$ENV/bin/lerobot-train" "${args[@]}" >> "$OUTS/$NAME.log" 2>&1 &
TRAIN=$!
echo "$TRAIN" > "$OUTS/$NAME.pid"
UP=; VAL=
if [[ $UPLOAD == 1 ]]; then
  "$ENV/bin/python" "$HERE/upload_ckpts_hf.py" --run "$OUT" --repo "$REPO" --steps "$STEPS" --pid "$TRAIN" \
    --env "$HERE/.env.hf" "${FULL[@]}" >> "$OUTS/${NAME}_upload.log" 2>&1 &
  UP=$!
fi
if [[ -n $VAL_SPLIT && $VAL_WATCH == 1 ]]; then
  (cd "$HERE" && "$ENV/bin/python" val_watch.py --run "$OUT" --dataset-root "$DATA/$DATASET" --split "$VAL_SPLIT" \
    --name "$VAL_NAME" --parts "$VAL_PARTS" --steps "$STEPS" --pid "$TRAIN" --device "$VAL_DEVICE" --suite "$VAL_SUITE" \
    --threads 6 >> "$OUTS/${NAME}_val.log" 2>&1) &
  VAL=$!
fi
code=0; wait "$TRAIN" || code=$?
echo "$(date '+%m-%d %H:%M:%S') lerobot-train 종료 코드 $code" >> "$OUTS/$NAME.log"
[[ -n $UP ]] && { wait "$UP" || true; }
[[ -n $VAL ]] && { wait "$VAL" || true; }
exit 0
