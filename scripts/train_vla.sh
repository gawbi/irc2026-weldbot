#!/usr/bin/env bash
# E76: 다중 작업·다중 위치 데이터(weldbot/weld_multi)로 정책 학습 (LeRobot 0.5.2, Thor GPU, 도커).
#   POLICY=act|smolvla|pi05|diffusion STEPS=20000 BATCH=32 scripts/train_vla.sh
# act/diffusion = 언어 없음(영상+상태) 기준선, smolvla/pi05 = 사전학습 VLA 미세조정(언어 지시 사용).
set -e
cd "$(dirname "$0")/.."
POLICY=${POLICY:-smolvla}
REPO=${REPO:-weldbot/weld_multi}
OUT=${OUT:-outputs/vla_${POLICY}}
rm -rf "$OUT"
COMMON=(--dataset.repo_id=$REPO --dataset.root=/workspace/IRC2026/datasets/$REPO --policy.device=cuda --policy.push_to_hub=false
        --steps=${STEPS:-20000} --num_workers=8 --save_freq=${SAVE:-5000} --log_freq=100 --eval_freq=0 --wandb.enable=false
        --output_dir=/workspace/IRC2026/$OUT --job_name=vla_${POLICY})
case $POLICY in
  act)       ARGS=(--policy.type=act --policy.chunk_size=50 --policy.n_action_steps=1 --policy.temporal_ensemble_coeff=0.01 --batch_size=${BATCH:-32}) ;;
  diffusion) ARGS=(--policy.type=diffusion --batch_size=${BATCH:-64}) ;;
  smolvla)   ARGS=(--policy.path=lerobot/smolvla_base --batch_size=${BATCH:-32}
                   --rename_map='{"observation.images.front": "observation.images.camera1", "observation.images.wrist": "observation.images.camera2"}') ;;
  pi05)      ARGS=(--policy.path=/workspace/IRC2026/models/pi05_base_local --policy.dtype=bfloat16 --policy.train_expert_only=true
                   --rename_map='{"observation.images.front": "observation.images.base_0_rgb", "observation.images.wrist": "observation.images.left_wrist_0_rgb"}'
                   --policy.freeze_vision_encoder=true --policy.gradient_checkpointing=true --batch_size=${BATCH:-16}) ;;
  *) echo "unknown POLICY"; exit 1 ;;
esac
# HF 토큰은 lerobot_docker.sh 가 파일 마운트(HF_TOKEN_PATH)로 전달
exec scripts/lerobot_docker.sh lerobot-train "${COMMON[@]}" "${ARGS[@]}"
