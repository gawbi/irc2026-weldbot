#!/usr/bin/env bash
# E61: 학습 정책(ACT v6)과 계획기(전문가)를 공구(용접봉) 치수별로 평가 — 재학습 없이 일반화되는가?
cd "$(dirname "$0")/.."
for tool in mock_torch mig_mini smaw_26 smaw_32; do
  scripts/lerobot_docker.sh env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026 \
    python scripts/eval_policy.py --ckpt outputs/act_weld_v6/checkpoints/006000/pretrained_model --n 10 \
    --tool $tool --out experiments/E61_act_v6_${tool}.json > experiments/E61_act_v6_${tool}.log 2>&1
  scripts/lerobot_docker.sh env PYTHONPATH=/workspace/IRC2026/.docker_pylib:/workspace/IRC2026 \
    python scripts/eval_policy.py --expert --n 10 --tool $tool --out experiments/E61_expert_${tool}.json > experiments/E61_expert_${tool}.log 2>&1
  echo "$tool done $(date +%H:%M)"
done
