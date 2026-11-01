#!/usr/bin/env bash
# E90: user-confirmed shoulder/elbow tracking. Preparation/data collection only.
set -euo pipefail
cd "$(dirname "$0")/.."
teleop_stamp="$(TZ=Asia/Seoul date +%Y%m%d_%H%M%S)"
exec .venv/bin/python scripts/teleop_bridge.py \
  --fps 30 --max-step 2 --ramp-s 3 --run-step 2 \
  --joint-step shoulder_lift=5 --joint-step elbow_flex=5 \
  --speed-deg-s 10 --gripper-percent-s 40 \
  --record "outputs/teleop_${teleop_stamp}.jsonl" "$@"
