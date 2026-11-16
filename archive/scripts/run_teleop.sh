#!/usr/bin/env bash
# 11-06: 용접 손놀림을 바로 따르도록 속도 제한 없음, 60 Hz. 램프(1°/프레임 × 4 s = 240°)가 시작 자세 차이를 먼저 메우고,
# 이후 run-step 30°는 통신 오류로 튄 목표만 거른다(루프 작업 약 5 ms, E90 이후 실측).
# 11-08: E90 저속 프로필 삭제. 그리퍼가 보정 범위 바로 밖이면 시작 시 범위 안으로 옮긴다(weldbot/teleop_setup.py).
set -euo pipefail
cd "$(dirname "$0")/.."
teleop_stamp="$(TZ=Asia/Seoul date +%Y%m%d_%H%M%S)"
exec .venv/bin/python scripts/teleop_bridge.py --fps 60 --max-step 1 --ramp-s 4 --run-step 30 \
  --record "outputs/teleop_${teleop_stamp}.jsonl" "$@"
