#!/usr/bin/env bash
# 통합 2차: corner3 점 순서를 T판과 같게(k0 = 오른쪽 끝) 바꾼 라벨로, 1차 통합 모델에서 이어 30 에포크.
set -euo pipefail
cd "$(dirname "$0")"
PY=/data/danny/envs/lerobot060/bin/python
export PYTHONPATH=/data/danny/irc2026_c3yolo/yolo_runtime YOLO_OFFLINE=1
exec $PY train.py --view top --data dataset --model init_seam2_v1.pt --epochs ${EPOCHS:-30} --batch 32 --workers 8 --kobj 4.0 --lr0 0.005 --patience 0 --project outputs --name seam2b_top
