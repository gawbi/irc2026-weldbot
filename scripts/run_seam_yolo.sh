#!/usr/bin/env bash
# 용접선 YOLO 보기(보기 전용): http://127.0.0.1:8792. 상단·손목 직선 + 가림(파랑→빨강), 손목 라벨 탭.
# 카메라 퍼블리셔(5558)를 구독만 하고 녹화·실행 GUI(8780)·관제(8790)는 건드리지 않는다. 다시 실행하면 재시작(새 모델 반영).
#   bash scripts/run_seam_yolo.sh          # 시작
#   bash scripts/run_seam_yolo.sh stop     # 끄기
set -euo pipefail
cd "$(dirname "$0")/.."
systemctl --user stop weldbot-seam-yolo 2>/dev/null || true
if [[ "${1:-}" == stop ]]; then exit 0; fi
systemd-run --user --collect --unit=weldbot-seam-yolo --property=WorkingDirectory="$PWD" \
  --setenv=PYTHONPATH="$PWD/outputs/yolo_runtime" --setenv=YOLO_OFFLINE=1 \
  "$PWD/.venv/bin/python" scripts/seam_yolo_view.py serve "$@"   # 예: --weights-top outputs/seamdet/seam2b_top/weights/last.pt
port="${WELDBOT_SEAM_YOLO_PORT:-8792}"
for _ in $(seq 60); do curl -sf -o /dev/null "http://127.0.0.1:$port/" && break; sleep 0.5; done
echo "용접선 YOLO: http://127.0.0.1:$port"
