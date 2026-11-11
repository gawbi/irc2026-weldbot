#!/usr/bin/env bash
# T판 직선 + corner3 V 통합 YOLO-pose(클래스 2개) 학습, 3090 Ti. 데이터: irc2026-donghee seamdet/combine_seam_data.py
#   bash run.sh   → outputs/seam2_top/weights/last.pt, 로그 train.log
# lerobot060 의 torch 를 쓰고 Ultralytics 는 irc2026_c3yolo/yolo_runtime(이미 설치) 을 빌려 씀. 기존 환경은 안 바꿈.
set -euo pipefail
cd "$(dirname "$0")"
PY=/data/danny/envs/lerobot060/bin/python
sed -i "s|^path: .*|path: $PWD/dataset/top|" dataset/top/data.yaml
export PYTHONPATH=/data/danny/irc2026_c3yolo/yolo_runtime YOLO_OFFLINE=1
exec $PY train.py --view top --data dataset --model init_tplate_clip2.pt --epochs ${EPOCHS:-60} --batch ${BATCH:-32} \
  --workers 8 --kobj 4.0 --lr0 0.005 --patience 0 --project outputs --name seam2_top
