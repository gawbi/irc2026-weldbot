#!/usr/bin/env bash
# corner3 상단 용접선 YOLO-pose 학습(3090 Ti). irc2026-donghee 에서 만든 묶음: seamdet/c3photo_data.py build.
#   bash run.sh            # 설치(처음 한 번) + 학습, 로그 train.log
# 기존 conda/venv 는 바꾸지 않는다: lerobot060 의 torch 를 쓰고 Ultralytics 는 ./yolo_runtime 에만 설치.
set -euo pipefail
cd "$(dirname "$0")"
PY=/data/danny/envs/lerobot060/bin/python
if [ ! -d yolo_runtime/ultralytics ]; then
  $PY -m pip install -q --target yolo_runtime --no-deps ultralytics==8.4.190 ultralytics-thop==2.2.4 \
    polars polars-runtime-32 matplotlib contourpy cycler fonttools kiwisolver pyparsing scipy
fi
# data.yaml 의 path 를 이 컴퓨터 절대 경로로
sed -i "s|^path: .*|path: $PWD/dataset/top|" dataset/top/data.yaml
export PYTHONPATH="$PWD/yolo_runtime" YOLO_OFFLINE=1
exec $PY train.py --view top --data dataset --model yolo11n-pose.pt --epochs ${EPOCHS:-150} --batch ${BATCH:-32} \
  --workers 8 --kobj 4.0 --patience 0 --project outputs --name corner3_top
