#!/usr/bin/env bash
# WeldBot 제어 서버 (디지털 트윈 + 실기 + 에이전트 API + 웹 UI)  →  http://<thor-ip>:8765
cd "$(dirname "$0")/.."
# 작은 행렬 연산 위주라 BLAS/OMP 멀티스레드는 스핀 오버헤드만 큼(E18: 대기 CPU 429%, 계획 39 s → 수정 후 측정)
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
# USB는 퍼블리셔 하나만 열고 서버는 ZMQ로 구독한다. 이미 떠 있으면 포트 바인드 실패로 카메라를 열기 전에 끝난다.
if [ "${WELDBOT_CAMERA_TRANSPORT:-zmq}" != usb ]; then
  mkdir -p logs
  nohup .venv/bin/python scripts/camera_zmq.py pub >> logs/camera_zmq_pub.log 2>&1 &
fi
exec .venv/bin/uvicorn weldbot.server:app --host 0.0.0.0 --port "${PORT:-8765}"
