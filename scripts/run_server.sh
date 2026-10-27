#!/usr/bin/env bash
# WeldBot 제어 서버 (디지털 트윈 + 실기 + 에이전트 API + 웹 UI)  →  http://<thor-ip>:8765
cd "$(dirname "$0")/.."
# 작은 행렬 연산 위주라 BLAS/OMP 멀티스레드는 스핀 오버헤드만 큼(E18: 대기 CPU 429%, 계획 39 s → 수정 후 측정)
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
exec .venv/bin/uvicorn weldbot.server:app --host 0.0.0.0 --port "${PORT:-8765}"
