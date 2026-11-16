#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
systemd-run --user --collect --unit=wang-sim-yolo \
  --property="WorkingDirectory=$PWD" \
  --property=MemoryAccounting=yes --property=MemoryHigh=2G \
  --property=MemoryMax=3G --property=MemorySwapMax=256M \
  --property=CPUQuota=200% --property=Nice=10 \
  --setenv=OMP_NUM_THREADS=2 --setenv=OPENBLAS_NUM_THREADS=1 --setenv=MKL_NUM_THREADS=2 \
  --setenv=CUDA_VISIBLE_DEVICES= \
  "$PWD/.venv/bin/python" scripts/sim_yolo_preview.py
