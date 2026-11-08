#!/usr/bin/env bash
# One USB reader shared by all web/model subscribers; no servo access.
set -euo pipefail
cd "$(dirname "$0")/.."
if systemctl --user is-active --quiet wang-cameras; then exit 0; fi
systemd-run --user --collect --unit=wang-cameras \
  --property="WorkingDirectory=$PWD" --property=MemoryMax=768M --property=CPUQuota=100% \
  --setenv=OMP_NUM_THREADS=1 --setenv=OPENBLAS_NUM_THREADS=1 --setenv=MKL_NUM_THREADS=1 \
  "$PWD/.venv/bin/python" scripts/camera_zmq.py pub
