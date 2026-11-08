#!/usr/bin/env bash
# Start only after aligning leader/follower poses and clearing the workspace.
set -euo pipefail
cd "$(dirname "$0")/.."
systemd-run --user --collect --unit=wang-teleop \
  --property="WorkingDirectory=$PWD" --property=TimeoutStopSec=15 \
  --property=Restart=no \
  --setenv=OMP_NUM_THREADS=1 --setenv=OPENBLAS_NUM_THREADS=1 --setenv=MKL_NUM_THREADS=1 \
  /bin/bash "$PWD/scripts/run_teleop.sh" "$@"
