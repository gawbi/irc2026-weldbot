#!/usr/bin/env bash
# Isaac Sim 6.2 trial; the existing 5.1 environment and launcher stay available.
set -euo pipefail
cd "$(dirname "$0")/.."
isaac62_python="$PWD/.venv-isaacsim62/bin/python"
"$isaac62_python" -c 'from importlib.metadata import version; assert version("isaacsim")=="6.2.0.0", "Isaac Sim 6.2 required"'
demo_args=()
if [[ -f outputs/sim_web_demo_20261102/episode_000.json ]]; then
  demo_args=(--demo-plan outputs/sim_web_demo_20261102/episode_000.json)
fi
systemd-run --user --collect --unit=wang-isaac62 \
  --property="WorkingDirectory=$PWD" \
  --property=MemoryAccounting=yes --property=MemoryHigh=8G \
  --property=MemoryMax=10G --property=MemorySwapMax=512M \
  --property=CPUQuota=400% --property=Nice=10 --property=TimeoutStopSec=10s \
  --property="RuntimeMaxSec=${WELDBOT_ISAAC62_RUNTIME_LIMIT:-infinity}" \
  --setenv=OMNI_KIT_ACCEPT_EULA=YES --setenv=DISPLAY= --setenv=WAYLAND_DISPLAY= \
  --setenv=PYTHONUNBUFFERED=1 \
  --setenv=OMP_NUM_THREADS=1 --setenv=OPENBLAS_NUM_THREADS=1 --setenv=MKL_NUM_THREADS=1 \
  "$isaac62_python" scripts/collect_sim_demonstrations.py \
  --preview-only --simulation-only --preview-fps 2 --experience "$PWD/config/isaac62/weldbot.kit" \
  --output "$PWD/outputs/isaac62_live_$(date +%Y%m%d_%H%M%S)" "${demo_args[@]}" "$@"
