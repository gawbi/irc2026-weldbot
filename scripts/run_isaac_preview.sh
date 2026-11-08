#!/usr/bin/env bash
# Isolated live viewer: cap memory so a viewer cannot exhaust desktop RAM.
set -euo pipefail
cd "$(dirname "$0")/.."
isaac_version="${WELDBOT_ISAAC_VERSION:-$(python3 -c 'import json,pathlib; p=pathlib.Path("config/isaac_runtime.json"); print(json.loads(p.read_text())["version"] if p.exists() else "5.1")')}"
runtime_args=()
runtime_env=()
case "$isaac_version" in
  6.2|6.2.0.0)
    isaac_python="$PWD/.venv-isaacsim62/bin/python"
    runtime_args=(--simulation-only --experience "$PWD/config/isaac62/weldbot.kit" --preview-fps 2)
    runtime_env=(--setenv=DISPLAY= --setenv=WAYLAND_DISPLAY= --setenv=PYTHONUNBUFFERED=1)
    ;;
  5.1|5.1.0.0) isaac_python="$PWD/.venv-isaacsim/bin/python" ;;
  *) echo "Unsupported Isaac runtime: $isaac_version" >&2; exit 2 ;;
esac
demo_args=()
demo_plan="$(python3 -c 'from weldbot.laser_tool import preview_plan; p=preview_plan(); print(p or "")')"
if [[ -n "$demo_plan" ]]; then
  demo_args=(--demo-plan "$demo_plan")
fi

systemd-run --user --collect --unit=wang-isaac \
  --property="WorkingDirectory=$PWD" \
  --property=MemoryAccounting=yes --property=MemoryHigh=8G \
  --property=MemoryMax=10G --property=MemorySwapMax=512M \
  --property=CPUQuota=400% --property=Nice=10 \
  --property=TimeoutStopSec=10s \
  --property="RuntimeMaxSec=${WELDBOT_ISAAC_RUNTIME_LIMIT:-${WELDBOT_ISAAC62_RUNTIME_LIMIT:-infinity}}" \
  --setenv=OMNI_KIT_ACCEPT_EULA=YES \
  --setenv=OMP_NUM_THREADS=1 --setenv=OPENBLAS_NUM_THREADS=1 --setenv=MKL_NUM_THREADS=1 \
  "${runtime_env[@]}" "$isaac_python" scripts/collect_sim_demonstrations.py \
  --preview-only --output "$PWD/outputs/isaac_live_$(date +%Y%m%d_%H%M%S)" "${runtime_args[@]}" "${demo_args[@]}" "$@"
