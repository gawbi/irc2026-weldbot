#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ ! -x .venv-isaacsim/bin/python ]]; then
  echo 'Python 3.11 환경 .venv-isaacsim에 requirements-isaacsim.txt를 먼저 설치하세요.' >&2
  exit 1
fi
# Installing/running Isaac Sim requires NVIDIA Omniverse EULA acceptance.
# https://docs.omniverse.nvidia.com/platform/latest/common/NVIDIA_Omniverse_License_Agreement.html
export OMNI_KIT_ACCEPT_EULA=YES
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
exec .venv-isaacsim/bin/python scripts/isaac_twin.py "$@"
