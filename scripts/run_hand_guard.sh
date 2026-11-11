#!/usr/bin/env bash
# Hand watchdog on the shared top camera (scripts/hand_guard.py); no servo access.
# Needs the camera publisher (scripts/run_camera_publisher.sh) and .venv-guard (see hand_guard.py).
set -euo pipefail
cd "$(dirname "$0")/.."
if systemctl --user is-active --quiet wang-hand-guard; then exit 0; fi
[ -x .venv-guard/bin/python ] || { echo ".venv-guard 없음 — scripts/hand_guard.py 의 설치 방법 참고" >&2; exit 1; }
systemd-run --user --collect --unit=wang-hand-guard \
  --property="WorkingDirectory=$PWD" --property=MemoryMax=1G --property=CPUQuota=200% \
  --setenv=GLOG_minloglevel=2 \
  "$PWD/.venv-guard/bin/python" scripts/hand_guard.py "$@"
