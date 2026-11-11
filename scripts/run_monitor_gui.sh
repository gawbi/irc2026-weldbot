#!/usr/bin/env bash
# WeldBot 관제 화면(보기 전용): http://127.0.0.1:8790. 다시 실행하면 이 화면만 재시작.
# 녹화·실행 GUI(8780), 카메라(8770·5558), 손 감시는 건드리지 않고 읽기만 한다.
#   bash scripts/run_monitor_gui.sh          # 시작
#   bash scripts/run_monitor_gui.sh stop     # 끄기
set -euo pipefail
cd "$(dirname "$0")/.."
systemctl --user stop weldbot-monitor-gui 2>/dev/null || true
if [[ "${1:-}" == stop ]]; then exit 0; fi
env_args=()
for v in WELDBOT_MONITOR_HOST WELDBOT_MONITOR_PORT; do
  [[ -n "${!v:-}" ]] && env_args+=("--setenv=$v=${!v}")
done
systemd-run --user --collect --unit=weldbot-monitor-gui --property=WorkingDirectory="$PWD" "${env_args[@]}" \
  "$PWD/.venv/bin/python" scripts/monitor_gui.py
port="${WELDBOT_MONITOR_PORT:-8790}"
for _ in $(seq 30); do curl -sf -o /dev/null "http://127.0.0.1:$port/" && break; sleep 0.3; done
echo "관제 화면: http://127.0.0.1:$port"
