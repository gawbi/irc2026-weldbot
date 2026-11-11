#!/usr/bin/env bash
# LeRobot 녹화·실행 웹 GUI: http://127.0.0.1:8780 (카메라 화면 8770 포함). 다시 실행하면 GUI만 재시작.
#   bash scripts/run_lerobot_gui.sh          # 시작
#   bash scripts/run_lerobot_gui.sh stop     # GUI 끄기 (카메라는 유지)
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ "${1:-}" == stop ]]; then systemctl --user stop weldbot-lerobot-gui 2>/dev/null || true; exit 0; fi
bash scripts/run_camera_publisher.sh
systemctl --user is-active --quiet weldbot-camera-web || \
  systemd-run --user --collect --unit=weldbot-camera-web --property=WorkingDirectory="$PWD" \
    "$PWD/.venv/bin/python" scripts/camera_zmq.py web
systemctl --user stop weldbot-lerobot-gui 2>/dev/null || true
env_args=()
for v in DISPLAY XAUTHORITY WAYLAND_DISPLAY XDG_RUNTIME_DIR; do
  [[ -n "${!v:-}" ]] && env_args+=("--setenv=$v=${!v}")
done
systemd-run --user --collect --unit=weldbot-lerobot-gui --property=WorkingDirectory="$PWD" "${env_args[@]}" \
  "$PWD/.venv/bin/python" scripts/lerobot_gui.py
for _ in $(seq 30); do curl -sf -o /dev/null http://127.0.0.1:8780/ && break; sleep 0.3; done
echo "GUI: http://127.0.0.1:8780"
command -v xdg-open >/dev/null && [[ -n "${DISPLAY:-}" ]] && xdg-open http://127.0.0.1:8780 >/dev/null 2>&1 || true
