#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export WELDBOT_BACKEND_URL="${WELDBOT_BACKEND_URL:-http://127.0.0.1:8765}"
# Bring up the shared camera reader when a configured USB camera is attached.
if [[ "${WELDBOT_CAMERA_TRANSPORT:-zmq}" == zmq ]] && python3 -c 'import json,pathlib; c=json.loads(pathlib.Path("config/camera_sources.json").read_text()); raise SystemExit(0 if any(pathlib.Path(c[r]["device"]).exists() for r in ("top","wrist","front") if r in c) else 1)'; then
  bash scripts/run_camera_publisher.sh
fi
# Separate Flask frontend; reuses the existing backend instead of opening motors twice.
exec .venv/bin/gunicorn 'weldbot.flask_frontend:create_app()' \
  --bind "${FLASK_HOST:-0.0.0.0}:${FLASK_PORT:-5000}" \
  --workers 1 --threads 16 --timeout 180 --access-logfile -
