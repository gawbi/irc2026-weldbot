#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export WELDBOT_BACKEND_URL="${WELDBOT_BACKEND_URL:-http://127.0.0.1:8765}"
# Separate Flask frontend; reuses the existing backend instead of opening motors twice.
exec .venv/bin/gunicorn 'weldbot.flask_frontend:create_app()' \
  --bind "${FLASK_HOST:-0.0.0.0}:${FLASK_PORT:-5000}" \
  --workers 1 --threads 16 --timeout 180 --access-logfile -
