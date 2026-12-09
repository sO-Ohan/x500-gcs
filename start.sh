#!/usr/bin/env bash
# One-command launcher (Linux / macOS):  ./start.sh   ->  http://127.0.0.1:8765
set -e
cd "$(dirname "$0")"
[ -d backend/.venv ] || { python3 -m venv backend/.venv && backend/.venv/bin/pip -q install -r backend/requirements.txt; }
if [ ! -d frontend/dist ]; then (cd frontend && npm install --no-audit --no-fund && npm run build); fi
echo "X500 GCS -> http://127.0.0.1:${GCS_PORT:-8765}   (Ctrl-C to stop)"
cd backend && exec .venv/bin/uvicorn gcs.server:app --host "${GCS_HOST:-127.0.0.1}" --port "${GCS_PORT:-8765}"
