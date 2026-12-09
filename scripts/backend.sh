#!/usr/bin/env bash
# start|stop|restart|status for the GCS backend (pidfile based, so it never kills the wrong process)
cd "$(dirname "$0")/../backend" || exit 1
PID=.gcs.pid; LOG=${GCS_LOG:-.gcs.log}
stop() { [ -f $PID ] && kill "$(cat $PID)" 2>/dev/null; rm -f $PID; sleep 1; }
start() { setsid nohup .venv/bin/uvicorn gcs.server:app --host "${GCS_HOST:-127.0.0.1}" --port "${GCS_PORT:-8765}" > "$LOG" 2>&1 & echo $! > $PID; }
case "${1:-status}" in
  start) start ;; stop) stop ;; restart) stop; start ;;
  status) [ -f $PID ] && kill -0 "$(cat $PID)" 2>/dev/null && echo "running pid $(cat $PID)" || echo stopped ;;
esac
