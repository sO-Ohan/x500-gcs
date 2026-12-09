#!/usr/bin/env bash
# Start / stop the companion WITH flying enabled, on the Pi. config.toml keeps flight_enabled=false: this makes a temporary copy.
#   tools/flight.sh start   - stops the sensor view, starts the mission program (--fly). It does nothing until YOU arm and flip CH7 to the middle.
#   tools/flight.sh stop    - stops it (the autopilot's watchdog then switches out of Guided within 1.5 s if it was flying) and deletes the copy
#   tools/flight.sh log     - follow the log
cd "$(dirname "$0")/.." || exit 1
PIDF=logs/flight.pid; TMP=flight.toml; mkdir -p logs
case "${1:-}" in
  start)
    [ -f $PIDF ] && kill -0 "$(cat $PIDF)" 2>/dev/null && { echo "already running (pid $(cat $PIDF))"; exit 1; }
    sudo systemctl stop x500-sensorview x500-companion 2>/dev/null
    sed 's/^flight_enabled *=.*/flight_enabled = true/' config.toml > $TMP
    grep -q '^flight_enabled = true' $TMP || { echo "could not enable flight in the temporary config"; rm -f $TMP; exit 1; }
    LOG=logs/flight-$(date +%Y%m%d-%H%M%S).log
    nohup ../.venv/bin/python -u -m x500c.main --fly --config $TMP > "$LOG" 2>&1 < /dev/null &
    echo $! > $PIDF; ln -sf "$(basename $LOG)" logs/flight-latest.log
    sleep 12; tail -n 12 "$LOG" | cut -c1-200; echo "---"; kill -0 "$(cat $PIDF)" 2>/dev/null && echo "RUNNING pid $(cat $PIDF): waiting for you. Arm (CH5), CH7 low, then CH7 middle to start." || echo "NOT RUNNING - see $LOG" ;;
  stop)
    if [ -f $PIDF ]; then P=$(cat $PIDF); kill "$P" 2>/dev/null
      for _ in $(seq 1 40); do kill -0 "$P" 2>/dev/null || break; sleep 0.25; done          # wait until it has really exited
      kill -0 "$P" 2>/dev/null && { kill -9 "$P"; sleep 1; }
    fi
    rm -f $PIDF $TMP; echo "stopped; flying is locked again (config.toml untouched)" ;;
  log) tail -f logs/flight-latest.log | cut -c1-220 ;;
  *) echo "usage: $0 start|stop|log" ;;
esac
