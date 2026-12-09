#!/usr/bin/env bash
# Copy the RTK relay to the Pi and (re)start it.   ./deploy_pi.sh [pi-address]      default 192.168.1.200 (the Bullet network)
# Needs the companion venv from companion/install_pi.sh on the Pi (pymavlink + pyserial). The relay needs x500-bridge running.
set -euo pipefail
cd "$(dirname "$0")"
PI="${1:-192.168.1.200}"
ssh -o ConnectTimeout=5 "pi@$PI" 'mkdir -p ~/x500-companion/rtk'
rsync -a rtcm3.py pi_relay.py x500-rtk.service "pi@$PI:x500-companion/rtk/"
ssh "pi@$PI" 'sudo cp ~/x500-companion/rtk/x500-rtk.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable --now x500-rtk && sleep 2 && systemctl is-active x500-rtk && journalctl -u x500-rtk -n 5 --no-pager'
