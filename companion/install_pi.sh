#!/usr/bin/env bash
# One-time setup of the companion software on the Raspberry Pi 4 (Ubuntu 24.04). Safe to re-run.
# Does NOT enable any service and never flies anything.
set -euo pipefail
cd "$(dirname "$0")"
sudo apt-get update -qq
sudo apt-get install -y -qq python3-pip python3-venv v4l-utils usbutils rsync
sudo usermod -aG dialout,video "$USER"          # serial + camera access (log out/in once)
python3 -m venv ../.venv
../.venv/bin/pip install -q --upgrade pip
../.venv/bin/pip install -q -r requirements.txt
echo "installed. Next:  ../.venv/bin/python -m pytest -q tests   then   ../.venv/bin/python tools/fc_listen.py"
