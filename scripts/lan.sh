#!/usr/bin/env bash
# Start (or restart) the GCS so a PHONE or another laptop on the same Wi-Fi can VIEW it. View-only + access key.
# The Pixhawk is reached through the Raspberry Pi bridge (Link button -> "Raspberry Pi bridge").
cd "$(dirname "$0")/.." || exit 1
KEYF=profile/.lan-key
[ -s $KEYF ] || { openssl rand -hex 5 > $KEYF; chmod 600 $KEYF; }
KEY=$(cat $KEYF)
OLD=$(ss -ltnp 'sport = :8765' 2>/dev/null | grep -o 'pid=[0-9]*' | head -1 | cut -d= -f2)
[ -n "$OLD" ] && kill "$OLD" && sleep 2
cd backend || exit 1
GCS_HOST=0.0.0.0 GCS_LAN_KEY="$KEY" setsid nohup .venv/bin/uvicorn gcs.server:app --host 0.0.0.0 --port 8765 > .gcs.log 2>&1 < /dev/null &
sleep 3
IP=$(ip -4 route get 1.1.1.1 2>/dev/null | grep -o 'src [0-9.]*' | cut -d' ' -f2)
echo "laptop : http://127.0.0.1:8765/            (full control)"
echo "phone  : http://$IP:8765/?key=$KEY   (view only; open it once, the browser remembers the key)"
echo "to send commands from the network too (NOT while the battery is connected): GCS_LAN_CONTROL=1 scripts/lan.sh"
