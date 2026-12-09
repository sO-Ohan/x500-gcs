@echo off
rem Windows launcher: start.bat  ->  http://127.0.0.1:8765
cd /d %~dp0
if not exist backend\.venv ( python -m venv backend\.venv && backend\.venv\Scripts\pip install -q -r backend\requirements.txt )
if not exist frontend\dist ( pushd frontend && call npm install && call npm run build && popd )
echo X500 GCS at http://127.0.0.1:8765
cd backend && .venv\Scripts\uvicorn gcs.server:app --host 127.0.0.1 --port 8765
