# X500 Ground Station

A cross-platform (Linux / macOS / Windows) web ground station built specifically for this drone:
**Holybro X500 V1 · Pixhawk 6C (ArduCopter 4.7) · T-Motor V3115 KV400 · 10.5" 3-blade · AT75A ESC · 6S · M9N · MTF-01P**.

* Python backend (FastAPI + pymavlink) talks MAVLink over USB/serial and pushes telemetry over a WebSocket.
* Browser frontend (Vite + three.js) shows your real airframe in 3D, driven by live attitude and motor outputs.
* No MAVLink/serial access from the browser itself, so it works in any browser.

## Run
```bash
./start.sh            # Linux/macOS  (start.bat on Windows)  ->  http://127.0.0.1:8765
```
Dev mode: `scripts/backend.sh start` and `cd frontend && npm run dev` (http://127.0.0.1:5173, proxies to the backend).
`GCS_DEVICE=/dev/ttyACM0` overrides the serial port (default: auto-detect the Pixhawk 6C).

## What is inside
| Page | What it does |
|---|---|
| Link button (top) | one button that always answers "is the Pixhawk connected?": port picker, connect/disconnect, firmware, heartbeat age; next to it mode / armed / battery / GPS |
| Fly | the 3D airframe live (attitude, motor spin), flight-mode rack with every ArduCopter mode (greyed with the reason when GPS/flow is missing, confirmation for Flip/AutoTune/Throw), arming readiness, power / navigation / sensor strips, attitude indicator, message tape |
| Setup | 10 guided steps. Accelerometer and compass play a looping 3D demonstration of the exact motion (six poses with a gravity arrow; six faces each with one slow full turn and a spin arrow), mirrored in a caption on the 3D view; plus motors & props, level/gyro, battery & failsafe, GPS/flow/range, radio & modes, ESC calibration, pre-flight check |
| Map | satellite imagery with labels (Esri), terrain and street layers; airport rings (red 5 km / amber 8 km, advisory, from OurAirports) with a nearest-airport readout; optional OpenAIP key for official colored airspace; geofence (max/min altitude, circle, drawn polygon uploaded over the MAVLink fence protocol, breach action); local waypoint plan with `.waypoints` export |
| Drone | researched hardware and the recommended parameter stages with diff + apply (backup first, verified read-back) |
| Params | all 1053 params with ArduPilot descriptions/ranges, search, edit, diff vs backups, import/export |
| Link | autopilot messages and a MAVLink message-rate inspector |

Preview without a drone: open `http://127.0.0.1:8765/?demo` (synthetic telemetry).

## Safety design
* Motor tests: backend refuses unless disarmed, `props_off: true` is sent (UI requires typing `NO PROPS` + two checkboxes), throttle <= 20 %, <= 10 s, and the UI only enables it with battery power present.
* ESC calibration: same gate, plus the backend refuses if a battery is detected.
* Arming from the GCS: type `ARM` + confirm. No force-arm is exposed.
* Every profile apply saves a full parameter backup first and reads each value back.
* Optical flow as position source needs a typed confirmation after the tilt test.

## Layout
```
backend/gcs/link.py      MAVLink thread, snapshot, params, calibrations
backend/gcs/server.py    REST + WebSocket
backend/gcs/profile.py   profile diff/apply/backups
backend/data/apm.pdef.json  ArduCopter parameter metadata
frontend/src/viewer3d.js 3D airframe        frontend/src/views/*  pages
profile/x500_v3115_6s.json  researched hardware + parameter stages
profile/backups/*.param     parameter snapshots   profile/changelog.jsonl  every change made
scripts/split_model.py   CAD -> frame mesh      scripts/backup_params.py CLI backup
docs/RESEARCH.md         sources, bench findings, what was changed and why
```

## Phone / other devices (view-only) and the Raspberry Pi link
* The Pixhawk is plugged into the Pi, so the GCS reaches it over Wi-Fi: the Pi runs `x500-bridge` (systemd, a plain serial<->TCP pass-through on port 5760,
  only the laptop's IP may connect). In the GUI: Link button -> **Raspberry Pi bridge (Wi-Fi)** -> Connect. (`profile/endpoints.json` lists it.)
* `scripts/lan.sh` restarts the GCS listening on the network and prints the phone address: `http://<laptop-ip>:8765/?key=<key>`.
  Network clients need the key (`profile/.lan-key`) and are **read-only**: every command (arm, motors, parameters...) is refused with 403 unless you start with `GCS_LAN_CONTROL=1`.
* The companion computer's mission messages ("C: TAKEOFF", "C: SEARCH", ...) appear in the Messages panel.

## Radio / ELRS power switch (dashboard: "Radio · ELRS receiver")
Buttons: **Receiver off / on / Reset (off 2 s, on)** power-cycle the ELRS receiver so it connects to the Boxer again. They are refused while the drone is armed.
The receiver gets its 5 V straight from the Pixhawk's TELEM2 pin, so software alone cannot switch it. Add a switch in its 5 V (red) wire, driven by a free autopilot AUX pin:
1. Switch: a logic-level N-MOSFET module (3.3 V gate) or a small relay module, in the receiver's 5 V line (high side). The receiver's ground stays connected.
2. Control wire: Pixhawk 6C AUX OUT 6 (pin 55) to the switch input, plus a common ground.
3. Parameters (disarmed): `SERVO14_FUNCTION = -1` (GPIO), `RELAY1_FUNCTION = 1`, `RELAY1_PIN = 55`; if the receiver is OFF when the relay is "on", set `RELAY1_INVERTED = 1` (check on the bench).
4. The GUI sends MAV_CMD_DO_SET_RELAY (relay 0). With no switch configured the buttons stay disabled and say why.

## Link failover: Pi bridge -> SiK radio -> back (profile/endpoints.json)
The ground station connects at start-up to the endpoint with `"role": "primary", "auto": true` (the Pi bridge). If the link is lost for 6 s it switches to the endpoint with `"role": "backup"` (the SiK ground radio, 57600 baud), and every 10 s checks whether the primary answers again and goes back to it. Tested by stopping the Pi bridge: switched to the SiK in about 8 s and back in about 5 s after the bridge returned.
While on the SiK radio the data is slower, and the Pi-only panels (camera, lidar, Pi power) are offline. The Pi's mission program does not depend on this link at all.
