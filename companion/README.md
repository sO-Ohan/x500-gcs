# X500 companion computer (Raspberry Pi 4, Ubuntu 24.04)

Lidar safety bubble + ArUco search-and-land mission, talking to ArduCopter 4.7 in **Guided** mode.
Everything is in `config.toml`. **Nothing here can move the drone unless you deliberately turn flying on** (see "Safety").

## What it does
**CH6** is your normal flight-mode switch (Stabilize / AltHold / Loiter / FlowHold ... exactly as before).
**CH7** is a 3-position switch:

| CH7 | meaning |
|---|---|
| LOW | off. Fly manually with CH6 as usual. |
| MIDDLE | **AUTONOMOUS**: the Pi switches the drone to Guided and runs the mission. |
| HIGH | **MANUAL TAKE-OVER / ABORT**: the autopilot itself jumps to FlowHold the instant you flip it (aux function 71), even if the Pi has crashed. The Pi stops sending anything. |

Dropping CH7 to LOW mid-mission also aborts: the Pi hands back whatever mode CH6 currently selects. Moving CH6 to another mode aborts too.
To start, CH7 must first be seen LOW and then MIDDLE (so a switch that was already in the middle at power-up never launches anything).

Mission (arm with CH5 first, as always, drone sitting on the lift-off marker 101):
1. CH7 -> MIDDLE. The Pi switches to Guided and takes off to 0.6 m, then holds **1.5 m** with the rangefinder (cm-level height).
2. Slow (0.3 m/s) **zig-zag** over the room: sweep a lane, step forward by one camera footprint (auto, ~1 m), sweep back... If the first pass finds nothing it turns round and sweeps back.
   The D415 looks **straight down**, so it sees a ~2.3 x 1.3 m patch of floor under the drone and the marker is seen from directly above.
3. **Landing marker (ID 102)** seen: stop, build a position estimate from many sightings (2 cm quality when seen from above), fly to it (<= 0.25 m/s),
   centre within 10 cm, descend 0.2 m/s keeping centred, hand over to the autopilot's LAND at 0.35 m.
4. Leg 2: re-arm (CH5), CH7 LOW then MIDDLE again: it launches, flies away (>= 2.5 m), finds marker 102 again and lands on it. (`auto_arm = true` would let the Pi arm itself: off.)

Every velocity goes through: lidar bubble (never closer than `min_clearance_m`, default 0.8 m to anything) -> acceleration limit (0.5 m/s^2, smooth) -> autopilot.
Height is held by the Pi from the rangefinder; horizontal position by the autopilot's flow-fused EKF; the final approach by the marker itself.
Expect about +-3 cm in height and ~10 cm landing accuracy (not millimetres).

## Safety (read this)
* `[safety] flight_enabled = false` is the default. Without it **and** the `--fly` flag the Pi runs in DRY RUN: it can listen, show sensors, and say what it *would* do.
  `FlightController` refuses arm / takeoff / mode / land / velocity in code (tests: `tests/test_fc_lock.py`). The systemd unit never uses `--fly`.
* In flight the Pi lands (autopilot LAND) if lidar, rangefinder or EKF data disappears, battery < `min_battery_v`, or a time limit passes.
* Autopilot side (already set): `FLTMODE6 = 22` (FlowHold, as before), `RC7_OPTION = 71`, `GUID_TIMEOUT = 1 s` (if the Pi dies the drone stops moving after 1 s; flip CH7 HIGH).
  **Transmitter: CH7 must be a 3-position switch sending ~1000 / ~1500 / ~2000.**

## Hardware facts found on this Pi
* Pixhawk is plugged in by USB: `/dev/serial/by-id/usb-Holybro_Pixhawk6C_*-if02` (SERIAL7, MAVLink2) - this is `fc.device`.
* RPLIDAR A2M12 on `/dev/ttyUSB0` (256000 baud) works: 6.6 rev/s, ~300 points/rev.
* RealSense D415 colour stream = `/dev/video4` (plain V4L2, 1280x720 @ ~15 fps measured, marker detection ~60 ms). No librealsense needed.
* **POWER PROBLEM:** running lidar + camera + FC together made the Pi log `Undervoltage detected` and reboot. Each alone is fine.
  Fix before any flight test: a dedicated 5.1 V >= 5 A BEC to the Pi (short thick wires), and power the lidar (and ideally the D415) from a
  powered USB hub or a separate 5 V rail. The Pi's USB ports share ~1.2 A; lidar start-up + D415 exceed that.

## Commands (on the Pi, in `~/x500-companion/app`)
```
../.venv/bin/python -m pytest -q tests          # 30+ tests, simulated room, no hardware
../.venv/bin/python tools/fc_listen.py          # READ-ONLY: mode, armed, RC channels, rangefinder, flow
../.venv/bin/python tools/lidar_check.py        # spins the lidar, prints distances all around (find mask_deg / yaw_offset)
../.venv/bin/python tools/camera_check.py       # fps, marker detection, camera-pitch estimate from a flat marker
../.venv/bin/python tools/fc_setup.py           # shows CH6/CH7/GUID_TIMEOUT settings (--apply writes them, disarmed only)
../.venv/bin/python -m x500c.main               # DRY RUN of the whole thing
../.venv/bin/python -m x500c.main --fly         # only works if config flight_enabled = true
```
Logs: `logs/run-*.jsonl`.

## Things YOU must measure/confirm (config.toml, marked CHECK)
* `camera.image_rotation_deg` - which way the picture's top points. With the drone level on a textured table run
  `python tools/camera_check.py --orient`, then slide the drone straight FORWARD ~30 cm; it prints the value to put in the config (0/90/180/270).
  (`pitch_down_deg = 90`: the camera looks straight down.)
* `camera.offset_*` - camera position from the Pixhawk (default: 10.5 cm forward, 16 cm below).
* `lidar.yaw_offset_deg` / `mask_deg` - which way the lidar's 0 deg points; hide returns from the GPS mast/cables.
* Camera view is small (~2.3 x 1.3 m at 1.5 m height): the zig-zag lane spacing is computed from it. Fly higher (`flight_height_m`) for a bigger view if flow quality stays good.


## Pi watchdog (runs on the flight controller)
If the Pi crashes, freezes or loses power during an autonomous flight, the **autopilot itself** switches out of Guided:
FlowHold first (position hold on the flow sensor), then AltHold, then Stabilize if refused. You then fly with the transmitter.
- Script: `fc_scripts/x500_pi_watchdog.lua`. Install (drone disarmed): `python tools/install_watchdog.py --apply` (from the Pi, with `--device` = the `-if02` port). It uploads over MAVLink FTP, verifies byte for byte, sets `SCR_ENABLE=1`, reboots the autopilot.
- How: the Pi sends a heartbeat (type ONBOARD_CONTROLLER) every 0.5 s **only while its main loop runs**. No heartbeat for 1.5 s while armed and in Guided -> take over. Messages: `PIWD: Pi heartbeat heard - watchdog armed`, `PIWD: Pi silent ... you have control`.
- It never acts until it has heard the Pi once since the autopilot booted, and only in Guided.
- **Keep the throttle stick near the MIDDLE during autonomous runs**: in FlowHold/AltHold, stick low = descend. CH7 HIGH is still the instant manual take-over.
- Simulator test: `python tools/sitl_run.py --binary ... --pi-dies-at 20` (PASS: left Guided at 1.4 s, held 1.50 m).

## Sensor view + annotation page (bench setup tool)
Live camera + lidar in a browser, with ArUco detections. You draw the drone's nose on both views; the page computes `image_rotation_deg`, `lidar.yaw_offset_deg` and `lidar.mask_deg` and writes them to `config.toml` (backup made, snapshot + notes saved in `annotations/`). Read-only toward the autopilot.
- Start (on the Pi): `sudo systemctl start x500-sensorview` -> open `http://<pi-ip>:8767/` (only the IPs in `--allow` can open it). Stop: `sudo systemctl stop x500-sensorview`. It is not enabled at boot. It needs the lidar and camera for itself, so stop the companion first.
- Camera: drag an arrow toward the drone's nose. Lidar: click the nose direction; drag along the circle to mask parts of the drone the lidar sees.
- After saving on the Pi, copy `config.toml` back to the laptop copy (`rsync pi@<pi-ip>:x500-companion/app/config.toml .`).

## Mission replay + video (laptop, no hardware)
Runs the real `Mission` / lidar-bubble / slew code in the simple room of `x500c/sim.py` (2 markers, 3 flights: 101->102, 102->101, 101->102)
and shows it in a MATLAB/Simulink-style page: 3-D trajectory with the X500 CAD model, scopes (height, speed, distance to target, state),
mission log, flight-results table.
```
~/sitl/venv/bin/python tools/mission_viz.py                 # -> logs/mission_viz.html (self-contained, needs internet for three.js)
~/sitl/venv/bin/python tools/mission_viz.py --start 1.8,0.0 --marker 8.0,0.5 --targets 102,101,102 --yaw 0
cd logs; python -m http.server 8790                                   # then http://127.0.0.1:8790/mission_viz.html  (?t=245&pause jumps to 245 s)
python3 tools/mission_video.py                                        # -> logs/x500_mission.mp4 (30 s, 1280x720, orbit + zoom, ~7 min to render)
```
Known result with the default layout: flight 2 (102 -> 101) does NOT find marker 101, because the zig-zag stays 1.15 m off the walls and skips its
last partial lane, and 101 is 1.0 m from the end wall. It lands by failsafe ~1.9 m away. Fix in `Mission._build_zigzag`, or put 101 >= 1.6 m from the wall.
