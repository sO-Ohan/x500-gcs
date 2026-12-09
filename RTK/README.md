# RTK corrections: GCS → Pi → Pixhawk (+ rover)

```
base receiver (USB, laptop) ──RTCM3──▶ GCS (backend/gcs/rtk.py) ──TCP :5762──▶ Pi: pi_relay.py ──▶ mavbridge :5760 ──▶ Pixhawk 6C  (GPS_RTCM_DATA → its GPS port)
                                                                                         └──▶ optional rover receiver on the Pi (raw RTCM3 over serial)
```

| file | where | what |
|---|---|---|
| `rtcm3.py` | both | RTCM3 framer (CRC-24Q checked, skips NMEA/UBX noise), `GPS_RTCM_DATA` fragmenter, base position from msg 1005/1006 |
| `pi_relay.py` | Pi | TCP :5762 (allow-listed IPs) → Pixhawk through the local mavbridge, and `--rover DEV@BAUD`; sends a JSON status line to the GCS every second |
| `x500-rtk.service`, `deploy_pi.sh` | laptop → Pi | `./deploy_pi.sh [pi-address]` copies the relay to `~/x500-companion/rtk`, installs and starts the service |
| `tests/test_rtk_chain.py` | laptop | full chain on fake serial ports and a fake Pixhawk: `cd backend && .venv/bin/python ../RTK/tests/test_rtk_chain.py` |

GCS side: Dashboard → **RTK · base station**: pick the base receiver's port + baud → Start. It remembers the choice (`profile/rtk.json`) and resumes when the receiver is plugged in again. Shows base→relay state, message counts, what the Pi forwarded to the Pixhawk / rover, and the rover GPS fix (RTK float/fixed) as the Pixhawk reports it.

Rover receiver on the Pi (instead of / besides the Pixhawk's GPS): add `--rover /dev/ttyACM1@115200` to `ExecStart` in `x500-rtk.service`.

## Internet base (NTRIP)

```
RTK base ──▶ NTRIP caster ──TLS──▶ GCS (backend/gcs/rtk.py) ──GPS_RTCM_DATA over the current drone link (Pi bridge or SiK)──▶ Pixhawk 6C
```

Dashboard → **RTK · base station** → *Internet base (NTRIP)*: fill in the caster, port, mountpoint, username and password → Start. The team base is `<your-caster-host>`, port `443`, mountpoint `<MOUNT>`, user `<user>`. The password is kept in `profile/.rtk-ntrip.json` (owner-only) and never returned by the API; `profile/rtk.json` makes the feed resume when the GCS restarts, until you press Stop. It reconnects by itself if the caster drops or goes silent for 15 s. While the drone link is down, messages are counted as "not sent" rather than queued, because old corrections are useless.

The stream adds about 1 kB/s to the drone link. Offline test: `cd backend && .venv/bin/python ../RTK/tests/test_ntrip.py`.

## RTK receiver on GPS2

Stage F of the profile sets `GPS_PRIMARY=1` and `GPS_AUTO_SWITCH=4`: GPS2 is used whenever it has a 3D fix or better, otherwise the M9N on GPS1. GPS2 uses SERIAL4 at 230400. `GPS_AUTO_CONFIG=1` configures a u-blox receiver at boot. Boot messages should show `GPS 2: detected`. Measure the antenna position and set `GPS2_POS_X/Y/Z`.

The EKF currently flies on optical flow (`EK3_SRC1_POSXY=0`, `EK3_SRC1_VELXY=5`), so RTK does not affect position control until a GPS source set is chosen.

## Receiver: u-blox ZED-F9P (rover)
HPG 1.13, rover mode. Its **UART2 never transmits** (MON-COMMS txBytes 0 even when configured), so it goes on **UART1**: set 2026-11-03 to 230400, UBX in/out, NMEA out off, NAV-PVT every epoch, saved to flash. Wiring to the Pixhawk 6C GPS2 port: TX1 → pin 3 (RX), RX1 → pin 2 (TX), 5V → pin 1, GND → pin 6. The patch antenna needs open sky (indoors: 6 satellites, no RTK). The Savar base is ~18 km away.

## Position nudges (Dashboard → Position nudge · RTK)
`backend/gcs/nudge.py`, `/api/nudge/{hold,move,home,release}`. **Hold here** switches to GUIDED at the current position and locks the heading; each button moves the target one step (5 cm to 1 m) relative to the nose; **Release** goes to Loiter. Refused unless armed, ≥ 1 m high, fence on, and RTK float/fixed (or "allow without RTK" ticked). Targets must stay `FENCE_RADIUS - 1 m` from home and 1 m to `FENCE_ALT_MAX - 1 m` high. ArduPilot also rejects GUIDED targets outside the fence by itself. Taking back: CH7 high (Loiter) or move CH6. Simulator test (needs SITL on tcp:5760): `cd backend && .venv/bin/python -m tests.sitl_nudge` (10 cm steps measured 9.8-10.4 cm, fence push -> RTL -> landed 3 cm from home).

Profile stage G = optical flow off / EKF on GPS; stage H = 5 m fence round take-off, 6 m ceiling, RTL at 3 m, 1 m/s Guided/RTL speed, radio/telemetry/battery failsafes, CH10 RTL.

## SiK radios

Both radios (RFD SiK 2.0, HM-TRP, 100 mW): `SERIAL_SPEED=230`, `AIR_SPEED=64`, `TXPOWER=20`, `ECC=0`, `MAVLINK=1`, NETID 25; FC `SERIAL5_BAUD=230`. Air speed is the range/speed trade-off: 64 kbps gives more range than the 250 it replaced and still carries telemetry plus RTCM. When changing air settings, change the air radio first with `RTS`, confirm `RT&W` answered OK and that the air radio stopped answering after `RTZ`, then change the ground radio.

## Needs hardware before it does anything
- The base must output **RTCM3** (u-blox F9P base: 1005 + MSM4/7 for 1074/1084/1094/1124 + 1230, ~1 Hz, survey-in or fixed position). Messages over 720 bytes cannot be sent over MAVLink (counted as `too_big` in the relay status).
- The drone's current GPS (Holybro M9N) is **not RTK-capable**: the Pixhawk will accept the corrections but only an F9P-class rover will reach RTK float/fixed. With an F9P on the Pixhawk's GPS port, `GPS1_TYPE=1` (auto) and `GPS_AUTO_CONFIG=1` are enough; `GPS_INJECT_TO=127` (already set) sends to all GPS.
- Bridge allow-list: the relay only accepts the laptop IPs listed in `--allow` (same list as `x500-bridge.service`).
