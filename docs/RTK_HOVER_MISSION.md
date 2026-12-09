# RTK hover mission (started 2026-11-03)

**Goal:** take off anywhere; a 5 m geofence is centred on the take-off point; the drone holds position on RTK (cm level);
from the GCS the operator moves it in small steps (10 cm right/left/forward/back/up/down); the RadioMaster can take over at any time.

## Done
| what | where | state |
|---|---|---|
| NTRIP corrections from the team base (<your-caster-host>:443, MOUNT, user <user>) -> GCS -> SiK -> Pixhawk | backend/gcs/rtk.py, Dashboard "RTK · base station" | working, base sends MSM7 (1077/1087/1097/1127) + 1005 + 1230 |
| Optical flow OFF, EKF on GPS (stage G) | profile stage G | **applied** to the FC 2026-11-03, backup `profile/backups/20261103-113639-before-profile-G.param` |
| CH6 high and CH7 take-over = Loiter (was FlowHold) | stage G | applied |
| Position nudges | backend/gcs/nudge.py, /api/nudge/*, Dashboard "Position nudge · RTK" | SITL test ALL PASS (`cd backend && .venv/bin/python -m tests.sitl_nudge`); **not yet flown** |
| Fence 5 m + failsafes (stage H, 19 params) | profile stage H | **written, NOT applied** (drone was offline) |
| Lost-telemetry-request fix (streams re-requested over SiK) | backend/gcs/link.py `_retry_streams` | done |
| ZED-F9P rover UART1 set for the Pixhawk (230400, UBX) and saved to flash | RTK/tools/f9p_set_uart1_for_pixhawk.py | done |

## Stage H (apply from Profile page or POST /api/profile/apply {"stage":"H"}; makes a backup first)
FENCE_ENABLE 1 · FENCE_TYPE 3 (ceiling + circle) · FENCE_RADIUS 5 · FENCE_ALT_MAX 6 · FENCE_MARGIN 1 · FENCE_ACTION 1 (RTL, else Land) ·
AVOID_MARGIN 1 · RTL_ALT_M 3 · WP_SPD 1 · WP_SPD_UP 1 · WP_SPD_DN 0.5 · WP_ACC 1 · FS_THR_ENABLE 1 (radio lost -> RTL) ·
FS_GCS_ENABLE 1 + FS_OPTIONS 16 (telemetry lost -> RTL only in GUIDED) · BATT_FS_LOW_ACT 2 (RTL) · BATT_FS_CRT_ACT 1 (Land) ·
FS_EKF_ACTION 1 (Land) · RC10_OPTION 4 (CH10 = RTL).

## Radio (RadioMaster, EdgeTX, ELRS on TELEM2)
| ch | switch | function |
|---|---|---|
| 1-4 | sticks | AETR (roll, pitch, throttle, yaw) |
| 5 | 2-pos | arm / disarm |
| 6 | 3-pos | low Stabilize · mid AltHold · high Loiter |
| 7 | 2-pos | high = Loiter take-over (works even while the GCS is in GUIDED) |
| 8 | 2-pos | Land |
| 9 | 2-pos, guarded | motor kill (drops the drone) |
| 10 | 2-pos | RTL |
Switch outputs ~1000 / 1500 / 2000 µs. Verify each one live in the GCS before flying.

## Hardware to fix (owner: pilot)
1. F9P -> Pixhawk GPS2 on **UART1**: TX1 -> pin 3, RX1 -> pin 2, 5V -> pin 1, GND -> pin 6 (UART2 never transmits). Check boot text `GPS 2: detected`.
2. RTK antenna under open sky (indoors only 6 sats, no RTK). Base is ~18 km away: expect a few cm, fix may take minutes.
3. Compass field ~1240-1580 mG (max 875) blocks arming: move magnetic/high-current parts away from the M9N/FC, recalibrate outside.
4. Radio on and bound (`RC not found`), safety button, charged pack (power module reading).
5. Measure the RTK antenna offset from the centre -> GPS2_POS_X/Y/Z (m, X forward, Y right, Z down).

## Next session order
1. Power drone + radio, **props off**. Re-POST /api/connect if streams are missing.
2. Apply stage H. Check GPS2 detected + fix. Check every radio switch on RC_CHANNELS.
3. Outside: wait for RTK fixed, take off in Loiter, Hold here, one 10 cm step, Release. Then build up.
