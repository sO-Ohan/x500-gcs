# Hardware research & configuration rationale

Everything the profile (`profile/x500_v3115_6s.json`) sets is tied to a source below or is marked as an estimate.

## The airframe
| Item | Finding | Source |
|---|---|---|
| Flight controller | Holybro Pixhawk 6C, ArduCopter **4.7.1** (read from the board). Serial map: SERIAL1=TELEM1 (UART7), SERIAL2=TELEM2 (UART5), SERIAL3=GPS1 (USART1), SERIAL4=GPS2 (UART8), SERIAL5=TELEM3 (USART2) | ardupilot.org/copter/docs/common-holybro-pixhawk6C.html |
| Frame | Holybro X500 V1, 500 mm wheelbase, quad-X. From the supplied CAD: 148x148 mm plates, motor axes at +-176.5 mm, landing gear feet ~213 mm below the bottom plate. Frame mass is not in the CAD (V2 frame is listed at 610 g by retailers; V1 unconfirmed). | CAD snapshot, retailer listings |
| Motors | T-Motor Velox **V3115 KV400**: 12N14P, 113.4 g incl. cable, 37.2 x 51.1 mm, Rm 145 mohm, idle 0.59 A @10 V, peak 41 A / 1982 W for 10 s; rated by T-Motor for 3-12S and 8-11 in props. Thrust table for 6S/10.5 in was not retrievable (page blocked) - NOT assumed. | store.tmotor.com/product/V3115-fpv-motor.html |
| Props | Gemfan 1050 Cinelifter, 3-blade, 10.5 in. ArduPilot's "first flight" table has a 10 in row, which is what the tuning values use. | user + ArduPilot docs |
| ESC | **AT75A 2-6S fixed-wing ESC** (T-Motor/LigPower): 75 A cont. / 95 A peak, ~82 g, 5 V/5 A BEC claimed on one listing. No manufacturer datasheet found. It is a *fixed-wing* ESC: plain PWM only, no DShot, probably soft-start/slow throttle ramp and no auto-calibration. This is the biggest flight-quality risk of the build. | getfpv.com / robotshop listings |
| GPS | Holybro M9N on GPS1, with IST8310 compass and safety-switch button | bench test 2026-10-11 |
| Flow + range | MicoAir **MTF-01P** on TELEM1 | ardupilot.org/copter/docs/common-mtf-01.html |
| Telemetry | SiK 433 MHz on TELEM2, 57600 | user |
| Battery | CNHL 6S1P **6200 mAh**, 22.2 V nominal, 137.64 Wh, EC5 (from the label photo). Power module: Holybro **PM07 v2.4 (14S)** on POWER1. | user |
| Not yet wired | Raspberry Pi 5 + RPLIDAR A2M12, RadioMaster/ELRS | user |

## Facts measured on the bench (2026-10-11/12)
* M9N: identified by the 6C at boot as **u-blox NEO-M9N, SW EXT CORE 4.04**; streams ~800 B/s to the 6C, UART error counters clean; no satellites (indoors, untested under open sky).
* Two compasses: #1 = M9N IST8310 (external, bus 1 addr 0x0E, **uncalibrated**, reads ~1100 mG), #2 = 6C internal IST8310 (calibrated, ~470 mG). Earth field here ~400-450 mG.
* Motor outputs MAIN OUT 1-4 = Motor 1-4 (SERVOn_FUNCTION 33-36). ArduPilot's `DO_MOTOR_TEST` counts by *test sequence* (A,B,C,D clockwise from front-right): MAIN OUT 1,2,3,4 = slots 1,3,4,2. Verified by reading SERVO_OUTPUT_RAW.
* TELEM1 UART had >300k framing/noise errors at 57600: the MTF-01P was already transmitting at another baud. After the change to 115200 MAVLink1 the board reports rangefinder (0.26 m) and flow quality ~130.
* Pack voltage scaling OK (24.7 V seen on a 6S pack).

## What was changed on the flight controller (all backed up in `profile/backups/`)
See `profile/changelog.jsonl` for every old -> new value.

| Param | Old | New | Why |
|---|---|---|---|
| MOT_BAT_VOLT_MAX / MIN | 0 / 0 | 25.2 / 19.8 | thrust compensation for 6S (4.2 V / 3.3 V x 6) |
| BATT_ARM_VOLT | 0 | 22.2 | refuse to arm below 3.7 V/cell |
| BATT_LOW_VOLT / CRT_VOLT | 10.5 / 0 | 21.6 / 20.4 | defaults were for 3S / disabled |
| BATT_FS_LOW_ACT / CRT_ACT | 0 / 0 | 2 (RTL) / 1 (Land) | failsafes were doing nothing |
| INS_GYRO_FILTER | 20 | 40 | ArduPilot table, 10 in props |
| INS_ACCEL_FILTER | 20 | 10 | ArduPilot table |
| ATC_ACC_Y_MAX | 270 | 200 | ArduPilot table, 10 in props |
| SERIAL1_PROTOCOL / BAUD | 2 / 57 | 1 / 115 | MTF-01P (MAVLink1, 115200) |
| FLOW_TYPE | 0 | 5 | MAVLink flow - **not fused** into the EKF (EK3_SRC1 stays on GPS) |
| RNGFND1_TYPE / MAX / MIN | 0 / 7 / 0.2 | 10 / 12 / 0.01 | MAVLink rangefinder, 12 m laser |
| MAV2_OPTIONS | 0 | 2 | do not forward sensor-port MAVLink |

Already correct and left alone: MOT_THST_EXPO 0.65 (10 in), ATC_ACC_P/R_MAX 1100, ATC_RAT_*_FLTD/FLTT 20 (= INS_GYRO_FILTER/2), MOT_PWM_TYPE 0 (normal PWM), MOT_PWM_MIN/MAX 1000/2000, ARMING_SKIPCHK 0 (all pre-arm checks on).

## Deliberately NOT done (needs you or the hardware)
1. **Compass calibration** - needs the drone rotated by hand.
2. **ESC calibration** - props are on; the procedure drives full throttle.
3. ~~Battery capacity~~ - done 2026-10-12: BATT_CAPACITY 6200, BATT_LOW_MAH 1550, BATT_CRT_MAH 750; BATT_VOLT_MULT 18.18 -> 18.3813 (24.798 V vs 24.8 V reference). Current-sensor scale still default.
4. **Flow as EKF source / FLOW_ORIENT_YAW** - wrong orientation = fly-away; verify with the tilt test first. Also run MicoAssistant once: protocol `mav-apm`, `mav_id` 200 (ArduPilot 4.5+ requirement).
5. **ELRS receiver / RC calibration / flight modes** - hardware not installed.
6. **Harmonic notch** - needs a first hover with batch logging.
7. No motor was spun at any point while the props are fitted.

## Open risks worth knowing
* AT75A is a fixed-wing ESC; if motors do not start/stop crisply or differ in speed after calibration, plan to swap to quad-rated ESCs (DShot capable).
* 400 KV motors on 6S with 10.5 in 3-blade props: hover throttle will be low (MOT_THST_HOVER default 0.35 is a guess; the autopilot learns it, MOT_HOVER_LEARN=2).
* BATT_FS_LOW_ACT=RTL needs GPS; without it ArduPilot lands.

## Verification done on the real board (2026-10-12, no motor spun)
* Backend <-> 6C over USB: telemetry, 1053/1053 parameters, profile apply with read-back, reboot + auto-reconnect.
* Accelerometer calibration starts and the FC asks for the first position ("level"); cancelled by reboot, no offsets changed.
* Compass calibration starts ("PreArm: Compass calibration running"), MAG_CAL_PROGRESS arrives for both compasses; cancelled, nothing saved.
* Motor-test / ESC-calibration endpoints refuse requests without the explicit props-off confirmation (also with a non-boolean value).
* UI: motor unlock modal stays locked until `NO PROPS` is typed and both checkboxes are ticked; motor buttons stay disabled without battery power.
* Final parameter diff against the post-profile backup: only auto-managed gyro offsets and boot counters differ.
