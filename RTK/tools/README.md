# RTK bench tools (ZED-F9P rover + Pixhawk GPS ports)

Run with the backend venv from `x500-gcs/backend`: `.venv/bin/python -I ../RTK/tools/<tool>.py [device]`
(default device /dev/ttyACM0; better: /dev/serial/by-id/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00).

| tool | what | writes? |
|---|---|---|
| f9p_info.py | F9P over USB: module/firmware (MON-VER), UART1/UART2/USB config (VALGET RAM+flash), NAV-PVT fix | no (polls) |
| f9p_mode.py | rover/base mode (TMODE), fix + satellites x3, antenna status | no |
| f9p_sats.py | satellite signal strengths C/N0 (need ~35+ dB-Hz for RTK) + port counters | no |
| f9p_ports.py | MON-COMMS per port: bytes in/out, parsed UBX/NMEA/RTCM3 (shows if corrections are decoded) | no |
| f9p_uart2.py | UART2 detail (found: UART2 txBytes = 0, never transmits) | no |
| f9p_set_uart1_for_pixhawk.py | UART1 = 230400, UBX in/out, NMEA off, NAV-PVT 1, saved to flash | **yes** |
| f9p_ntrip_bench_test.py [sec] | caster (profile/.rtk-ntrip.json) -> F9P over USB, prints fix / RTK float/fixed every 2 s | RTCM only |
| fc_sniff_gps_ports.py / fc_sniff_gps2.py | listen to the Pixhawk GPS1/GPS2 ports over the SiK (SERIAL_CONTROL). **Stop the GCS backend first** (`scripts/backend.sh stop`), it holds the radio | no |

Findings 2026-11-03: F9P HPG 1.13, rover mode; UART2 never transmits -> wire UART1 (TX1 -> GPS2 pin 3, RX1 -> pin 2, 5V pin 1, GND pin 6). Indoors 6 sats / weak signal -> no RTK; corrections decode fine (470 RTCM3 msgs).
