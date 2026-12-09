"""Listen to the FC's GPS ports via MAVLink SERIAL_CONTROL (read-only sniff, no params changed)."""
import sys, time
from pymavlink import mavutil

DEV = "/dev/serial/by-id/usb-FTDI_FT231X_USB_UART_XXXXXXXX-if00-port0"
m = mavutil.mavlink_connection(DEV, baud=230400, source_system=255)
m.wait_heartbeat(timeout=10)
print("hb from", m.target_system)
F = mavutil.mavlink
flags = F.SERIAL_CONTROL_FLAG_EXCLUSIVE | F.SERIAL_CONTROL_FLAG_RESPOND | F.SERIAL_CONTROL_FLAG_MULTI


def sniff(dev, baud, secs=3.0):
    got = bytearray()
    t0 = time.time()
    while time.time() - t0 < secs:
        m.mav.serial_control_send(dev, flags, 50, baud, 0, [0] * 70)
        end = time.time() + 0.3
        while time.time() < end:
            r = m.recv_match(type="SERIAL_CONTROL", blocking=True, timeout=0.1)
            if r and r.count:
                got += bytes(r.data[: r.count])
    m.mav.serial_control_send(dev, 0, 0, 0, 0, [0] * 70)  # release the port back to the GPS driver
    return got


import re
for baud in (230400, 230400, 38400, 115200, 9600, 460800):
    b = sniff(3, baud, 6.0)
    ids = sorted({f"{b[i+2]:02x}-{b[i+3]:02x}" for i in [x.start() for x in re.finditer(b"\xb5\x62", b)] if i + 3 < len(b)})
    print(f"GPS2 @{baud}: {len(b)} bytes in 6s, ubx ids={ids} nmea={b.count(b'$G')} rtcm={b.count(bytes([0xd3]))} head={b[:16].hex()}")
time.sleep(0.5)
