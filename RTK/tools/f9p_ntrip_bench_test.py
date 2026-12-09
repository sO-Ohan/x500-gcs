"""Bench RTK test: team caster (NTRIP) -> ZED-F9P over USB, print fix/carrier solution every 2 s. Writes only RTCM + NAV-PVT polls."""
import json, struct, sys, time
sys.path.insert(0, __import__("os").path.join(__import__("os").path.dirname(__file__), "..", "..", "backend"))
import serial
from gcs.rtk import NtripSource

DEV = "/dev/serial/by-id/usb-u-blox_AG_-_www.u-blox.com_u-blox_GNSS_receiver-if00"
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 90
c = json.load(open("./profile/.rtk-ntrip.json"))
src = NtripSource(c["host"], int(c["port"]), c["mount"], c["user"], c["password"], bool(c.get("tls", True)))
s = serial.Serial(DEV, 115200, timeout=0.05)
print("caster connected, feeding RTCM to the F9P over USB")
buf = b""; sent = 0; t0 = time.time(); tp = 0
CARR = ["none", "FLOAT", "FIXED", "?"]
while time.time() - t0 < DUR:
    d = src.read()
    if d:
        s.write(d); sent += len(d)
    buf = (buf + s.read(8192))[-20000:]
    if time.time() - tp > 2:
        tp = time.time()
        i = buf.rfind(b"\xb5\x62\x01\x07\x5c\x00")          # latest NAV-PVT the receiver output on USB
        if i >= 0 and i + 6 + 92 <= len(buf):
            p = buf[i + 6:i + 6 + 92]
            fix, flags, nsv = p[20], p[21], p[23]
            hacc, vacc = struct.unpack_from("<II", p, 40)
            print(f"{time.time()-t0:5.0f}s  RTCM in {sent/1000:6.1f} kB  fix={fix} diff={(flags>>1)&1} carrier={CARR[(flags>>6)&3]:5s} sats={nsv:2d} hAcc={hacc/1000:.3f} m vAcc={vacc/1000:.3f} m", flush=True)
        buf = b""
src.close()
