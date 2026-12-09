"""Read-only probe of a u-blox gen9 receiver over USB: MON-VER, UART config (VALGET), NAV-PVT. Sends polls only."""
import struct, sys, time
import serial

dev = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
s = serial.Serial(dev, 115200, timeout=0.2)


def ubx(cls, mid, payload=b""):
    m = struct.pack("<BBH", cls, mid, len(payload)) + payload
    a = b = 0
    for x in m:
        a = (a + x) & 0xFF; b = (b + a) & 0xFF
    return b"\xb5\x62" + m + bytes([a, b])


def frames(buf):
    i = 0
    while True:
        i = buf.find(b"\xb5\x62", i)
        if i < 0 or i + 6 > len(buf):
            return
        cls, mid, ln = buf[i + 2], buf[i + 3], struct.unpack_from("<H", buf, i + 4)[0]
        if i + 8 + ln > len(buf):
            return
        yield cls, mid, buf[i + 6:i + 6 + ln]
        i += 8 + ln


def poll(cls, mid, payload=b"", want=None, wait=1.5):
    s.reset_input_buffer(); s.write(ubx(cls, mid, payload)); buf = b""; t = time.time()
    while time.time() - t < wait:
        buf += s.read(4096)
        for c, m, p in frames(buf):
            if (c, m) == (want or (cls, mid)):
                return p
    return None


# passive: what does it output on USB by itself?
s.reset_input_buffer(); time.sleep(0.1); raw = b""; t = time.time()
while time.time() - t < 2:
    raw += s.read(4096)
ids = sorted({f"{c:02x}-{m:02x}" for c, m, _ in frames(raw)})
print(f"USB passive 2s: {len(raw)} bytes, NMEA lines={raw.count(b'$G')}, UBX ids={ids}")

v = poll(0x0A, 0x04)
if v:
    sw = v[:30].split(b"\0")[0].decode(errors="replace"); hw = v[30:40].split(b"\0")[0].decode(errors="replace")
    ext = [v[i:i + 30].split(b"\0")[0].decode(errors="replace") for i in range(40, len(v), 30)]
    print("MON-VER sw:", sw, "| hw:", hw, "|", " ; ".join(e for e in ext if e))
else:
    print("MON-VER: no answer")

KEYS = {
    0x40520001: "UART1 baud", 0x10520005: "UART1 enabled",
    0x10730001: "UART1 in UBX", 0x10730002: "UART1 in NMEA", 0x10730004: "UART1 in RTCM3",
    0x10740001: "UART1 out UBX", 0x10740002: "UART1 out NMEA", 0x10740004: "UART1 out RTCM3",
    0x40530001: "UART2 baud", 0x10530005: "UART2 enabled",
    0x10750001: "UART2 in UBX", 0x10750002: "UART2 in NMEA", 0x10750004: "UART2 in RTCM3",
    0x10760001: "UART2 out UBX", 0x10760002: "UART2 out NMEA", 0x10760004: "UART2 out RTCM3",
    0x10780001: "USB out UBX", 0x10780002: "USB out NMEA",
    0x20910007: "NAV-PVT rate UART1", 0x20910008: "NAV-PVT rate UART2", 0x20910009: "NAV-PVT rate USB",
    0x10710004: "USB in RTCM3",
}
SIZE = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}
for layer, lname in ((0, "RAM (active)"), (2, "flash")):
    p = poll(0x06, 0x8B, struct.pack("<BBH", 0, layer, 0) + b"".join(struct.pack("<I", k) for k in KEYS))
    if not p:
        ack = None
        print(f"VALGET {lname}: no answer (key may be missing on this firmware, or flash empty)")
        continue
    out, i = [], 4
    while i + 4 <= len(p):
        k = struct.unpack_from("<I", p, i)[0]; n = SIZE.get((k >> 28) & 7, 1)
        val = int.from_bytes(p[i + 4:i + 4 + n], "little"); out.append(f"{KEYS.get(k, hex(k))}={val}"); i += 4 + n
    print(f"VALGET {lname}:", ", ".join(out))

p = poll(0x01, 0x07, wait=2.5)
if p and len(p) >= 92:
    fix, flags, nsv = p[20], p[21], p[23]
    lon, lat = struct.unpack_from("<ii", p, 24); hacc = struct.unpack_from("<I", p, 40)[0]
    carr = ["none", "RTK float", "RTK fixed", "?"][(flags >> 6) & 3]
    print(f"NAV-PVT fixType={fix} carrSoln={carr} diffSoln={(flags >> 1) & 1} sats={nsv} lat={lat/1e7} lon={lon/1e7} hAcc={hacc/1000:.3f} m")
else:
    print("NAV-PVT: no answer")
