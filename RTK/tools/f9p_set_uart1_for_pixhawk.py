"""Set ZED-F9P UART1 for the Pixhawk (230400, UBX out, NMEA off, NAV-PVT every epoch) in RAM+BBR+flash, then read back."""
import struct, sys, time
exec(open(__import__('os').path.join(__import__('os').path.dirname(__file__), 'f9p_info.py')).read().split('# passive:')[0])
VALS = [(0x40520001, 230400, 4), (0x10740001, 1, 1), (0x10740002, 0, 1), (0x10730001, 1, 1), (0x10730004, 1, 1), (0x20910007, 1, 1)]
payload = struct.pack("<BBH", 0, 0x07, 0) + b"".join(struct.pack("<I", k) + v.to_bytes(n, "little") for k, v, n in VALS)
s.reset_input_buffer(); s.write(ubx(0x06, 0x8A, payload)); buf = b""; t = time.time(); res = None
while time.time() - t < 2 and res is None:
    buf += s.read(4096)
    for c, m, p in frames(buf):
        if c == 0x05 and len(p) >= 2 and p[0] == 0x06 and p[1] == 0x8A:
            res = "ACK" if m == 1 else "NAK"
print("VALSET:", res)
time.sleep(0.5)
for layer, name in ((0, "RAM"), (2, "flash")):
    p = poll(0x06, 0x8B, struct.pack("<BBH", 0, layer, 0) + b"".join(struct.pack("<I", k) for k, _, _ in VALS))
    SIZE = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}; i = 4; out = []
    while p and i + 4 <= len(p):
        kk = struct.unpack_from("<I", p, i)[0]; n = SIZE.get((kk >> 28) & 7, 1)
        out.append(f"{kk:#x}={int.from_bytes(p[i+4:i+4+n], 'little')}"); i += 4 + n
    print(name, out)
time.sleep(3)
p = poll(0x0A, 0x36, wait=2)
for k in range(p[1]):
    o = 8 + 40 * k; pid = struct.unpack_from("<H", p, o)[0]
    if pid in (0x0100, 0x0201): print(f"port {pid:#06x} txBytes {struct.unpack_from('<I', p, o + 4)[0]}")
