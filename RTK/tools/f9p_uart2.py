import struct, sys, time
exec(open(__import__('os').path.join(__import__('os').path.dirname(__file__), 'f9p_info.py')).read().split('# passive:')[0])
p = poll(0x0A, 0x36, wait=2)
print("txErrors bits", bin(p[2]))
for k in range(p[1]):
    o = 8 + 40 * k
    pid, txp, txb, txu, txpk, rxp, rxb, rxu, rxpk, ovr = struct.unpack_from("<HHIBBHIBBH", p, o)
    print(f"port {pid:#06x} txPending {txp} txBytes {txb} txUsage {txu}% peak {txpk}% | rxPending {rxp} rxBytes {rxb} overrun {ovr}")
# UART2 related config incl. remap / stop bits / data bits / parity
KEYS = {0x40530001: "UART2 baud", 0x20530002: "stopbits", 0x20530003: "databits", 0x20530004: "parity", 0x10530005: "enabled",
        0x10530006: "UART2 REMAP", 0x20910008: "NAV-PVT UART2", 0x20910385: "?"}
pp = poll(0x06, 0x8B, struct.pack("<BBH", 0, 0, 0) + b"".join(struct.pack("<I", k) for k in KEYS if k != 0x20910385))
SIZE = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}; i = 4; out = []
while pp and i + 4 <= len(pp):
    kk = struct.unpack_from("<I", pp, i)[0]; n = SIZE.get((kk >> 28) & 7, 1)
    out.append(f"{KEYS.get(kk, hex(kk))}={int.from_bytes(pp[i+4:i+4+n], 'little')}"); i += 4 + n
print(out or "VALGET no answer (a key may not exist on HPG 1.13)")
