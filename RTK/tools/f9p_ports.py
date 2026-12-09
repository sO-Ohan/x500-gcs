import struct, sys, time
exec(open(__import__('os').path.join(__import__('os').path.dirname(__file__), 'f9p_info.py')).read().split('# passive:')[0])
p = poll(0x0A, 0x36, wait=2)
prot = list(p[4:8]); names = {0: "UBX", 1: "NMEA", 2: "RTCM2", 5: "RTCM3", 255: "-"}
PN = {0x0000: "I2C", 0x0100: "UART1", 0x0201: "UART2", 0x0300: "USB", 0x0400: "SPI"}
for k in range(p[1]):
    o = 8 + 40 * k
    pid, txb = struct.unpack_from("<HxxI", p, o)
    rxb = struct.unpack_from("<I", p, o + 12)[0]; msgs = struct.unpack_from("<4H", p, o + 20); skipped = struct.unpack_from("<I", p, o + 36)[0]
    print(f"{PN.get(pid, hex(pid)):6s} tx {txb:9d} B  rx {rxb:7d} B  parsed: " + ", ".join(f"{names.get(a,a)}={b}" for a, b in zip(prot, msgs) if a != 255) + f"  skipped {skipped} B")
