import struct, sys, time
exec(open(__import__('os').path.join(__import__('os').path.dirname(__file__), 'f9p_info.py')).read().split('# passive:')[0])
p = poll(0x0A, 0x36, wait=2)  # MON-COMMS
if p:
    nports = p[1]; prot = list(p[4:8])
    print("protIds", prot, "(0 UBX,1 NMEA,2 RTCM2,5 RTCM3)")
    for k in range(nports):
        o = 8 + 40 * k
        pid, txb, rxb = struct.unpack_from("<H", p, o)[0], struct.unpack_from("<I", p, o + 8)[0], struct.unpack_from("<I", p, o + 20)[0]
        msgs = struct.unpack_from("<4H", p, o + 26)
        skipped = struct.unpack_from("<I", p, o + 36)[0]
        print(f"port 0x{pid:04x}: tx {txb} rx {rxb} msgs-by-prot {msgs} skipped {skipped}")
p = poll(0x01, 0x35, wait=2)  # NAV-SAT
if p:
    n = p[5]; rows = []
    for k in range(n):
        g, sv, cno, elev = p[8+12*k], p[9+12*k], p[10+12*k], struct.unpack_from("<b", p, 11+12*k)[0]
        flags = struct.unpack_from("<I", p, 16+12*k)[0]
        if cno: rows.append((cno, "GRECJ..."[g] if g < 7 else str(g), sv, elev, flags & 8 and "used" or ""))
    rows.sort(reverse=True)
    print(f"NAV-SAT: {n} tracked, {len(rows)} with signal; C/N0 dB-Hz (need ~35+ for RTK):")
    print("  " + "  ".join(f"{gn}{sv}:{c}{'*' if u else ''}" for c, gn, sv, e, u in rows))
