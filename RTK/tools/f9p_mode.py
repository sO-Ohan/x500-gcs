import struct, sys, time
sys.argv=[sys.argv[0]]+sys.argv[1:]
exec(open(__import__('os').path.join(__import__('os').path.dirname(__file__), 'f9p_info.py')).read().split('# passive:')[0])
p = poll(0x06, 0x8B, struct.pack("<BBH", 0, 0, 0) + struct.pack("<I", 0x20030001))
print("TMODE mode (0 rover, 1 survey-in base, 2 fixed base):", p[8] if p else None)
for _ in range(3):
    p = poll(0x01, 0x07, wait=2.5)
    if p: print(f"NAV-PVT fixType={p[20]} sats={p[23]} hAcc={struct.unpack_from('<I',p,40)[0]/1000:.2f} m")
    time.sleep(2)
p = poll(0x0A, 0x09, wait=2)   # MON-HW: antenna status
if p: print("antenna status (0 init,1 unknown,2 OK,3 short,4 open):", p[20], "power (0 off,1 on,2 unknown):", p[21])
