"""Offline end-to-end test of the whole RTK path, no hardware and no network:
fake base receiver (pty) -> backend Feeder -> pi_relay.py (real process) -> fake MAVLink bridge (checks GPS_RTCM_DATA) + fake rover (pty).
Run:  cd backend && .venv/bin/python ../RTK/tests/test_rtk_chain.py
"""
import os, pty, random, socket, subprocess, sys, threading, time, tty
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "RTK")); sys.path.insert(0, str(ROOT / "backend"))
os.environ["MAVLINK20"] = "1"
import rtcm3  # noqa: E402
from gcs import rtk  # noqa: E402
from pymavlink import mavutil  # noqa: E402

random.seed(5)

# ---------- unit checks
assert rtcm3.crc24q(b"123456789") == 0xCDE703, hex(rtcm3.crc24q(b"123456789"))        # standard CRC-24Q check value


def frame_of(msgnum: int, n: int) -> bytes:
    body = bytes([(msgnum >> 4) & 0xFF, ((msgnum & 0xF) << 4) | random.randrange(16)]) + bytes(random.randrange(256) for _ in range(n - 2))
    return rtcm3.build_frame(body)


fr = rtcm3.Framer()
a, b = frame_of(1077, 300), frame_of(1005, 19)
noise = b"$GNGGA,1,2,3*00\r\n\xb5b\x01\x02" + a[:50]
got = fr.feed(noise); got += fr.feed(a[50:] + b)
assert got == [a, b], "framer must skip NMEA/UBX noise and rejoin split frames"
bad = bytearray(a); bad[10] ^= 0xFF
fr2 = rtcm3.Framer(); got2 = fr2.feed(bytes(bad) + b + bytes(1100))      # a stray 0xD3 inside the bad frame may wait for up to 1 KB more before it is rejected
assert b in got2 and a not in got2 and fr2.bad_crc >= 1, "corrupt frame must be dropped, next one kept"
for n in (10, 174, 180, 181, 360, 361, 700):
    f = rtcm3.build_frame(bytes(n))
    fg = rtcm3.fragments(f, 7)
    assert b"".join(d[:l] for _, l, d in fg) == f, n
    assert all(((fl >> 3) & 31) == 7 for fl, _, _ in fg)
    assert (len(fg) > 1) == bool(fg[0][0] & 1)
    if len(f) % 180 == 0 and len(f) > 180:
        assert fg[-1][1] == 0, "exact multiple of 180 needs a closing empty fragment"
assert rtcm3.fragments(rtcm3.build_frame(bytes(800)), 0) == [], "frames over 720 bytes cannot be sent over MAVLink"
# 1005 position: build a frame for a known ECEF and read it back
lat0, lon0, h0 = 23.8103, 90.4125, 12.0
import math
A = 6378137.0; E2 = 0.00669437999014
nn = A / math.sqrt(1 - E2 * math.sin(math.radians(lat0)) ** 2)
X = (nn + h0) * math.cos(math.radians(lat0)) * math.cos(math.radians(lon0)); Y = (nn + h0) * math.cos(math.radians(lat0)) * math.sin(math.radians(lon0)); Z = (nn * (1 - E2) + h0) * math.sin(math.radians(lat0))
# explicit layout: id12 | stn12 | itrf6 | gps1 glo1 gal1 ref1 | X38 | osc1 rsv1 | Y38 | qc2 | Z38 | pad
def pack(fields):
    v = 0; n = 0
    for val, w in fields:
        v = (v << w) | (val & ((1 << w) - 1)); n += w
    pad = (-n) % 8
    return (v << pad).to_bytes((n + pad) // 8, "big")
pl = pack([(1005, 12), (1234, 12), (0, 6), (1, 1), (1, 1), (0, 1), (1, 1), (round(X * 1e4), 38), (0, 1), (0, 1), (round(Y * 1e4), 38), (0, 2), (round(Z * 1e4), 38)])
p = rtcm3.parse_1005(rtcm3.build_frame(pl))
assert p["station_id"] == 1234 and abs(p["lat"] - lat0) < 1e-6 and abs(p["lon"] - lon0) < 1e-6 and abs(p["alt"] - h0) < 0.01, p
print("unit checks ok")

# ---------- fake Pixhawk bridge: a TCP server that decodes MAVLink and reassembles GPS_RTCM_DATA like ArduPilot does
fc_rx: list[bytes] = []
fc_ready = threading.Event()


def fake_bridge(srv):
    c, _ = srv.accept(); fc_ready.set()
    mav = mavutil.mavlink.MAVLink(None, srv_sys := 1, 1)
    mav.robust_parsing = True
    buf = b""; cur = {}                                      # seq -> {frag: bytes}
    while True:
        try:
            d = c.recv(4096)
        except OSError:
            return
        if not d:
            return
        for m in mav.parse_buffer(d) or []:
            if m.get_type() != "GPS_RTCM_DATA":
                continue
            frag, fid, seq = m.flags & 1, (m.flags >> 1) & 3, (m.flags >> 3) & 31
            if not frag:
                fc_rx.append(bytes(m.data[:m.len])); continue
            cur.setdefault(seq, {})[fid] = bytes(m.data[:m.len])
            if m.len < 180 or fid == 3:
                parts = cur.pop(seq); fc_rx.append(b"".join(parts[k] for k in sorted(parts)))


bsrv = socket.socket(); bsrv.bind(("127.0.0.1", 0)); bsrv.listen(1); bport = bsrv.getsockname()[1]
threading.Thread(target=fake_bridge, args=(bsrv,), daemon=True).start()

# ---------- fake rover and fake base receiver (ptys)
rm, rs = pty.openpty(); tty.setraw(rm); tty.setraw(rs)
bm, bs = pty.openpty(); tty.setraw(bm); tty.setraw(bs)
rover_dev, base_dev = os.ttyname(rs), os.ttyname(bs)

with socket.socket() as t:
    t.bind(("127.0.0.1", 0)); rport = t.getsockname()[1]

relay = subprocess.Popen([sys.executable, "-I", str(ROOT / "RTK" / "pi_relay.py"), "--port", str(rport), "--mav", f"tcp:127.0.0.1:{bport}",
                          "--rover", f"{rover_dev}@115200", "--allow", "127.0.0.1"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
try:
    assert fc_ready.wait(10), "relay never connected to the fake bridge"
    f = rtk.Feeder(lambda: "127.0.0.1"); f.relay_port = rport
    f.start(base_dev, 115200)
    sent = [frame_of(1005, 19), frame_of(1077, 400), frame_of(1087, 360), frame_of(1230, 12), frame_of(1127, 700), frame_of(1097, 180 - 6)]
    time.sleep(1.5)
    for fr_ in sent:
        os.write(bm, b"$GNGGA,junk*00\r\n" + fr_)                  # base receivers interleave NMEA with RTCM
        time.sleep(0.05)
    t0 = time.time()
    while time.time() - t0 < 6 and len(fc_rx) < len(sent):
        time.sleep(0.1)
    assert fc_rx == sent, f"Pixhawk got {len(fc_rx)} of {len(sent)} messages, mismatch: {[len(x) for x in fc_rx]} vs {[len(x) for x in sent]}"
    os.set_blocking(rm, False)
    time.sleep(0.3); rover_rx = b""
    try:
        while True: rover_rx += os.read(rm, 65536)
    except BlockingIOError:
        pass
    assert rover_rx == b"".join(sent), f"rover got {len(rover_rx)} bytes, expected {sum(map(len, sent))}"
    time.sleep(1.5)
    s = f.status()
    assert s["source_ok"] and s["relay_ok"] and s["frames"] == len(sent) and s["sent"] == len(sent), s
    assert s["relay"] and s["relay"]["frames"] == len(sent) and s["relay"]["to_fc"] == len(sent) and s["relay"]["to_rover"] == len(sent), s["relay"]
    assert s["base"] is None or s["base"]["station_id"] >= 0
    print(f"chain ok: {len(sent)} messages base -> relay -> Pixhawk and rover, byte for byte; types {s['types']}")
    f.stop()
finally:
    relay.terminate(); relay.wait(5)
