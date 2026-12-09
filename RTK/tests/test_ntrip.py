"""Offline test of the NTRIP path, no hardware and no network: fake caster (chunked HTTP, frames split across chunks) -> Feeder -> GPS_RTCM_DATA as the Pixhawk would reassemble it.
Run:  cd backend && .venv/bin/python ../RTK/tests/test_ntrip.py
"""
import base64, os, random, socket, sys, threading, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "RTK")); sys.path.insert(0, str(ROOT / "backend"))
os.environ["MAVLINK20"] = "1"
import rtcm3  # noqa: E402
from gcs import rtk  # noqa: E402
from pymavlink import mavutil  # noqa: E402

random.seed(7)


def frame_of(msgnum: int, n: int) -> bytes:
    return rtcm3.build_frame(bytes([(msgnum >> 4) & 0xFF, ((msgnum & 0xF) << 4) | random.randrange(16)]) + bytes(random.randrange(256) for _ in range(n - 2)))


# ---------- dechunker
d = rtk.Dechunker()
wire = b"5\r\nhello\r\n6;ext=1\r\n world\r\n"
assert b"".join(d.feed(wire[i:i + 1]) for i in range(len(wire))) == b"hello world", "byte-at-a-time chunks must decode"
for bad in (b"zz\r\n", b"x" * 40):
    try:
        rtk.Dechunker().feed(bad); raise AssertionError(f"accepted {bad!r}")
    except OSError:
        pass
try:
    rtk.Dechunker().feed(b"0\r\n\r\n"); raise AssertionError("end of stream must raise")
except OSError:
    pass
print("dechunker ok")


# ---------- fake caster
class Caster:
    def __init__(self, frames, chunked=True, drop_after=None, status="200 OK", ctype="gnss/data"):
        self.frames, self.chunked, self.drop_after, self.status, self.ctype = frames, chunked, drop_after, status, ctype
        self.auths = []; self.requests = []; self.conns = 0
        self.srv = socket.socket(); self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); self.srv.bind(("127.0.0.1", 0)); self.srv.listen(5)
        self.port = self.srv.getsockname()[1]
        threading.Thread(target=self.serve, daemon=True).start()

    def serve(self):
        while True:
            try:
                c, _ = self.srv.accept()
            except OSError:
                return
            self.conns += 1
            threading.Thread(target=self.one, args=(c, self.conns), daemon=True).start()

    def one(self, c, nth):
        buf = b""
        while b"\r\n\r\n" not in buf:
            buf += c.recv(4096)
        head = buf.decode()
        self.requests.append(head.split("\r\n")[0])
        self.auths.extend(ln.split()[-1] for ln in head.split("\r\n") if ln.lower().startswith("authorization"))
        te = "Transfer-Encoding: chunked\r\n" if self.chunked else ""
        c.sendall(f"HTTP/1.1 {self.status}\r\nContent-Type: {self.ctype}\r\n{te}\r\n".encode())
        if not self.status.startswith("200") or self.ctype != "gnss/data":
            c.close(); return
        stream = b"".join(self.frames)
        if self.drop_after and nth == 1:                 # first connection dies part-way through
            stream = stream[:self.drop_after]
        pos = 0
        try:
            while pos < len(stream):
                n = random.randint(1, 97)                # chunk boundaries deliberately fall inside frames
                part = stream[pos:pos + n]; pos += n
                c.sendall(b"%x\r\n%s\r\n" % (len(part), part) if self.chunked else part)
                time.sleep(0.001)
        except OSError:                                  # the client stopped listening
            return
        if self.drop_after and nth == 1:
            c.close(); return
        time.sleep(30)


# ---------- fake GCS link: records GPS_RTCM_DATA and reassembles it the way ArduPilot does
class FakeLink:
    def __init__(self):
        self.lock = threading.RLock(); self.connected = True; self.msgs = {}; self.rx = []; self.cur = {}
        outer = self

        class W:
            def write(self, b):
                outer.parse(bytes(b))
        self.dec = mavutil.mavlink.MAVLink(None, 1, 1); self.dec.robust_parsing = True

        class M:
            mav = mavutil.mavlink.MAVLink(W(), 255, 190)
        self.m = M()

    def parse(self, b):
        for m in self.dec.parse_buffer(b) or []:
            if m.get_type() != "GPS_RTCM_DATA":
                continue
            frag, fid, seq = m.flags & 1, (m.flags >> 1) & 3, (m.flags >> 3) & 31
            if not frag:
                self.rx.append(bytes(m.data[:m.len])); continue
            self.cur.setdefault(seq, {})[fid] = bytes(m.data[:m.len])
            if m.len < 180 or fid == 3:
                parts = self.cur.pop(seq); self.rx.append(b"".join(parts[k] for k in sorted(parts)))


def wait(cond, secs=8.0):
    t0 = time.time()
    while time.time() - t0 < secs:
        if cond():
            return True
        time.sleep(0.05)
    return False


frames = [frame_of(t, n) for t, n in [(1005, 19), (1077, 400), (1087, 360), (1097, 174), (1127, 700), (1230, 12)]] * 5

# ---------- happy path, chunked, frames split across chunks, password with shell-hostile characters
cast = Caster(frames); lk = FakeLink(); f = rtk.Feeder(lambda: None, lk)
f.start_ntrip("127.0.0.1", cast.port, "MOUNT", "user", "p|a:s$s!", tls=False)
assert wait(lambda: len(lk.rx) >= len(frames)), f"Pixhawk got {len(lk.rx)} of {len(frames)}, status {f.status()}"
assert lk.rx == frames, "Pixhawk must get every frame, byte for byte"
s = f.status()
assert s["source_ok"] and s["sent"] == len(frames) and s["dropped"] == 0 and s["bad_crc"] == 0 and s["skipped"] == 0, s
assert base64.b64decode(cast.auths[0]) == b"rover:p|a:s$s!", cast.auths
assert cast.requests[0] == "GET /MOUNT HTTP/1.1", cast.requests
assert "p|a:s$s!" not in str(s), "status must never contain the password"
f.stop()
print(f"chunked stream ok: {len(lk.rx)} frames to the Pixhawk, byte for byte")

# ---------- plain (non-chunked) stream
cast = Caster(frames, chunked=False); lk = FakeLink(); f = rtk.Feeder(lambda: None, lk)
f.start_ntrip("127.0.0.1", cast.port, "MOUNT", "user", "x", tls=False)
assert wait(lambda: len(lk.rx) >= len(frames)) and lk.rx == frames, "plain stream"
f.stop()
print("plain stream ok")

# ---------- link down: counted, not queued, and picks up when the link returns
cast = Caster(frames); lk = FakeLink(); lk.connected = False; f = rtk.Feeder(lambda: None, lk)
f.start_ntrip("127.0.0.1", cast.port, "MOUNT", "user", "x", tls=False)
assert wait(lambda: f.status()["dropped"] >= 6), f.status()
assert lk.rx == [] and f.status()["link_ok"] is False
lk.connected = True
assert wait(lambda: f.status()["sent"] > 0 or f.status()["frames"] >= len(frames))
f.stop()
print("link down ok: frames counted as not sent, nothing queued")

# ---------- caster drops mid-stream: reconnects by itself
cast = Caster(frames, drop_after=900); lk = FakeLink(); f = rtk.Feeder(lambda: None, lk)
f.start_ntrip("127.0.0.1", cast.port, "MOUNT", "user", "x", tls=False)
first = 3                                            # frames that fit whole in the first 900 bytes
assert wait(lambda: cast.conns >= 2 and len(lk.rx) >= first + len(frames), 12), f"conns {cast.conns}, rx {len(lk.rx)}, {f.status()}"
assert lk.rx == frames[:first] + frames, "partial frame at the drop must be discarded, stream after the reconnect intact"
f.stop()
print(f"reconnect ok after a dropped stream ({cast.conns} connections)")

# ---------- refused: clear message and no hammering
for kw, want in (({"status": "401 Unauthorized"}, "username or password"), ({"ctype": "gnss/sourcetable"}, "mountpoint")):
    cast = Caster(frames, **kw); lk = FakeLink(); f = rtk.Feeder(lambda: None, lk)
    f.start_ntrip("127.0.0.1", cast.port, "NOPE", "user", "bad", tls=False)
    assert wait(lambda: want in f.status()["error"]), f.status()
    assert not f.status()["source_ok"]
    time.sleep(1.0); assert cast.conns == 1, f"retried too fast: {cast.conns}"
    f.stop()
print("refusals ok: clear error, slow retry")
print("all NTRIP tests passed")
