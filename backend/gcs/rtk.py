"""RTK corrections feeder. Source: a base receiver on serial, or an NTRIP caster over the internet.
Output: the Pi relay (RTK/pi_relay.py, also feeds a rover on the Pi), or the GCS's own MAVLink link (works over the Pi bridge or the SiK radio).
Runs in its own thread; server.py only starts/stops it and reads `status()`."""
from __future__ import annotations

import base64
import json
import socket
import ssl
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable
from urllib.parse import quote

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "RTK"))
import rtcm3  # noqa: E402

RELAY_PORT = 5762
NTRIP_STALL_S = 15.0        # a caster that stops sending for this long gets reconnected
NTRIP_RETRY_S = 3.0
NTRIP_AUTH_RETRY_S = 30.0   # a rejected login is not retried quickly


def list_base_ports() -> list[dict]:
    """Serial ports that could be a base receiver (u-blox first)."""
    out = []
    try:
        from serial.tools import list_ports as lp
        for sp in lp.comports():
            if sp.hwid == "n/a":                                  # the kernel's unused ttyS0..31 placeholders
                continue
            ublox = sp.vid == 0x1546 or "u-blox" in (sp.manufacturer or "") + (sp.description or "")
            out.append({"device": sp.device, "label": f"{sp.device} {sp.description}", "likely": ublox})
    except Exception:
        pass
    out.sort(key=lambda o: (not o["likely"], o["device"]))
    return out


class NtripRejected(OSError):
    """The caster answered but refused us (bad login or unknown mountpoint): retry slowly."""


class Dechunker:
    """Undoes HTTP chunked transfer encoding on a stream. Chunk boundaries do not line up with RTCM frames, so this has to run before the framer."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.left = 0           # data bytes still owed by the current chunk
        self.crlf = 0           # bytes of the CRLF after the chunk still to skip

    def feed(self, data: bytes) -> bytes:
        self.buf += data
        out = bytearray()
        while True:
            if self.left:
                n = min(self.left, len(self.buf))
                out += self.buf[:n]; del self.buf[:n]; self.left -= n
                if self.left:
                    return bytes(out)
                self.crlf = 2
            if self.crlf:
                n = min(self.crlf, len(self.buf))
                del self.buf[:n]; self.crlf -= n
                if self.crlf:
                    return bytes(out)
            end = self.buf.find(b"\r\n")
            if end < 0:
                if len(self.buf) > 32:
                    raise OSError("caster sent a malformed chunk header")
                return bytes(out)
            try:
                size = int(bytes(self.buf[:end]).split(b";")[0], 16)
            except ValueError:
                raise OSError("caster sent a malformed chunk header") from None
            del self.buf[:end + 2]
            if size == 0:
                raise OSError("caster ended the stream")
            self.left = size


class NtripSource:
    """NTRIP v2 client for one mountpoint. `read()` returns RTCM bytes (b"" if nothing arrived yet) and raises OSError when the stream is gone."""

    def __init__(self, host: str, port: int, mount: str, user: str, password: str, tls: bool = True, timeout: float = 10.0) -> None:
        self.dechunk: Dechunker | None = None
        self.pending = b""
        self.t_data = time.time()
        raw = socket.create_connection((host, port), timeout=timeout)
        try:
            self.sock = ssl.create_default_context().wrap_socket(raw, server_hostname=host) if tls else raw
            auth = base64.b64encode(f"{user}:{password}".encode()).decode()
            self.sock.sendall((f"GET /{quote(mount)} HTTP/1.1\r\nHost: {host}\r\nNtrip-Version: Ntrip/2.0\r\nUser-Agent: NTRIP x500-gcs/1.0\r\n"
                               f"Authorization: Basic {auth}\r\nConnection: close\r\n\r\n").encode())
            self._read_headers()
            self.sock.settimeout(0.2)
        except Exception:
            self.close()
            raise

    def _read_headers(self) -> None:
        buf = b""
        while b"\r\n\r\n" not in buf:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise OSError("caster closed the connection before answering")
            buf += chunk
            if len(buf) > 32768:
                raise OSError("caster sent an oversized header")
        head, _, rest = buf.partition(b"\r\n\r\n")
        lines = head.decode("latin1").split("\r\n")
        parts = lines[0].split(None, 2)
        code = parts[1] if len(parts) > 1 else "?"
        headers = {k.strip().lower(): v.strip().lower() for k, _, v in (ln.partition(":") for ln in lines[1:])}
        if code == "401":
            raise NtripRejected("caster rejected the username or password")
        if code == "404" or (code == "200" and "sourcetable" in headers.get("content-type", "")):
            raise NtripRejected("mountpoint not found on this caster")
        if code != "200":
            raise OSError(f"caster answered: {lines[0]}")
        if "chunked" in headers.get("transfer-encoding", ""):
            self.dechunk = Dechunker()
        self.pending = rest

    def read(self, n: int = 4096) -> bytes:
        data, self.pending = self.pending, b""
        if not data:
            try:
                data = self.sock.recv(n)
            except (socket.timeout, ssl.SSLWantReadError):
                if time.time() - self.t_data > NTRIP_STALL_S:
                    raise OSError(f"caster silent for {NTRIP_STALL_S:.0f} s") from None
                return b""
            if not data:
                raise OSError("caster closed the connection")
        self.t_data = time.time()
        return self.dechunk.feed(data) if self.dechunk else data

    def close(self) -> None:
        try:
            self.sock.close()
        except Exception:
            pass


class Feeder:
    def __init__(self, pi_host: Callable[[], str | None], link: Any = None) -> None:
        self.pi_host = pi_host
        self.link = link                # the GCS's MAVLink link, for corrections that go straight out over it
        self.relay_port = RELAY_PORT
        self.stop_ev = threading.Event()
        self.thread: threading.Thread | None = None
        self.seq = 0                    # GPS_RTCM_DATA sequence id
        self.s = self._blank()

    @staticmethod
    def _blank() -> dict:
        return {"running": False, "source": None, "sink": None, "device": None, "baud": None, "source_ok": False, "relay_ok": False, "relay_host": None,
                "frames": 0, "bytes": 0, "sent": 0, "dropped": 0, "types": {}, "base": None, "t_last": 0.0, "bad_crc": 0, "skipped": 0,
                "relay": None, "error": ""}

    # ------------------------------------------------------------------ control
    def start(self, device: str, baud: int = 115200, host: str | None = None) -> None:
        """Serial base receiver -> Pi relay."""
        def open_serial():
            import serial
            return serial.Serial(device, baud, timeout=0.2)
        self._launch(open_serial, "serial", "relay", host, device=device, baud=baud)

    def start_ntrip(self, host: str, port: int, mount: str, user: str, password: str, tls: bool = True) -> None:
        """NTRIP caster -> the GCS's MAVLink link."""
        self._launch(lambda: NtripSource(host, port, mount, user, password, tls), "ntrip", "link", None, device=f"{host}:{port}/{mount}")

    def _launch(self, opener: Callable[[], Any], source: str, sink: str, relay_host: str | None, **info) -> None:
        self.stop()
        self.stop_ev = threading.Event()
        self.s = self._blank(); self.s.update(running=True, source=source, sink=sink, **info)
        self.thread = threading.Thread(target=self._run, args=(opener, sink, relay_host, self.stop_ev), daemon=True)
        self.thread.start()

    def stop(self) -> None:
        self.stop_ev.set()
        t = self.thread
        if t and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=3)
        self.thread = None
        self.s["running"] = False; self.s["source_ok"] = False; self.s["relay_ok"] = False

    def status(self) -> dict:
        d = dict(self.s)
        d["age"] = (time.time() - d["t_last"]) if d["t_last"] else None
        link = self.link
        if d["sink"] == "link" and link is not None:
            d["link_ok"] = bool(link.connected)
            g = link.msgs.get("GPS_RAW_INT") if link.connected else None
            d["gps"] = {"fix": g.fix_type, "sats": g.satellites_visible, "lat": g.lat / 1e7, "lon": g.lon / 1e7} if g else None
            g2 = link.msgs.get("GPS2_RAW") if link.connected else None
            d["gps2"] = {"fix": g2.fix_type, "sats": g2.satellites_visible} if g2 else None
        return d

    # ------------------------------------------------------------------ worker
    def _to_link(self, frame: bytes) -> bool:
        """Send one RTCM frame to the Pixhawk as GPS_RTCM_DATA. False if there is no link right now or the frame cannot fit."""
        link = self.link
        m = link.m if link is not None else None
        if m is None or not link.connected:
            return False
        frags = rtcm3.fragments(frame, self.seq)
        if not frags:
            return False
        self.seq = (self.seq + 1) & 0x1F
        with link.lock:
            for flags, n, data in frags:
                m.mav.gps_rtcm_data_send(flags, n, data)
        return True

    def _run(self, opener: Callable[[], Any], sink: str, host: str | None, stop: threading.Event) -> None:
        s = self.s
        label = "NTRIP caster" if s["source"] == "ntrip" else "base receiver"
        fr = rtcm3.Framer()
        src = None; sock = None; rbuf = b""; next_try = 0.0
        while not stop.is_set():
            if src is None:                                                       # corrections source
                try:
                    src = opener()
                    fr = rtcm3.Framer() if s["source"] == "ntrip" else fr         # a new stream starts on a clean frame boundary
                    s["source_ok"] = True; s["error"] = ""
                except NtripRejected as e:
                    s["source_ok"] = False; s["error"] = f"{label}: {e}"; stop.wait(NTRIP_AUTH_RETRY_S); continue
                except Exception as e:
                    s["source_ok"] = False; s["error"] = f"{label}: {e}"; stop.wait(NTRIP_RETRY_S if s["source"] == "ntrip" else 2); continue
            if sink == "relay" and sock is None and time.time() >= next_try:      # relay on the Pi
                h = host or self.pi_host()
                try:
                    if not h:
                        raise OSError("no Pi address")
                    sock = socket.create_connection((h, self.relay_port), timeout=2); sock.settimeout(0.0)
                    s["relay_ok"] = True; s["relay_host"] = h
                except OSError as e:
                    sock = None; s["relay_ok"] = False; s["error"] = f"Pi relay {h}:{self.relay_port}: {e} (is x500-rtk running on the Pi?)"; next_try = time.time() + 3
            try:
                data = src.read(2048)
            except Exception as e:
                s["source_ok"] = False; s["error"] = f"{label}: {e}"
                try: src.close()
                except Exception: pass
                src = None
                if s["source"] == "ntrip":
                    stop.wait(NTRIP_RETRY_S)
                continue
            for f in fr.feed(data):
                t = rtcm3.msg_type(f)
                s["frames"] += 1; s["bytes"] += len(f); s["t_last"] = time.time()
                s["types"][str(t)] = s["types"].get(str(t), 0) + 1
                if t in (1005, 1006):
                    try: s["base"] = rtcm3.parse_1005(f)
                    except Exception: pass
                if sink == "link":
                    try:
                        ok = self._to_link(f)
                    except Exception:                                             # the link is being replaced (failover); the next frame goes out on the new one
                        ok = False
                    s["sent" if ok else "dropped"] += 1
                elif sock is not None:
                    try:
                        sock.setblocking(True); sock.settimeout(1.0); sock.sendall(f); sock.settimeout(0.0); s["sent"] += 1
                    except OSError:
                        s["relay_ok"] = False; sock.close(); sock = None; next_try = time.time() + 1
            s["bad_crc"], s["skipped"] = fr.bad_crc, fr.skipped
            if sock is not None:                                                  # status lines coming back from the relay
                try:
                    chunk = sock.recv(4096)
                    if not chunk:
                        raise OSError("closed")
                    rbuf += chunk
                    while b"\n" in rbuf:
                        line, rbuf = rbuf.split(b"\n", 1)
                        try: s["relay"] = json.loads(line)
                        except ValueError: pass
                except (BlockingIOError, socket.timeout):
                    pass
                except OSError:
                    s["relay_ok"] = False; sock.close(); sock = None; rbuf = b""
        for x in (src, sock):
            try:
                if x: x.close()
            except Exception: pass
