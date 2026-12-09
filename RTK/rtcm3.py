"""RTCM3 framing + MAVLink GPS_RTCM_DATA fragmenting. Pure Python, no I/O; shared by the GCS (base side) and the Pi relay (rover side).

RTCM3 frame: 0xD3 | 6 reserved bits + 10-bit length | payload | CRC-24Q over everything before it.
"""
from __future__ import annotations

import math

PREAMBLE = 0xD3
MAX_PAYLOAD = 1023
CHUNK = 180                    # GPS_RTCM_DATA.data is 180 bytes
MAX_FRAME_FOR_MAVLINK = CHUNK * 4


def _crc_table() -> list[int]:
    t = []
    for i in range(256):
        c = i << 16
        for _ in range(8):
            c = ((c << 1) ^ 0x1864CFB) if c & 0x800000 else (c << 1)
        t.append(c & 0xFFFFFF)
    return t


_T = _crc_table()


def crc24q(data: bytes) -> int:
    c = 0
    for b in data:
        c = ((c << 8) & 0xFFFFFF) ^ _T[(c >> 16) ^ b]
    return c


def msg_type(frame: bytes) -> int:
    """RTCM message number: first 12 bits of the payload."""
    return (frame[3] << 4) | (frame[4] >> 4)


def build_frame(payload: bytes) -> bytes:
    head = bytes([PREAMBLE, (len(payload) >> 8) & 0x03, len(payload) & 0xFF])
    body = head + payload
    return body + crc24q(body).to_bytes(3, "big")


class Framer:
    """Feed it raw bytes (possibly with NMEA/UBX noise or partial frames); get back complete, CRC-checked RTCM3 frames."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.bad_crc = 0
        self.skipped = 0          # bytes thrown away while hunting for a preamble

    def feed(self, data: bytes) -> list[bytes]:
        self.buf += data
        out = []
        while True:
            i = self.buf.find(PREAMBLE)
            if i < 0:
                self.skipped += len(self.buf); self.buf.clear(); break
            if i:
                self.skipped += i; del self.buf[:i]
            if len(self.buf) < 3:
                break
            n = ((self.buf[1] & 0x03) << 8) | self.buf[2]
            total = n + 6
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            if crc24q(frame[:-3]) == int.from_bytes(frame[-3:], "big") and n >= 2:
                out.append(frame); del self.buf[:total]
            else:
                self.bad_crc += 1; self.skipped += 1; del self.buf[:1]      # false preamble: resync one byte later
        if len(self.buf) > 4096:                                           # never grow without bound on garbage
            self.skipped += len(self.buf); self.buf.clear()
        return out


def fragments(frame: bytes, seq: int) -> list[tuple[int, int, bytes]]:
    """Split one RTCM frame into (flags, len, data[180]) tuples for GPS_RTCM_DATA, or [] if it cannot fit in 4 fragments.

    flags: bit0 = fragmented, bits1-2 = fragment id, bits3-7 = sequence id (ArduPilot reassembles by these).
    A fragmented message whose size is an exact multiple of 180 is closed with an empty fragment so the autopilot knows it ended.
    """
    if len(frame) > MAX_FRAME_FOR_MAVLINK:
        return []
    chunks = [frame[i:i + CHUNK] for i in range(0, len(frame), CHUNK)]
    if len(chunks) > 1 and len(chunks[-1]) == CHUNK and len(chunks) < 4:
        chunks.append(b"")
    frag = len(chunks) > 1
    out = []
    for k, c in enumerate(chunks):
        flags = (1 if frag else 0) | ((k & 0x03) << 1) | ((seq & 0x1F) << 3)
        out.append((flags, len(c), c + b"\x00" * (CHUNK - len(c))))
    return out


def ecef_to_llh(x: float, y: float, z: float) -> tuple[float, float, float]:
    """WGS-84 ECEF metres -> (lat deg, lon deg, height m)."""
    a = 6378137.0; f = 1 / 298.257223563; e2 = f * (2 - f)
    lon = math.atan2(y, x); p = math.hypot(x, y); lat = math.atan2(z, p * (1 - e2)); h = 0.0
    for _ in range(6):
        n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1 - e2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon), h


def parse_1005(frame: bytes) -> dict | None:
    """Base antenna reference point from RTCM 1005/1006 (38-bit signed ECEF in 0.1 mm)."""
    if msg_type(frame) not in (1005, 1006):
        return None
    bits = int.from_bytes(frame[3:-3], "big"); nbits = (len(frame) - 6) * 8

    def field(off: int, n: int, signed=False) -> int:
        v = (bits >> (nbits - off - n)) & ((1 << n) - 1)
        return v - (1 << n) if signed and v >> (n - 1) else v
    x, y, z = (field(o, 38, True) * 1e-4 for o in (34, 74, 114))
    lat, lon, h = ecef_to_llh(x, y, z)
    return {"station_id": field(12, 12), "ecef": [x, y, z], "lat": lat, "lon": lon, "alt": h}
