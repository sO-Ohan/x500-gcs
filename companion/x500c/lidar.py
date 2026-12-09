"""RPLIDAR A2M12 driver (standard SCAN, 256000 baud) + 360-degree sector map in the drone's body frame.

Protocol (Slamtec RPLIDAR interface protocol, A1/A2 family):
  request  : A5 <cmd> [len payload xor-checksum]
  response : A5 5A <len30|mode2 LE> <type>  then data
  SCAN 0x20: 5-byte nodes  b0=quality<<2|(!S)<<1|S, b1=angle_q6[6:0]<<1|1, b2=angle_q6[14:7], b3,b4=dist_q2 LE
"""
from __future__ import annotations
import math
import threading
import time
from dataclasses import dataclass

import numpy as np

CMD_EXPRESS = 0x82
CMD_STOP, CMD_RESET, CMD_SCAN, CMD_GET_INFO, CMD_GET_HEALTH, CMD_SET_MOTOR_PWM = 0x25, 0x40, 0x20, 0x50, 0x52, 0xF0
N_SECTORS = 72                       # 5 degrees each, what ArduPilot's OBSTACLE_DISTANCE expects
SECTOR_DEG = 360.0 / N_SECTORS
NO_OBSTACLE = 65535                  # cm, MAVLink "unknown / no obstacle"


def request(cmd: int, payload: bytes = b"") -> bytes:
    if not payload:
        return bytes([0xA5, cmd])
    pkt = bytes([0xA5, cmd, len(payload)]) + payload
    chk = 0
    for b in pkt:
        chk ^= b
    return pkt + bytes([chk])


def parse_node(b: bytes):
    """-> (new_scan, quality, angle_deg, dist_m) or None if the 5 bytes are not a valid node."""
    s, sinv = b[0] & 1, (b[0] >> 1) & 1
    if s == sinv or not (b[1] & 1):
        return None
    angle = ((b[1] >> 1) | (b[2] << 7)) / 64.0
    dist = (b[3] | (b[4] << 8)) / 4.0 / 1000.0
    return bool(s), b[0] >> 2, angle, dist


def make_node(new_scan: bool, quality: int, angle_deg: float, dist_m: float) -> bytes:
    """Inverse of parse_node (used by the simulator and the tests)."""
    s = 1 if new_scan else 0
    aq = int(round(angle_deg * 64)) & 0x7FFF
    dq = int(round(dist_m * 4000)) & 0xFFFF
    return bytes([(quality << 2) | ((1 - s) << 1) | s, ((aq & 0x7F) << 1) | 1, (aq >> 7) & 0xFF, dq & 0xFF, dq >> 8])


def express_packet_ok(p: bytes) -> bool:
    """EXPRESS scan packet (84 bytes): sync nibbles 0xA/0x5, 8-bit checksum split over the two header bytes, = XOR of the rest."""
    if len(p) != 84 or (p[0] >> 4) != 0xA or (p[1] >> 4) != 0x5:
        return False
    chk = 0
    for b in p[2:]:
        chk ^= b
    return chk == ((p[0] & 0xF) | ((p[1] & 0xF) << 4))


def express_nodes(prev_start_deg: float, cur_start_deg: float, cabins: bytes):
    """Decode the 16 cabins (80 bytes, 32 points) of the PREVIOUS packet; the next packet's start angle gives the angle step.
    -> list of (angle_deg clockwise, dist_m); dist 0 = no return."""
    inc = ((cur_start_deg - prev_start_deg) % 360.0) / 32.0
    cur = prev_start_deg
    out = []
    for k in range(16):
        c = cabins[k * 5:k * 5 + 5]
        da1, da2, off = c[0] | (c[1] << 8), c[2] | (c[3] << 8), c[4]
        o1 = (off & 0xF) | ((da1 & 3) << 4)
        o2 = (off >> 4) | ((da2 & 3) << 4)
        for dq2, o in (((da1 & 0xFFFC), o1), ((da2 & 0xFFFC), o2)):
            out.append(((cur - o / 8.0) % 360.0, dq2 / 4.0 / 1000.0))
            cur += inc
    return out


@dataclass
class Scan:
    t: float
    dist_m: np.ndarray        # shape (72,), metres, nan = nothing seen in that sector. index k = body angle k*5 deg (clockwise from nose)
    n_points: int

    def sector_cm(self) -> list[int]:
        out = []
        for d in self.dist_m:
            out.append(NO_OBSTACLE if not np.isfinite(d) else int(min(d * 100, 65534)))
        return out

    def min_in(self, centre_deg: float, half_width_deg: float) -> float:
        """Nearest return inside a wedge of the body frame (nan if none)."""
        vals = []
        for k in range(N_SECTORS):
            a = k * SECTOR_DEG
            if abs((a - centre_deg + 180) % 360 - 180) <= half_width_deg + SECTOR_DEG / 2 and np.isfinite(self.dist_m[k]):
                vals.append(self.dist_m[k])
        return float(min(vals)) if vals else float("nan")


    def corridor_free(self, centre_deg: float, half_width_m: float = 0.5, default: float = float("nan")) -> float:
        """Free distance straight along `centre_deg` inside a corridor `2*half_width_m` wide (drone-wide), i.e. how far the drone could
        fly that way before hitting something. Side walls seen at shallow angles do NOT count."""
        best = float("inf")
        for k in range(N_SECTORS):
            d = self.dist_m[k]
            if not np.isfinite(d):
                continue
            rel = math.radians(k * SECTOR_DEG - centre_deg)
            along, across = d * math.cos(rel), d * math.sin(rel)
            if along > 0 and abs(across) <= half_width_m:
                best = min(best, along)
        return default if best == float("inf") else best


class ScanBuilder:
    """Collects raw (angle, dist) points of one revolution and turns them into a 72-sector body-frame Scan."""

    def __init__(self, yaw_offset_deg=0.0, clockwise=True, min_valid=0.2, max_valid=11.0, mask_deg=()):
        self.yaw_offset, self.cw = yaw_offset_deg, clockwise
        self.min_valid, self.max_valid, self.mask = min_valid, max_valid, [tuple(m) for m in mask_deg]
        self.pts: list[tuple[float, float]] = []
        self.last_pts: list[tuple[float, float]] = []      # raw points of the last full revolution (for the sensor view)
        self.n_raw = 0                                      # every node of this revolution, including 'no return' ones: proves the lidar is spinning and talking

    def _masked(self, a, dist=0.0):
        """mask entry = [lo, hi] (ignore the whole wedge) or [lo, hi, max_m] (ignore only returns closer than max_m: e.g. a cable in front)."""
        for m in self.mask:
            lo, hi = m[0], m[1]
            if len(m) > 2 and dist > m[2]:
                continue
            if lo <= hi:
                if lo <= a <= hi:
                    return True
            elif a >= lo or a <= hi:
                return True
        return False

    def add(self, angle_deg: float, dist_m: float):
        if dist_m < self.min_valid or dist_m > self.max_valid:
            return
        body = (self.yaw_offset + (angle_deg if self.cw else -angle_deg)) % 360.0
        if self._masked(body, dist_m):
            return
        self.pts.append((body, dist_m))

    def finish(self, t: float) -> Scan | None:
        pts, self.pts = self.pts, []
        raw, self.n_raw = self.n_raw, 0
        if len(pts) >= 60: self.last_pts = pts
        elif raw >= 150:                        # spinning and talking, but almost nothing within range (open space, far walls): that is "nothing near", NOT "no data"
            self.last_pts = pts
            return self._scan_from(pts, t) if pts else Scan(t, np.full(N_SECTORS, np.nan), 0)      # every real return is kept, however few
        else:                                   # a real revolution has hundreds of nodes: too few = the lidar has stalled
            return None
        return self._scan_from(pts, t)

    def _scan_from(self, pts, t: float) -> Scan:
        a = np.array([p[0] for p in pts]); d = np.array([p[1] for p in pts])
        idx = np.floor((a + SECTOR_DEG / 2) / SECTOR_DEG).astype(int) % N_SECTORS   # sector k is centred on k*5 deg
        out = np.full(N_SECTORS, np.nan)
        for k in range(N_SECTORS):
            sel = d[idx == k]
            if sel.size:
                out[k] = np.percentile(sel, 20) if sel.size >= 4 else sel.min()   # robust nearest: ignores single noise points
        return Scan(t, out, len(pts))


class RPLidar:
    """Threaded RPLIDAR reader. `latest()` returns the newest complete Scan (or None)."""

    def __init__(self, port, baud=256000, motor_pwm=600, scan_mode="standard", **builder_kw):
        import serial
        self.ser = serial.Serial(); self.ser.port, self.ser.baudrate, self.ser.timeout = port, baud, 0.2
        self.ser.dtr = True                             # set BEFORE opening: opening with DTR low would switch the motor on at full power at once
        self.ser.open()
        self.motor_pwm = motor_pwm
        self.scan_mode, self.mode_used = scan_mode, "standard"
        self.builder = ScanBuilder(**builder_kw)
        self._scan: Scan | None = None
        self._lock = threading.Lock()
        self._run = False
        self.rev_count = 0
        self.error = ""

    # ---- bring-up -------------------------------------------------------
    def start(self):
        s = self.ser
        s.dtr = False                                   # motor enable (A1-style adapters) BEFORE the reset: this is the sequence that revives a stuck lidar
        s.write(request(CMD_RESET)); time.sleep(2.5)    # a lidar left mid-scan by a power cut can sit mute until it is reset
        s.reset_input_buffer()
        s.write(request(CMD_STOP)); time.sleep(0.05)
        s.reset_input_buffer()
        for pwm in (300, int(self.motor_pwm)):          # two-step spin-up
            s.write(request(CMD_SET_MOTOR_PWM, int(pwm).to_bytes(2, "little"))); time.sleep(0.5)
        time.sleep(2.0)                                 # let the motor reach speed
        s.reset_input_buffer()
        if self.scan_mode == "express":                 # 8 kSa/s instead of 4: twice the points per turn
            s.write(request(CMD_EXPRESS, bytes([1, 0, 0, 0, 0])))     # working mode 1 = Express (A2M12 mode list)
            d = s.read(7)
            if len(d) == 7 and d[0] == 0xA5 and d[1] == 0x5A and d[6] == 0x82:
                self.mode_used = "express"
            else:
                s.write(request(CMD_STOP)); time.sleep(0.1); s.reset_input_buffer()
        if self.mode_used == "standard":
            s.write(request(CMD_SCAN))
            d = s.read(7)
        if self.mode_used == "standard" and (len(d) != 7 or d[0] != 0xA5 or d[1] != 0x5A or d[6] != 0x81):
            raise RuntimeError(f"RPLIDAR did not answer SCAN (got {d.hex() or 'nothing'}); check port/baud/power")
        self._run = True
        threading.Thread(target=self._loop_express if self.mode_used == "express" else self._loop, daemon=True).start()

    def stop(self):
        self._run = False
        try:
            self.ser.write(request(CMD_STOP)); time.sleep(0.05)
            self.ser.write(request(CMD_SET_MOTOR_PWM, (0).to_bytes(2, "little")))
            self.ser.dtr = True
            self.ser.close()
        except Exception:
            pass

    def _loop(self):
        buf = bytearray()
        try:
            while self._run:
                chunk = self.ser.read(2048)
                if not chunk:
                    continue
                buf += chunk
                i = 0
                while len(buf) - i >= 5:
                    n = parse_node(bytes(buf[i:i + 5]))
                    if n is None:
                        i += 1                          # resync byte by byte
                        continue
                    i += 5
                    new_scan, q, ang, dist = n
                    if new_scan:
                        sc = self.builder.finish(time.monotonic())
                        if sc is not None:
                            with self._lock:
                                self._scan = sc
                            self.rev_count += 1
                    self.builder.n_raw += 1                  # any node, valid or not: the lidar is alive
                    if q > 0 and dist > 0:
                        self.builder.add(ang, dist)
                del buf[:i]
        except Exception as e:                           # serial unplugged etc.
            self.error = repr(e)
            self._run = False

    def _loop_express(self):
        buf = bytearray(); prev = None; last_ang = 0.0
        try:
            while self._run:
                chunk = self.ser.read(2048)
                if not chunk:
                    continue
                buf += chunk
                while len(buf) >= 84:
                    if not express_packet_ok(bytes(buf[:84])):
                        del buf[:1]                     # resync byte by byte
                        continue
                    p = bytes(buf[:84]); del buf[:84]
                    start = ((p[2] | (p[3] << 8)) & 0x7FFF) / 64.0
                    if prev is not None:
                        for ang, dist in express_nodes(prev[0], start, prev[1]):
                            if ang < last_ang - 180.0:   # angle wrapped: a revolution is complete
                                sc = self.builder.finish(time.monotonic())
                                if sc is not None:
                                    with self._lock:
                                        self._scan = sc
                                    self.rev_count += 1
                            last_ang = ang
                            self.builder.n_raw += 1
                            if dist > 0:
                                self.builder.add(ang, dist)
                    prev = (start, p[4:])
        except Exception as e:
            self.error = repr(e)
            self._run = False

    def latest(self) -> Scan | None:
        with self._lock:
            return self._scan

    def latest_points(self):
        return list(self.builder.last_pts)
