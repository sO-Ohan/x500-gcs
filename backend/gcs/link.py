"""MAVLink link manager: one reader thread, a live telemetry snapshot, params, commands and calibrations.

Everything the UI needs is derived here; server.py is just a thin HTTP/WebSocket wrapper.
"""
from __future__ import annotations

import glob
import os
import math
import queue
import threading
import time
from collections import deque
from typing import Any, Callable

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as apm

COPTER_MODES = {0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL",
                7: "CIRCLE", 9: "LAND", 11: "DRIFT", 13: "SPORT", 14: "FLIP", 15: "AUTOTUNE", 16: "POSHOLD",
                17: "BRAKE", 18: "THROW", 19: "AVOID_ADSB", 20: "GUIDED_NOGPS", 21: "SMART_RTL",
                22: "FLOWHOLD", 23: "FOLLOW", 24: "ZIGZAG", 25: "SYSTEMID", 26: "AUTOROTATE", 27: "AUTO_RTL"}
MODE_BY_NAME = {v: k for k, v in COPTER_MODES.items()}

SENSOR_BITS = {  # MAV_SYS_STATUS_SENSOR_*
    1: "3D gyro", 2: "3D accel", 4: "3D mag", 8: "Abs pressure", 16: "Diff pressure", 32: "GPS", 64: "Optical flow",
    128: "Vision position", 256: "Laser position", 512: "External ground truth", 1024: "Angular rate control",
    2048: "Attitude stabilization", 4096: "Yaw position", 8192: "Z altitude control", 16384: "XY position control",
    32768: "Motor outputs", 65536: "RC receiver", 131072: "3D gyro 2", 262144: "3D accel 2", 524288: "3D mag 2",
    1048576: "Geofence", 2097152: "AHRS", 4194304: "Terrain", 8388608: "Reverse motor", 16777216: "Logging",
    33554432: "Battery", 67108864: "Proximity", 134217728: "Satellite comm", 268435456: "Pre-arm check",
    536870912: "Obstacle avoidance", 1073741824: "Propulsion",
}

# messages -> Hz requested from the autopilot
STREAMS = {
    "ATTITUDE": 20, "GLOBAL_POSITION_INT": 10, "GPS_RAW_INT": 2, "GPS2_RAW": 1, "SYS_STATUS": 2,
    "BATTERY_STATUS": 1, "VFR_HUD": 5, "RC_CHANNELS": 5, "SERVO_OUTPUT_RAW": 8, "VIBRATION": 2,
    "EKF_STATUS_REPORT": 2, "RAW_IMU": 4, "SCALED_IMU2": 4, "SCALED_IMU3": 2, "POWER_STATUS": 1,
    "DISTANCE_SENSOR": 5, "OPTICAL_FLOW": 15, "HOME_POSITION": 0.5, "MISSION_CURRENT": 1,
    "NAV_CONTROLLER_OUTPUT": 2, "TERRAIN_REPORT": 0.2, "SYSTEM_TIME": 0.5, "AHRS2": 2, "MEMINFO": 0.5,
    "MCU_STATUS": 0.5, "HWSTATUS": 0.5, "RANGEFINDER": 5, "MAG_CAL_PROGRESS": 5, "MAG_CAL_REPORT": 2,
    "LOCAL_POSITION_NED": 5,                     # position nudges (gcs/nudge.py) work in the EKF local frame
}
# streams the autopilot always sends once asked (others depend on hardware/state, e.g. DISTANCE_SENSOR, MAG_CAL_*)
TRACKED_STREAMS = {"ATTITUDE", "GLOBAL_POSITION_INT", "GPS_RAW_INT", "GPS2_RAW", "SYS_STATUS", "BATTERY_STATUS", "VFR_HUD",
                   "RC_CHANNELS", "SERVO_OUTPUT_RAW", "VIBRATION", "EKF_STATUS_REPORT", "HOME_POSITION", "LOCAL_POSITION_NED"}


def _endpoints() -> list[dict]:
    import json as _json, pathlib as _pl
    try:
        return _json.loads((_pl.Path(__file__).resolve().parents[2] / "profile" / "endpoints.json").read_text())
    except Exception:
        return []


def _probe(device: str, baud: int) -> bool:
    """Is there an autopilot heartbeat on this link right now? (used to decide when to return to the primary link)"""
    try:
        mm = mavutil.mavlink_connection(device, baud=baud, source_system=255, source_component=191)
        try:
            t0 = time.time()
            while time.time() - t0 < 4.0:
                h = mm.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
                if h is not None and h.type not in (6, 18, 27) and h.autopilot != 8:
                    return True
            return False
        finally:
            mm.close()
    except Exception:
        return False


def list_ports() -> list[dict]:
    """Serial candidates, Pixhawk-ish first."""
    out = []
    try:                                              # network endpoints, e.g. the Raspberry Pi MAVLink bridge: profile/endpoints.json
        import json as _json, pathlib as _pl
        ep = _pl.Path(__file__).resolve().parents[2] / "profile" / "endpoints.json"
        if ep.exists():
            for e in _json.loads(ep.read_text()):
                out.append({"device": e["device"], "label": e.get("label", e["device"]), "likely": True})
    except Exception:
        pass
    for p in sorted(glob.glob("/dev/serial/by-id/*")):
        out.append({"device": p, "label": p.split("/")[-1], "likely": "Pixhawk" in p or "ArduPilot" in p or "Holybro" in p})
    try:
        from serial.tools import list_ports as lp
        seen = {o["device"] for o in out}
        for sp in lp.comports():
            if sp.device in seen or any(sp.device == __import__("os").path.realpath(o["device"]) for o in out):
                continue
            out.append({"device": sp.device, "label": f"{sp.device} {sp.description}",
                        "likely": (sp.vid == 0x3162) or ("Pixhawk" in (sp.description or ""))})
    except Exception:
        pass
    out.sort(key=lambda o: (not o["likely"], not o["device"].startswith("tcp:"), o["device"]))
    return out


class Link:
    def __init__(self) -> None:
        self.m: Any = None
        self.log_q: queue.Queue = queue.Queue()      # LOG_ENTRY / LOG_DATA replies for log list/download
        self.device: str | None = None
        self.lock = threading.RLock()
        self.running = False
        self.thread: threading.Thread | None = None
        self.radio: dict | None = None
        self._gen = 0                                  # bumped per connection, so a superseded thread (e.g. stuck resolving pi4.local) exits without touching the new port
        self.msgs: dict[str, Any] = {}
        self.msg_t: dict[str, float] = {}
        self.msg_n: dict[str, int] = {}
        self.rx_bytes = 0
        self.status_log: deque = deque(maxlen=300)
        self.events: deque = deque(maxlen=500)          # for websocket push (seq, dict)
        self.ev_seq = 0
        self.sysid = 1
        self.compid = 1
        self.hb_t = 0.0
        self.connected = False
        self.fw = {}
        self.params: dict[str, dict] = {}
        self.param_count = 0
        self.param_missing: list[int] = []
        self._fetch_lock = threading.Lock()
        self.mission_q: queue.Queue = queue.Queue()
        self.tune_active = False
        self.tune_old_mask: float | None = None
        self.samples: deque = deque(maxlen=6000)      # high-rate tuning samples for the scope
        self.sample_seq = 0
        self._mission_lock = threading.Lock()
        self.param_event = threading.Event()
        self.pending_ack: dict[int, dict] = {}
        self.cal = {"accel": {"active": False}, "mag": {"active": False, "progress": {}, "report": {}}}
        self.error: str | None = None
        self._interval_set = False
        self.listeners: list[Callable[[dict], None]] = []
        self._last_gcs_hb = 0.0
        self.fo = {"primary": None, "on_backup": False, "since": 0.0, "last_probe": 0.0}      # automatic failover: Pi bridge -> SiK radio -> back
        self._fo_thread = None

    # ------------------------------------------------------------------ connection
    def _start(self, device: str, baud: int) -> None:
        self.disconnect()
        self.device = device
        self.error = None
        self.running = True
        self._gen += 1
        self.thread = threading.Thread(target=self._run, args=(device, baud, self._gen), daemon=True, name="mavlink-rx")
        self.thread.start()

    def connect(self, device: str, baud: int = 115200) -> None:
        """Connect. If `device` is the primary endpoint in profile/endpoints.json and a backup exists, the link fails over to the backup
        (e.g. the SiK radio) when it is lost for 6 s, and returns to the primary once it answers again."""
        eps = _endpoints()
        prim = next((e for e in eps if e["device"] == device and e.get("role") == "primary"), None)
        self.fo.update(primary=(device, baud) if prim and any(e.get("role") == "backup" for e in eps) else None,
                       on_backup=False, since=time.time(), last_probe=0.0)
        self._start(device, baud)
        if self._fo_thread is None or not self._fo_thread.is_alive():
            self._fo_thread = threading.Thread(target=self._failover_loop, daemon=True, name="link-failover")
            self._fo_thread.start()

    def _failover_loop(self) -> None:
        while True:
            time.sleep(1.0)
            try:
                fo = self.fo
                if not fo["primary"]:
                    continue
                now = time.time()
                if not fo["on_backup"]:
                    if not self.connected and now - max(fo["since"], self.hb_t) > 6.0:
                        bk = next((e for e in _endpoints() if e.get("role") == "backup" and (e["device"].startswith("tcp:") or os.path.exists(e["device"]))), None)
                        if bk:
                            fo.update(on_backup=True, since=now, last_probe=now)
                            self._emit("link", state="failover", device=bk["device"])
                            self._start(bk["device"], int(bk.get("baud", 57600)))
                elif now - fo["since"] > 10.0 and now - fo["last_probe"] > 10.0:
                    fo["last_probe"] = now
                    if _probe(fo["primary"][0], fo["primary"][1]):
                        fo.update(on_backup=False, since=now)
                        self._emit("link", state="failback", device=fo["primary"][0])
                        self._start(*fo["primary"])
            except Exception:
                pass

    def disconnect(self) -> None:
        self.running = False
        if self.thread and self.thread.is_alive() and threading.current_thread() is not self.thread:
            self.thread.join(timeout=3)
        with self.lock:
            if self.m is not None:
                try:
                    self.m.close()
                except Exception:
                    pass
            self.m = None
            self.connected = False
            self.msgs.clear(); self.msg_t.clear(); self.msg_n.clear()
            self._interval_set = False

    def _emit(self, kind: str, **data) -> None:
        self.ev_seq += 1
        ev = {"seq": self.ev_seq, "t": time.time(), "kind": kind, **data}
        self.events.append(ev)

    def _run(self, device: str, baud: int, gen: int) -> None:
        current = lambda: self.running and gen == self._gen
        while current():
            m = None
            try:
                m = mavutil.mavlink_connection(device, baud=baud, source_system=255, source_component=190,      # outside the lock: name lookups can retry for seconds
                                               dialect="ardupilotmega")
                with self.lock:
                    if not current():
                        m.close()
                        return
                    self.m = m
                self.error = None
                self._loop(m, current)
            except Exception as e:  # noqa: BLE001
                with self.lock:
                    try:
                        if m: m.close()
                    except Exception:
                        pass
                    if not current():
                        return
                    self.m = None
                self.error = f"{type(e).__name__}: {e}"
                self.connected = False
                time.sleep(1.5)

    def _loop(self, m, current: Callable[[], bool]) -> None:
        while current():
            now = time.time()
            if now - self._last_gcs_hb > 1.0:
                with self.lock:
                    m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self._last_gcs_hb = now
            msg = m.recv_match(blocking=True, timeout=0.2)
            if self.connected and now - self.hb_t > 4.0:
                self.connected = False
                self._interval_set = False
                self._emit("link", state="lost")
            if msg is None:
                continue
            t = msg.get_type()
            if t == "BAD_DATA":
                continue
            self._dispatch(msg, t)

    # ------------------------------------------------------------------ dispatch
    def _dispatch(self, msg, t: str) -> None:
        now = time.time()
        src = msg.get_srcSystem()
        if t == "RADIO_STATUS":                      # sent by the SiK radios under their own system id
            self.radio = {"rssi": msg.rssi, "remrssi": msg.remrssi, "noise": msg.noise, "remnoise": msg.remnoise, "txbuf": msg.txbuf, "rxerrors": msg.rxerrors, "t": now}
            return
        if t == "HEARTBEAT":
            if msg.type in (mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                            mavutil.mavlink.MAV_TYPE_GIMBAL) or msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                return
            self.hb_t = now
            if not self.connected:
                self.connected = True
                self.sysid, self.compid = src, msg.get_srcComponent()
                self.cal = {"accel": {"active": False}, "mag": {"active": False, "progress": {}, "report": {}}}
                self.m.target_system, self.m.target_component = self.sysid, self.compid
                self._emit("link", state="up", sysid=self.sysid)
            if not self._interval_set:
                self._interval_set = True
                threading.Thread(target=self._setup_streams, daemon=True).start()
        elif src != self.sysid and self.connected:
            return
        self.msgs[t] = msg
        self.msg_t[t] = now
        self.msg_n[t] = self.msg_n.get(t, 0) + 1
        if self.tune_active and t in ("PID_TUNING", "ATTITUDE", "ATTITUDE_TARGET"):
            self._sample(msg, t, now)

        if t == "STATUSTEXT":
            text = msg.text if isinstance(msg.text, str) else msg.text.decode(errors="ignore")
            ent = {"t": now, "sev": msg.severity, "text": text.strip("\x00 ")}
            self.status_log.append(ent)
            self._emit("statustext", **ent)
            self._on_statustext(ent)
        elif t in ("LOG_ENTRY", "LOG_DATA"):
            self.log_q.put(msg)
        elif t in ("MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK", "MISSION_COUNT", "MISSION_ITEM_INT"):
            self.mission_q.put(msg)
        elif t == "PARAM_VALUE":
            self.params[msg.param_id] = {"value": msg.param_value, "type": msg.param_type, "index": msg.param_index}
            self.param_count = msg.param_count
            self.param_event.set()
        elif t == "COMMAND_ACK":
            p = self.pending_ack.get(msg.command)
            if p is not None:
                p["result"] = msg.result
                p["event"].set()
        elif t == "COMMAND_LONG":
            if msg.command == 42429:      # MAV_CMD_ACCELCAL_VEHICLE_POS
                pos = int(msg.param1)
                names = {1: "level", 2: "left", 3: "right", 4: "nosedown", 5: "noseup", 6: "back"}
                if pos == 16777215:
                    self.cal["accel"].update(active=False, done=True, ok=True, waiting=None)
                    self._emit("cal", what="accel", state="success")
                elif pos == 16777216:
                    self.cal["accel"].update(active=False, done=True, ok=False, waiting=None)
                    self._emit("cal", what="accel", state="failed")
                elif pos in names:
                    self.cal["accel"].update(active=True, waiting=names[pos])
                    self._emit("cal", what="accel", state="need", position=names[pos])
        elif t == "MAG_CAL_PROGRESS":
            self.cal["mag"]["active"] = True
            self.cal["mag"]["progress"][msg.compass_id] = {"pct": msg.completion_pct, "status": msg.cal_status,
                                                           "attempt": msg.attempt}
            self.cal["mag"]["last"] = now
        elif t == "MAG_CAL_REPORT":
            self.cal["mag"]["report"][msg.compass_id] = {
                "status": msg.cal_status, "fitness": msg.fitness, "autosaved": msg.autosaved,
                "ofs": [msg.ofs_x, msg.ofs_y, msg.ofs_z], "diag": [msg.diag_x, msg.diag_y, msg.diag_z],
                "orientation_confidence": msg.orientation_confidence}
            self._emit("cal", what="mag", state="report", compass=msg.compass_id, status=msg.cal_status,
                       fitness=msg.fitness)
            if len(self.cal["mag"]["report"]) >= len(self.cal["mag"]["progress"]):
                self.cal["mag"]["active"] = False

    # ------------------------------------------------------------------ dataflash logs (on the Pixhawk SD card)
    def log_list(self, timeout: float = 10.0) -> list[dict]:
        while not self.log_q.empty():
            self.log_q.get_nowait()
        with self.lock:
            self.m.mav.log_request_list_send(self.sysid, self.compid, 0, 0xFFFF)
        out: dict[int, dict] = {}; total = None; t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                msg = self.log_q.get(timeout=0.5)
            except queue.Empty:
                if total == 0 or (total is not None and len(out) >= total):
                    break
                continue
            if msg.get_type() != "LOG_ENTRY":
                continue
            total = msg.num_logs
            if msg.size or msg.time_utc:
                out[msg.id] = {"id": msg.id, "size": msg.size, "time_utc": msg.time_utc}
            else:
                out[msg.id] = {"id": msg.id, "size": 0, "time_utc": 0}
            if total is not None and len(out) >= total:
                break
        return [out[k] for k in sorted(out)]

    def log_download(self, log_id: int, size: int, path: str, progress: dict | None = None, timeout: float = 600.0) -> int:
        """Fetch one log into `path`. Re-requests from the first gap until the file is complete."""
        buf = bytearray(size); have = set(); t0 = time.time(); ofs_req = 0
        while time.time() - t0 < timeout:
            missing = next((o for o in range(0, size, 90) if o not in have), None)
            if missing is None:
                break
            while not self.log_q.empty():
                self.log_q.get_nowait()
            with self.lock:
                self.m.mav.log_request_data_send(self.sysid, self.compid, log_id, missing, size - missing)
            last = time.time()
            while time.time() - last < 2.5 and time.time() - t0 < timeout:
                try:
                    msg = self.log_q.get(timeout=0.5)
                except queue.Empty:
                    continue
                if msg.get_type() != "LOG_DATA" or msg.id != log_id:
                    continue
                last = time.time()
                n = min(msg.count, size - msg.ofs)
                if n > 0:
                    buf[msg.ofs:msg.ofs + n] = bytes(msg.data[:n]); have.add(msg.ofs)
                if progress is not None:
                    progress["done"] = min(size, len(have) * 90); progress["size"] = size
                if msg.ofs + 90 >= size:
                    break
        with self.lock:
            self.m.mav.log_request_end_send(self.sysid, self.compid)
        open(path, "wb").write(bytes(buf))
        return len(have) * 90

    def _on_statustext(self, ent: dict) -> None:
        t = ent["text"].lower()
        if self.cal["accel"].get("active") and "calibrat" in t and not t.startswith("prearm"):
            self.cal["accel"]["last_text"] = ent["text"]

    def _setup_streams(self) -> None:
        time.sleep(0.5)
        for name, hz in STREAMS.items():
            try:
                msgid = getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{name}")
            except AttributeError:
                continue
            self.send_command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msgid, int(1e6 / hz), wait=False)
            time.sleep(0.03)
        self.send_command(mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, wait=False)
        t_req = time.time()
        try:                                    # cache the full parameter list once per connection
            if not self.param_count or len(self.params) < self.param_count:
                self.fetch_params()
        except Exception as e:  # noqa: BLE001
            self.error = f"param fetch: {e}"
        self._retry_streams(t_req)

    def _retry_streams(self, t_req: float) -> None:
        """Over the SiK radio some SET_MESSAGE_INTERVAL requests get lost: re-ask (with an ACK) for streams that never started."""
        self.stream_acks: dict[str, int | None] = {}
        for _ in range(3):
            time.sleep(4)
            if not self.connected or self.m is None:
                return
            missing = [n for n in STREAMS if n in TRACKED_STREAMS and (self.msg_t.get(n, 0) < t_req or time.time() - self.msg_t[n] > 5)]
            if not missing:
                return
            for name in missing:
                try:
                    self.stream_acks[name] = self.send_command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                                                               getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{name}"), int(1e6 / STREAMS[name]), timeout=2.0)
                except Exception:  # noqa: BLE001
                    pass

    # ------------------------------------------------------------------ commands
    def send_command(self, cmd: int, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0, wait=True, timeout=3.0) -> int | None:
        if self.m is None:
            raise RuntimeError("not connected")
        ev = threading.Event()
        rec = {"event": ev, "result": None}
        if wait:
            self.pending_ack[cmd] = rec
        with self.lock:
            self.m.mav.command_long_send(self.sysid, self.compid, cmd, 0, p1, p2, p3, p4, p5, p6, p7)
        if not wait:
            return None
        ev.wait(timeout)
        self.pending_ack.pop(cmd, None)
        return rec["result"]

    # ------------------------------------------------------------------ parameters
    def fetch_params(self, timeout: float = 90.0, force: bool = True) -> int:
        """Request the whole list, then re-request any missing indices (USB bursts can drop a few).
        Only one fetch runs at a time; a concurrent caller waits and reuses the result."""
        if self.m is None:
            raise RuntimeError("not connected")
        if not self._fetch_lock.acquire(blocking=False):
            with self._fetch_lock:
                return len(self.params)
        try:
            return self._fetch_params(timeout)
        finally:
            self._fetch_lock.release()

    def _fetch_params(self, timeout: float) -> int:
        self.params = {}
        self.param_count = 0
        with self.lock:
            self.m.mav.param_request_list_send(self.sysid, self.compid)
        t0 = last = time.time()
        n = 0
        while time.time() - t0 < timeout:
            if len(self.params) != n:
                n, last = len(self.params), time.time()
            if self.param_count and len(self.params) >= self.param_count:
                break
            if n and time.time() - last > 3:
                break
            time.sleep(0.1)
        for _ in range(5):
            if not self.param_count:
                break
            have = {v["index"] for v in self.params.values()}
            missing = [i for i in range(self.param_count) if i not in have]
            if not missing:
                break
            for i in missing:
                with self.lock:
                    self.m.mav.param_request_read_send(self.sysid, self.compid, b"", i)
                time.sleep(0.03)
            time.sleep(1.2)
        self.param_missing = sorted(set(range(self.param_count)) - {v["index"] for v in self.params.values()})
        return len(self.params)

    def set_param(self, name: str, value: float, timeout: float = 3.0, retries: int = 3) -> tuple[bool, float | None]:
        ptype = self.params.get(name, {}).get("type", mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        for _ in range(retries):
            self.param_event.clear()
            with self.lock:
                self.m.mav.param_set_send(self.sysid, self.compid, name.encode(), float(value), ptype)
            t0 = time.time()
            while time.time() - t0 < timeout:
                p = self.params.get(name)
                if p and math.isclose(p["value"], float(value), rel_tol=1e-5, abs_tol=1e-6) and time.time() - t0 > 0.01:
                    # make sure it's an echo from after our set
                    if self.msg_t.get("PARAM_VALUE", 0) >= t0:
                        return True, p["value"]
                time.sleep(0.03)
        return False, self.params.get(name, {}).get("value")

    def read_param(self, name: str, timeout: float = 2.0) -> float | None:
        t0 = time.time()
        with self.lock:
            self.m.mav.param_request_read_send(self.sysid, self.compid, name.encode(), -1)
        while time.time() - t0 < timeout:
            if self.msg_t.get("PARAM_VALUE", 0) >= t0 and name in self.params:
                return self.params[name]["value"]
            time.sleep(0.03)
        return None

    # ------------------------------------------------------------------ high level actions
    def arm(self, arm: bool) -> int | None:
        return self.send_command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1 if arm else 0)

    def kill(self) -> int | None:
        """Emergency stop: force-disarm (magic 21196) so the motors cut even in a flight state. Only ever reduces thrust."""
        return self.send_command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)

    def set_mode(self, mode: str) -> bool:
        if mode not in MODE_BY_NAME:
            raise ValueError(f"unknown mode {mode}")
        with self.lock:
            self.m.mav.set_mode_send(self.sysid, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MODE_BY_NAME[mode])
        return True

    def reboot(self) -> None:
        self.send_command(mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1, wait=False)
        self.connected = False
        self._interval_set = False

    def calibrate(self, what: str) -> int | None:
        C = mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION
        if what == "gyro": return self.send_command(C, 1)
        if what == "baro": return self.send_command(C, 0, 0, 1)
        if what == "level": return self.send_command(C, 0, 0, 0, 0, 2)
        if what == "accel":
            self.cal["accel"] = {"active": True, "waiting": None, "done": False}
            return self.send_command(C, 0, 0, 0, 0, 1)
        raise ValueError(what)

    def accel_confirm(self, position: str) -> None:
        pos = {"level": 1, "left": 2, "right": 3, "nosedown": 4, "noseup": 5, "back": 6}[position]
        with self.lock:
            self.m.mav.command_long_send(self.sysid, self.compid, 42429, 0, pos, 0, 0, 0, 0, 0, 0)
        self.cal["accel"]["waiting"] = None

    def mag_cal_start(self, mask: int = 0) -> int | None:
        self.cal["mag"] = {"active": True, "progress": {}, "report": {}, "started": time.time()}
        return self.send_command(42424, mask, 0, 0, 0, 0)    # mask, retry=0, autosave=0 (we accept explicitly)

    def mag_cal_accept(self, mask: int = 0) -> int | None:
        return self.send_command(42425, mask)

    def mag_cal_cancel(self, mask: int = 0) -> int | None:
        r = self.send_command(42426, mask)
        self.cal["mag"]["active"] = False
        return r

    # ------------------------------------------------------------------ geofence (MAVLink mission protocol, type FENCE)
    FENCE = 1                                            # MAV_MISSION_TYPE_FENCE

    def _mq_get(self, types, timeout=4.0):
        end = time.time() + timeout
        while time.time() < end:
            try:
                m = self.mission_q.get(timeout=0.2)
            except queue.Empty:
                continue
            if m.get_type() in types:
                return m
        raise TimeoutError("autopilot did not answer the fence protocol")

    def fence_upload(self, points: list[tuple[float, float]]) -> dict:
        """Replace the polygon fence with one inclusion polygon (>=3 vertices) or clear it (empty list)."""
        if self.m is None:
            raise RuntimeError("not connected")
        with self._mission_lock:
            while not self.mission_q.empty():
                self.mission_q.get_nowait()
            mav = self.m.mav
            if not points:
                with self.lock:
                    mav.mission_clear_all_send(self.sysid, self.compid, mission_type=self.FENCE)
                ack = self._mq_get(("MISSION_ACK",))
                return {"ok": ack.type == 0, "count": 0, "ack": ack.type}
            if len(points) < 3:
                raise ValueError("a polygon needs at least 3 vertices")
            with self.lock:
                mav.mission_count_send(self.sysid, self.compid, len(points), mission_type=self.FENCE)
            sent = 0
            while True:
                m = self._mq_get(("MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"))
                if m.get_type() == "MISSION_ACK":
                    return {"ok": m.type == 0 and sent == len(points), "count": sent, "ack": m.type}
                seq = m.seq
                lat, lon = points[seq]
                with self.lock:
                    mav.mission_item_int_send(self.sysid, self.compid, seq, 0, 5001, 0, 0, len(points), 0, 0, 0,
                                              int(lat * 1e7), int(lon * 1e7), 0, mission_type=self.FENCE)
                sent = max(sent, seq + 1)

    def fence_download(self) -> list[dict]:
        if self.m is None:
            raise RuntimeError("not connected")
        with self._mission_lock:
            while not self.mission_q.empty():
                self.mission_q.get_nowait()
            mav = self.m.mav
            with self.lock:
                mav.mission_request_list_send(self.sysid, self.compid, mission_type=self.FENCE)
            cnt = self._mq_get(("MISSION_COUNT",)).count
            items = []
            for i in range(cnt):
                with self.lock:
                    mav.mission_request_int_send(self.sysid, self.compid, i, mission_type=self.FENCE)
                it = self._mq_get(("MISSION_ITEM_INT",))
                items.append({"seq": it.seq, "cmd": it.command, "lat": it.x / 1e7, "lon": it.y / 1e7, "p1": it.param1, "p2": it.param2})
            with self.lock:
                mav.mission_ack_send(self.sysid, self.compid, 0, mission_type=self.FENCE)
            return items

    # ------------------------------------------------------------------ PID tuning telemetry (read-only; never actuates)
    def _sample(self, msg, t: str, now: float) -> None:
        self.sample_seq += 1
        base = {"s": self.sample_seq, "t": now, "k": t}
        if t == "PID_TUNING":
            base.update(axis=msg.axis, des=msg.desired, ach=msg.achieved, ff=msg.FF, p=msg.P, i=msg.I, d=msg.D)
        elif t == "ATTITUDE":
            base.update(roll=math.degrees(msg.roll), pitch=math.degrees(msg.pitch), yaw=math.degrees(msg.yaw),
                        rr=math.degrees(msg.rollspeed), pr=math.degrees(msg.pitchspeed), yr=math.degrees(msg.yawspeed))
        else:   # ATTITUDE_TARGET -> euler (deg) + body-rate demand (deg/s)
            w, x, y, z = msg.q
            base.update(roll=math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))),
                        pitch=math.degrees(math.asin(max(-1, min(1, 2 * (w * y - z * x))))),
                        yaw=math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))),
                        rr=math.degrees(msg.body_roll_rate), pr=math.degrees(msg.body_pitch_rate), yr=math.degrees(msg.body_yaw_rate))
        self.samples.append(base)

    def tune_start(self, axes_mask: int = 7, hz: int = 50, pid: bool = True) -> dict:
        """Ask the board to stream PID_TUNING / ATTITUDE / ATTITUDE_TARGET faster. Only changes GCS_PID_MASK (restored on stop)."""
        if self.m is None:
            raise RuntimeError("not connected")
        if self.tune_old_mask is None:
            self.tune_old_mask = self.params.get("GCS_PID_MASK", {}).get("value", 0)
        ok, _ = self.set_param("GCS_PID_MASK", axes_mask if pid else 0)
        for name in (("PID_TUNING", "ATTITUDE", "ATTITUDE_TARGET") if pid else ("ATTITUDE", "ATTITUDE_TARGET")):
            self.send_command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{name}"), int(1e6 / hz), wait=False)
        self.tune_active = True
        return {"ok": ok, "hz": hz, "mask": axes_mask}

    def tune_stop(self) -> dict:
        self.tune_active = False
        restored = None
        if self.m is not None and self.tune_old_mask is not None:
            ok, restored = self.set_param("GCS_PID_MASK", self.tune_old_mask)
            self.tune_old_mask = None
            self.send_command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, int(1e6 / STREAMS["ATTITUDE"]), wait=False)
            for name in ("PID_TUNING", "ATTITUDE_TARGET"):
                self.send_command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{name}"), -1, wait=False)
        return {"ok": True, "gcs_pid_mask": restored}

    # ------------------------------------------------------------------ snapshot
    def _g(self, t: str):
        return self.msgs.get(t)

    def _age(self, t: str) -> float | None:
        ts = self.msg_t.get(t)
        return None if ts is None else round(time.time() - ts, 2)

    def snapshot(self) -> dict:
        g = self._g
        now = time.time()
        s: dict[str, Any] = {"t": now, "connected": self.connected, "device": self.device, "error": self.error}
        hb = g("HEARTBEAT")
        s["vehicle"] = None
        if hb is not None and self.connected:
            armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            s["vehicle"] = {"sysid": self.sysid, "armed": armed, "mode": COPTER_MODES.get(hb.custom_mode, f"#{hb.custom_mode}"),
                            "system_status": hb.system_status, "frame_type": hb.type, "hb_age": round(now - self.hb_t, 2)}
        a = g("ATTITUDE")
        if a:
            s["att"] = {"roll": math.degrees(a.roll), "pitch": math.degrees(a.pitch), "yaw": math.degrees(a.yaw),
                        "rr": math.degrees(a.rollspeed), "pr": math.degrees(a.pitchspeed), "yr": math.degrees(a.yawspeed)}
        p = g("GLOBAL_POSITION_INT")
        if p:
            s["pos"] = {"lat": p.lat / 1e7, "lon": p.lon / 1e7, "alt": p.alt / 1000, "rel_alt": p.relative_alt / 1000,
                        "vx": p.vx / 100, "vy": p.vy / 100, "vz": p.vz / 100, "hdg": None if p.hdg == 65535 else p.hdg / 100}
        gp = g("GPS_RAW_INT")
        if gp:
            s["gps"] = {"fix": gp.fix_type, "sats": gp.satellites_visible, "hdop": None if gp.eph == 65535 else gp.eph / 100,
                        "vdop": None if gp.epv == 65535 else gp.epv / 100, "lat": gp.lat / 1e7, "lon": gp.lon / 1e7,
                        "alt": gp.alt / 1000, "vel": gp.vel / 100 if gp.vel != 65535 else None,
                        "h_acc": getattr(gp, "h_acc", None), "age": self._age("GPS_RAW_INT")}
        g2 = g("GPS2_RAW")
        if g2: s["gps2"] = {"fix": g2.fix_type, "sats": g2.satellites_visible}
        if self.radio and now - self.radio["t"] < 5: s["radio"] = {k: v for k, v in self.radio.items() if k != "t"}
        ss = g("SYS_STATUS")
        if ss:
            def names(mask): return [n for b, n in SENSOR_BITS.items() if mask & b]
            present, enabled, health = ss.onboard_control_sensors_present, ss.onboard_control_sensors_enabled, ss.onboard_control_sensors_health
            s["sys"] = {"load": ss.load / 10, "voltage": ss.voltage_battery / 1000, "current": ss.current_battery / 100,
                        "remaining": ss.battery_remaining,
                        "sensors": [{"name": n, "present": bool(present & b), "enabled": bool(enabled & b), "healthy": bool(health & b)}
                                    for b, n in SENSOR_BITS.items() if (present | enabled) & b],
                        "drop_rate": ss.drop_rate_comm / 100}
        b = g("BATTERY_STATUS")
        if b:
            cells = [v / 1000 for v in b.voltages if v != 65535]
            s["batt"] = {"voltage": sum(cells) if cells else (ss.voltage_battery / 1000 if ss else None), "cells": cells,
                         "current": b.current_battery / 100 if b.current_battery != -1 else None,
                         "consumed_mah": b.current_consumed, "remaining": b.battery_remaining, "temp": b.temperature}
        elif ss:
            s["batt"] = {"voltage": ss.voltage_battery / 1000, "cells": [], "current": ss.current_battery / 100,
                         "consumed_mah": None, "remaining": ss.battery_remaining}
        pw = g("POWER_STATUS")
        if pw: s["power"] = {"vcc": pw.Vcc / 1000, "vservo": pw.Vservo / 1000, "flags": pw.flags}
        v = g("VFR_HUD")
        if v: s["hud"] = {"airspeed": v.airspeed, "groundspeed": v.groundspeed, "heading": v.heading, "throttle": v.throttle,
                          "alt": v.alt, "climb": v.climb}
        rc = g("RC_CHANNELS")
        if rc:
            s["rc"] = {"chan": [getattr(rc, f"chan{i}_raw") for i in range(1, 19)][:rc.chancount or 18], "rssi": rc.rssi,
                       "age": self._age("RC_CHANNELS")}
        sv = g("SERVO_OUTPUT_RAW")
        if sv: s["servo"] = [getattr(sv, f"servo{i}_raw") for i in range(1, 9)]
        vb = g("VIBRATION")
        if vb: s["vib"] = {"x": vb.vibration_x, "y": vb.vibration_y, "z": vb.vibration_z,
                           "clip": [vb.clipping_0, vb.clipping_1, vb.clipping_2]}
        ek = g("EKF_STATUS_REPORT")
        if ek:
            s["ekf"] = {"flags": ek.flags, "vel_var": ek.velocity_variance, "pos_h_var": ek.pos_horiz_variance,
                        "pos_v_var": ek.pos_vert_variance, "compass_var": ek.compass_variance, "terrain_var": ek.terrain_alt_variance}
        mags = []
        for i, t in enumerate(("RAW_IMU", "SCALED_IMU2", "SCALED_IMU3")):
            mm = g(t)
            if mm is not None and self._age(t) is not None and self._age(t) < 3:
                mags.append({"id": i, "x": mm.xmag, "y": mm.ymag, "z": mm.zmag,
                             "mag": math.sqrt(mm.xmag ** 2 + mm.ymag ** 2 + mm.zmag ** 2)})
        s["mags"] = mags
        imu = g("RAW_IMU")
        if imu: s["imu"] = {"ax": imu.xacc, "ay": imu.yacc, "az": imu.zacc, "gx": imu.xgyro, "gy": imu.ygyro, "gz": imu.zgyro}
        d = g("DISTANCE_SENSOR")
        if d and self._age("DISTANCE_SENSOR") < 3:
            s["range"] = {"m": d.current_distance / 100, "min": d.min_distance / 100, "max": d.max_distance / 100,
                          "orient": d.orientation, "quality": getattr(d, "signal_quality", 0)}
        of = g("OPTICAL_FLOW")
        if of and self._age("OPTICAL_FLOW") < 3:
            s["flow"] = {"qual": of.quality, "fx": of.flow_comp_m_x, "fy": of.flow_comp_m_y, "dist": of.ground_distance}
        h = g("HOME_POSITION")
        if h: s["home"] = {"lat": h.latitude / 1e7, "lon": h.longitude / 1e7, "alt": h.altitude / 1000}
        mc = g("MISSION_CURRENT")
        if mc: s["mission"] = {"seq": mc.seq, "total": getattr(mc, "total", None)}
        ms = g("MCU_STATUS")
        if ms: s["mcu"] = {"vcc": ms.MCU_voltage / 1000, "temp": ms.MCU_temperature / 100}
        av = g("AUTOPILOT_VERSION")
        if av:
            fv = av.flight_sw_version
            s["firmware"] = f"{fv >> 24 & 255}.{fv >> 16 & 255}.{fv >> 8 & 255}"
        s["cal"] = self.cal
        s["rates"] = {t: round(self.msg_n.get(t, 0)) for t in ("ATTITUDE", "GPS_RAW_INT")}
        s["prearm"] = self.prearm_failures()
        return s

    def prearm_failures(self) -> list[str]:
        """Latest distinct PreArm texts from the recent log (they are re-announced every few seconds)."""
        now = time.time()
        seen: dict[str, float] = {}
        for e in self.status_log:
            if e["text"].startswith("PreArm") or e["text"].startswith("Arm:"):
                seen[e["text"]] = e["t"]
        return [t for t, ts in sorted(seen.items(), key=lambda kv: kv[1]) if now - ts < 20]


link = Link()
