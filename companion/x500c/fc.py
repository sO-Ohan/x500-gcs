"""MAVLink link to the ArduCopter autopilot.

TRANSMIT LOCK: unless `commands_enabled` is True, everything that could move or arm the vehicle
(arm, takeoff, mode change, velocity setpoints, land) is refused and counted in `blocked`.
Only passive things are always allowed: heartbeat, message-rate requests, status text.
"""
from __future__ import annotations
import collections
import math
import os
import threading
import time
from dataclasses import dataclass, field

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav2

from .geom import wrap_pi


class CommandsLocked(Exception):
    pass


@dataclass
class State:
    t: float = 0.0
    armed: bool = False
    mode: str = ""
    custom_mode: int = -1
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    x: float = 0.0            # local NED from the EKF (flow-integrated indoors), metres
    y: float = 0.0
    z: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    rng_m: float | None = None     # raw downward rangefinder, metres
    rng_t: float = 0.0
    rc: dict = field(default_factory=dict)
    rc_t: float = 0.0
    landed_state: int = 0           # 1 on ground, 2 in air, 3 takeoff, 4 landing
    ekf_flags: int = 0
    flow_quality: int = -1
    flow_t: float = 0.0
    batt_v: float = 0.0
    batt_a: float = 0.0
    att_t: float = 0.0
    pos_t: float = 0.0
    hb_t: float = 0.0
    texts: collections.deque = field(default_factory=lambda: collections.deque(maxlen=20))


WANT = {  # message id -> Hz
    mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE: 20,
    mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 20,
    mavutil.mavlink.MAVLINK_MSG_ID_DISTANCE_SENSOR: 20,
    mavutil.mavlink.MAVLINK_MSG_ID_RC_CHANNELS: 10,
    mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS: 2,
    mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 2,
    mavutil.mavlink.MAVLINK_MSG_ID_OPTICAL_FLOW: 5,
    mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE: 2,
}


class FlightController:
    def __init__(self, device: str, baud: int = 115200, commands_enabled: bool = False, guided_id=4, land_id=9):
        self.m = mavutil.mavlink_connection(device, baud=baud, source_system=245, source_component=191)
        self.guided_id, self.land_id = guided_id, land_id
        self.commands_enabled = commands_enabled
        self.blocked: list[str] = []
        self.s = State()
        self.hist: collections.deque = collections.deque(maxlen=200)   # (t, roll, pitch, yaw, x, y, z) for latency compensation
        self._lock = threading.Lock()
        self._tx = threading.Lock()
        self._gate = False          # when True the heartbeat is only sent while the main loop keeps calling alive()
        self._alive_t = 0.0
        self._run = False
        self.target = (1, 1)
        self.last_obstacle_tx = 0.0
        self.params: dict[str, float] = {}

    # ---- lifecycle -------------------------------------------------------
    def start(self, timeout=10.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
            if hb is not None and hb.type not in (6, 18, 27):      # not GCS / onboard computer / ADSB
                self.target = (hb.get_srcSystem(), hb.get_srcComponent())
                break
        else:
            raise TimeoutError("no autopilot heartbeat on the FC link")
        self._request_streams()
        self._run = True
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._hb, daemon=True).start()

    def stop(self):
        self._run = False

    def require_alive(self):
        """Tie the heartbeat to the program's health: the flight controller's watchdog (fc_scripts/x500_pi_watchdog.lua)
        takes over if the heartbeat stops, so a frozen main loop must stop it, not just a dead process."""
        self._gate = True; self._alive_t = time.monotonic()

    def alive(self):
        self._alive_t = time.monotonic()

    def _hb(self):
        while self._run:
            if not self._gate or time.monotonic() - self._alive_t < 0.7:
                with self._tx:
                    self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(0.5)

    def _request_streams(self):
        for msg_id, hz in WANT.items():          # passive: only changes what this port receives
            with self._tx:
                self.m.mav.command_long_send(self.target[0], self.target[1], mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                             msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)

    # ---- receive ---------------------------------------------------------
    def _rx(self):
        mm = mavutil.mavlink
        while self._run:
            try:
                msg = self.m.recv_match(blocking=True, timeout=0.5)
            except Exception:
                continue
            if msg is None:
                continue
            ty, now = msg.get_type(), time.monotonic()
            s = self.s
            if msg.get_srcSystem() != self.target[0]:
                continue
            if ty == "HEARTBEAT" and msg.type not in (6, 18, 27):
                s.armed = bool(msg.base_mode & mm.MAV_MODE_FLAG_SAFETY_ARMED)
                s.custom_mode = msg.custom_mode
                s.mode = mavutil.mode_mapping_acm.get(msg.custom_mode, str(msg.custom_mode))
                s.hb_t = now
            elif ty == "ATTITUDE":
                s.roll, s.pitch, s.yaw, s.att_t = msg.roll, msg.pitch, msg.yaw, now
            elif ty == "LOCAL_POSITION_NED":
                s.x, s.y, s.z, s.vx, s.vy, s.vz, s.pos_t = msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz, now
                self.hist.append((now, s.roll, s.pitch, s.yaw, s.x, s.y, s.z))
            elif ty == "DISTANCE_SENSOR" and msg.orientation == mm.MAV_SENSOR_ROTATION_PITCH_270:
                if msg.current_distance < msg.max_distance:
                    s.rng_m, s.rng_t = msg.current_distance / 100.0, now
            elif ty == "RC_CHANNELS":
                s.rc = {i: getattr(msg, f"chan{i}_raw") for i in range(1, 19)}
                s.rc_t = now
            elif ty == "SYS_STATUS":
                s.batt_v, s.batt_a = msg.voltage_battery / 1000.0, msg.current_battery / 100.0
            elif ty == "EKF_STATUS_REPORT":
                s.ekf_flags = msg.flags
            elif ty == "OPTICAL_FLOW":
                s.flow_quality, s.flow_t = msg.quality, now
            elif ty == "EXTENDED_SYS_STATE":
                s.landed_state = msg.landed_state
            elif ty == "PARAM_VALUE":
                self.params[msg.param_id.rstrip("\x00")] = msg.param_value
            elif ty == "STATUSTEXT":
                s.texts.append((now, msg.severity, msg.text))
            s.t = now

    def snapshot(self) -> State:
        import copy
        return copy.copy(self.s)

    def state_at(self, t: float):
        """Attitude/position of the vehicle at (monotonic) time t, interpolated. -> (roll, pitch, yaw, x, y, z) or None."""
        h = list(self.hist)
        if len(h) < 2 or t < h[0][0] or t > h[-1][0]:
            return None
        for a, b in zip(h, h[1:]):
            if a[0] <= t <= b[0]:
                f = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
                yaw = a[3] + wrap_pi(b[3] - a[3]) * f
                return tuple(a[i] + (b[i] - a[i]) * f for i in (1, 2)) + (yaw,) + tuple(a[i] + (b[i] - a[i]) * f for i in (4, 5, 6))
        return None

    def get_param(self, name: str, timeout: float = 2.0):
        """Read one parameter (passive; allowed while locked)."""
        self.params.pop(name, None)
        with self._tx:
            self.m.mav.param_request_read_send(self.target[0], self.target[1], name.encode(), -1)
        t0 = time.time()
        while time.time() - t0 < timeout:
            if name in self.params:
                return self.params[name]
            time.sleep(0.02)
        return None

    def load_mode_table(self):
        """FLTMODE1..6 and the mode channel, so the Pi knows which mode CH6 currently selects."""
        self.mode_table = [self.get_param(f"FLTMODE{k}") for k in range(1, 7)]
        self.mode_ch = int(self.get_param("FLTMODE_CH") or 5)
        return self.mode_table

    def pilot_mode_id(self, rc: dict, default: int = 2) -> int:
        """Custom-mode number the flight-mode switch selects right now (ArduPilot's six PWM slots)."""
        tab = getattr(self, "mode_table", None)
        pwm = rc.get(getattr(self, "mode_ch", 5), 0)
        if not tab or not pwm:
            return default
        slot = 0 if pwm < 1231 else 1 if pwm < 1361 else 2 if pwm < 1491 else 3 if pwm < 1621 else 4 if pwm < 1750 else 5
        return int(tab[slot]) if tab[slot] is not None else default

    # ---- height ------------------------------------------------------------
    def tilt_corrected_range(self, s: State | None = None):
        s = s or self.s
        if s.rng_m is None:
            return None
        return s.rng_m * math.cos(s.roll) * math.cos(s.pitch)

    # ---- always allowed (passive / informational) ---------------------------
    def statustext(self, text: str, severity: int = 6):
        with self._tx:
            self.m.mav.statustext_send(severity, ("C: " + text)[:50].encode())

    def send_obstacle_distance(self, cm: list[int], min_cm=20, max_cm=1100):
        """Lidar -> ArduPilot proximity (ignored by the autopilot unless PRX1_TYPE=2). Not a vehicle command."""
        with self._tx:
            self.m.mav.obstacle_distance_send(int(time.time() * 1e6) & 0xFFFFFFFFFFFFFFFF, mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER,
                                              cm, 0, min_cm, max_cm, 5.0, 0.0, mavutil.mavlink.MAV_FRAME_BODY_FRD)

    # ---- LOCKED: anything that can move or arm the vehicle -------------------
    def _guard(self, what: str):
        if not self.commands_enabled:
            self.blocked.append(what)
            del self.blocked[:-50]
            raise CommandsLocked(what)

    def arm(self):
        self._guard("arm")
        with self._tx:
            self.m.mav.command_long_send(*self.target, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)

    def set_mode(self, custom_mode: int):
        self._guard(f"mode {custom_mode}")
        with self._tx:
            self.m.mav.set_mode_send(self.target[0], mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, custom_mode)

    def takeoff(self, alt_m: float):
        self._guard(f"takeoff {alt_m}")
        with self._tx:
            self.m.mav.command_long_send(*self.target, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt_m)

    def land(self):
        self._guard("land")
        self.set_mode(self.land_id)

    def send_velocity_ned(self, vn: float, ve: float, vd: float, yaw: float):
        """Guided velocity + absolute yaw setpoint (type mask: use vx,vy,vz and yaw)."""
        self._guard("velocity")
        with self._tx:
            self.m.mav.set_position_target_local_ned_send(
                0, self.target[0], self.target[1], mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0x09C7,
                0, 0, 0, vn, ve, vd, 0, 0, 0, yaw, 0)
