"""Small position nudges from the GCS (e.g. "10 cm right") while the drone hovers on RTK.

How it flies: the GCS puts the drone in GUIDED and sends SET_POSITION_TARGET_LOCAL_NED position targets (EKF local frame).
Every move is a fixed step relative to the last target, rotated by the drone's heading, so "right" is the drone's right.

Safety rules enforced here (on top of the autopilot's own fence and failsafes):
- only while ARMED, airborne (>= MIN_HEIGHT above home) and with the fence ENABLED;
- needs an RTK fix (float or fixed) on either GPS unless the pilot explicitly allows a plain GPS fix;
- one step is at most MAX_STEP per axis;
- the target must stay FENCE_RADIUS - EDGE inside the circle round home and between MIN_HEIGHT and FENCE_ALT_MAX - EDGE;
- if the mode is no longer GUIDED (pilot flipped a switch, failsafe, fence) the nudger goes inactive and refuses moves
  until "Hold here" is pressed again. It never arms, never takes off and never touches throttle.
"""
from __future__ import annotations

import math
import threading
import time

from pymavlink import mavutil

MAX_STEP = 1.0          # m per axis per command
EDGE = 1.0              # m kept clear of the fence (radius and ceiling)
MIN_HEIGHT = 1.0        # m above home: no nudges near the ground
POS_YAW = 0x09F8        # type_mask: use x/y/z + yaw (ignore velocity, acceleration, yaw rate): heading is held fixed,
                        # otherwise GUIDED turns the nose toward each target (WP_YAW_BEHAVIOR) and "right" stops meaning right
FIXNAME = {0: "no GPS", 1: "no fix", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK float", 6: "RTK fixed"}


class NudgeError(Exception):
    pass


class Nudger:
    def __init__(self, link) -> None:
        self.link = link
        self.active = False
        self.target: list[float] | None = None      # N, E, D in the EKF local frame (m)
        self.yaw: float | None = None                # heading held while nudging (rad)
        self.allow_gps = False
        self.last = ""
        self.lock = threading.Lock()

    # ------------------------------------------------------------ helpers
    def _msg(self, t: str, max_age: float = 3.0):
        m, age = self.link.msgs.get(t), self.link._age(t)
        if m is None or age is None or age > max_age:
            return None
        return m

    def _param(self, name: str, default=None):
        p = self.link.params.get(name)
        return p["value"] if p else default

    def _best_fix(self) -> tuple[int, str]:
        best, which = 0, "none"
        for t, name in (("GPS2_RAW", "GPS2"), ("GPS_RAW_INT", "GPS1")):
            g = self._msg(t)
            if g is not None and g.fix_type > best:
                best, which = g.fix_type, name
        return best, which

    def _home_ned(self):
        h = self._msg("HOME_POSITION", max_age=30)
        return None if h is None else (h.x, h.y, h.z)

    def _vehicle(self):
        hb = self._msg("HEARTBEAT")
        if hb is None or not self.link.connected:
            return None, None
        return bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED), hb.custom_mode

    def _check_common(self) -> None:
        armed, mode = self._vehicle()
        if armed is None:
            raise NudgeError("no link to the drone")
        if not armed:
            raise NudgeError("the drone is not armed (take off with the radio first)")
        if self._param("FENCE_ENABLE", 0) != 1:
            raise NudgeError("the geofence is OFF: nudges are only allowed with the fence on")
        fix, which = self._best_fix()
        if fix < 5 and not (self.allow_gps and fix >= 3):
            raise NudgeError(f"needs an RTK fix (best now: {FIXNAME.get(fix, fix)} on {which})")

    def _check_target(self, t: list[float]) -> None:
        home = self._home_ned()
        if home is None:
            raise NudgeError("home position not known yet")
        radius = float(self._param("FENCE_RADIUS", 5.0)); ceiling = float(self._param("FENCE_ALT_MAX", 10.0))
        dist = math.hypot(t[0] - home[0], t[1] - home[1]); height = -(t[2] - home[2])
        if dist > radius - EDGE:
            raise NudgeError(f"that would be {dist:.2f} m from the take-off point; the limit is {radius - EDGE:.1f} m (fence {radius:g} m minus {EDGE:g} m)")
        if height < MIN_HEIGHT:
            raise NudgeError(f"that would be {height:.2f} m high; the minimum is {MIN_HEIGHT:g} m")
        if height > ceiling - EDGE:
            raise NudgeError(f"that would be {height:.2f} m high; the limit is {ceiling - EDGE:.1f} m (fence ceiling {ceiling:g} m minus {EDGE:g} m)")

    def _send(self, t: list[float]) -> None:
        L = self.link
        with L.lock:
            L.m.mav.set_position_target_local_ned_send(0, L.sysid, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, POS_YAW,
                                                       t[0], t[1], t[2], 0, 0, 0, 0, 0, 0, self.yaw, 0)

    def _still_guided(self) -> bool:
        armed, mode = self._vehicle()
        if not (armed and mode == 4):
            if self.active:
                self.last = "released: the drone left GUIDED (switch, failsafe or fence) - press Hold here again"
            self.active = False
        return self.active

    # ------------------------------------------------------------ actions
    def hold(self, allow_gps: bool = False) -> dict:
        """Take position control: GUIDED, target = where the drone is now."""
        with self.lock:
            self.allow_gps = bool(allow_gps)
            self._check_common()
            lp = self._msg("LOCAL_POSITION_NED", max_age=1.0)
            if lp is None:
                raise NudgeError("no local position from the EKF yet")
            att = self._msg("ATTITUDE", max_age=1.0)
            if att is None:
                raise NudgeError("no attitude data")
            t = [lp.x, lp.y, lp.z]
            self._check_target(t)
            if not self.link.set_mode("GUIDED"):
                raise NudgeError("mode change was not sent")
            t0 = time.time()
            while time.time() - t0 < 3:
                if self._vehicle()[1] == 4:
                    break
                time.sleep(0.1)
            else:
                raise NudgeError("the autopilot did not switch to GUIDED (check the messages)")
            self.target = t; self.yaw = att.yaw; self.active = True
            self._send(t)
            self.last = "holding here (GUIDED)"
            return self.state()

    def move(self, right: float = 0.0, forward: float = 0.0, up: float = 0.0) -> dict:
        with self.lock:
            for v in (right, forward, up):
                if not math.isfinite(v) or abs(v) > MAX_STEP:
                    raise NudgeError(f"one step is at most {MAX_STEP:g} m")
            if not self._still_guided() or self.target is None:
                raise NudgeError("not holding: press Hold here first")
            self._check_common()
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            t = [self.target[0] + forward * c - right * s, self.target[1] + forward * s + right * c, self.target[2] - up]
            self._check_target(t)
            self.target = t
            self._send(t)
            self.last = f"moved {'right' if right > 0 else 'left'} {abs(right) * 100:.0f} cm" if right else \
                        f"moved {'forward' if forward > 0 else 'back'} {abs(forward) * 100:.0f} cm" if forward else \
                        f"moved {'up' if up > 0 else 'down'} {abs(up) * 100:.0f} cm"
            return self.state()

    def home(self) -> dict:
        """Fly back over the take-off point at the current target height."""
        with self.lock:
            if not self._still_guided() or self.target is None:
                raise NudgeError("not holding: press Hold here first")
            self._check_common()
            h = self._home_ned()
            if h is None:
                raise NudgeError("home position not known yet")
            t = [h[0], h[1], self.target[2]]
            self._check_target(t)
            self.target = t
            self._send(t)
            self.last = "going back over the take-off point"
            return self.state()

    def release(self) -> dict:
        """Hand back to the pilot in LOITER (the sticks work again)."""
        with self.lock:
            self.active = False
            if self.link.connected and self.link.m is not None:
                self.link.set_mode("LOITER")
            self.last = "released to LOITER"
            return self.state()

    def state(self) -> dict:
        self._still_guided()
        fix, which = self._best_fix()
        out = {"active": self.active, "yaw_deg": None if self.yaw is None else round(math.degrees(self.yaw) % 360, 1), "allow_gps": self.allow_gps, "last": self.last, "fix": fix, "fix_name": FIXNAME.get(fix, str(fix)),
               "fix_src": which, "max_step": MAX_STEP, "edge": EDGE, "min_height": MIN_HEIGHT,
               "fence": {"enabled": self._param("FENCE_ENABLE", 0) == 1, "radius": self._param("FENCE_RADIUS"), "alt_max": self._param("FENCE_ALT_MAX")}}
        home, lp = self._home_ned(), self._msg("LOCAL_POSITION_NED", max_age=2.0)
        if home and lp:
            out["pos"] = {"dist": math.hypot(lp.x - home[0], lp.y - home[1]), "height": -(lp.z - home[2])}
        if home and self.target and self.active:
            out["target"] = {"dist": math.hypot(self.target[0] - home[0], self.target[1] - home[1]), "height": -(self.target[2] - home[2])}
            if lp:
                out["error_cm"] = 100 * math.dist((lp.x, lp.y, lp.z), self.target)
        return out
