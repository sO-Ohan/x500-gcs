"""Ground-station throttle for the tuning rig (STABILIZE only, props possibly ON).

Design rules (every one of them cuts motors; none of them ever adds thrust):
  * Nothing is sent until a session is explicitly enabled (typed acknowledgement from the UI).
  * Throttle is a dead-man: it exists only while the browser keeps sending commands (>= 3 Hz). 0.35 s of silence -> zero.
  * Throttle is capped (default 40 % of stick, hard max 60 %) and ramps up at 40 %/s; it drops instantly.
  * Lean beyond the rig limit (+6 deg), stale attitude, lost heartbeat, low battery, or a closed browser tab -> zero + forced disarm.
  * The board is told to drop GCS override after 0.5 s (RC_OVERRIDE_TIME), so even if this process dies the board falls back to its failsafe.
"""
from __future__ import annotations

import logging
import math
import threading
import time

from pymavlink import mavutil

log = logging.getLogger("rig")
HARD_CAP = 0.60
RAMP_UP = 0.40            # fraction of stick per second
CMD_STALE = 0.35          # s without a command -> throttle 0
CMD_DEAD = 2.0            # s without a command -> disarm and end the session
ATT_STALE = 0.5           # s without ATTITUDE -> trip
TILT_MARGIN = 6.0         # deg beyond the declared head travel
MIN_BATT = 19.0           # V


class RigControl:
    def __init__(self, link) -> None:
        self.link = link
        self.enabled = False
        self.armed_by_us = False
        self.cap = 0.40
        self.tilt_max = 15.0
        self.thr_cmd = 0.0
        self.thr_cur = 0.0
        self.sticks = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
        self.last_cmd = 0.0
        self.reason = ""
        self.old_override_time: float | None = None
        self.thread: threading.Thread | None = None
        self.lock = threading.Lock()

    # ------------------------------------------------------------------ session
    def enable(self, cap: float, tilt_max: float) -> dict:
        L = self.link
        if not L.connected:
            raise RuntimeError("autopilot not connected")
        snap = L.snapshot()
        if snap.get("vehicle", {}).get("armed"):
            raise RuntimeError("already armed: disarm first")
        batt = (snap.get("batt") or {}).get("voltage") or 0
        if batt < MIN_BATT + 1:
            raise RuntimeError(f"battery not connected or low ({batt:.1f} V)")
        with self.lock:
            self.cap = max(0.05, min(HARD_CAP, cap))
            self.tilt_max = max(5.0, min(45.0, tilt_max))
            self.thr_cmd = self.thr_cur = 0.0
            self.sticks = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
            self.last_cmd = time.time()
            self.reason = ""
            self.old_override_time = L.params.get("RC_OVERRIDE_TIME", {}).get("value")
        L.set_mode("STABILIZE")
        if self.old_override_time is not None:
            L.set_param("RC_OVERRIDE_TIME", 0.5)
        self.enabled = True
        self.thread = threading.Thread(target=self._loop, daemon=True, name="rig-control")
        self.thread.start()
        return self.status()

    def arm(self) -> int | None:
        if not self.enabled:
            raise RuntimeError("enable the rig session first")
        self.thr_cmd = self.thr_cur = 0.0
        r = self.link.arm(True)
        self.armed_by_us = r == 0
        return r

    def command(self, thr: float, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> None:
        if not self.enabled:
            return
        with self.lock:
            self.thr_cmd = max(0.0, min(self.cap, float(thr)))
            self.sticks = {"roll": max(-1.0, min(1.0, roll)), "pitch": max(-1.0, min(1.0, pitch)), "yaw": max(-1.0, min(1.0, yaw))}
            self.last_cmd = time.time()

    def disable(self, reason: str = "ended by user", disarm: bool = True) -> None:
        was = self.enabled
        self.enabled = False
        self.thr_cmd = self.thr_cur = 0.0
        if self.link.m is None:
            return
        try:
            for _ in range(3):                       # release override channels (0 = release) and park throttle low first
                self._send(1000, 1500, 1500, 1500, release=False)
                time.sleep(0.02)
            self._send(0, 0, 0, 0, release=True)
            if disarm and (self.armed_by_us or was):
                self.link.arm(False)
            if self.old_override_time is not None:
                self.link.set_param("RC_OVERRIDE_TIME", self.old_override_time)
        except Exception as e:  # noqa: BLE001
            log.warning("rig disable: %s", e)
        self.armed_by_us = False
        self.reason = reason

    def trip(self, reason: str) -> None:
        """Safety cut: zero throttle immediately, force-disarm, end the session."""
        log.warning("RIG TRIP: %s", reason)
        self.enabled = False
        self.thr_cmd = self.thr_cur = 0.0
        self.reason = "SAFETY CUT: " + reason
        try:
            if self.link.m is not None:
                self._send(1000, 1500, 1500, 1500, release=False)
                self.link.kill()
                self._send(0, 0, 0, 0, release=True)
                if self.old_override_time is not None:
                    self.link.set_param("RC_OVERRIDE_TIME", self.old_override_time)
        except Exception as e:  # noqa: BLE001
            log.warning("rig trip: %s", e)
        self.armed_by_us = False

    # ------------------------------------------------------------------ output
    def _send(self, thr_pwm: int, roll: int, pitch: int, yaw: int, release: bool) -> None:
        L = self.link
        U = 65535
        with L.lock:
            if release:
                L.m.mav.rc_channels_override_send(L.sysid, L.compid, 0, 0, 0, 0, 0, 0, 0, 0)
            else:                                    # RCMAP defaults: 1 roll, 2 pitch, 3 throttle, 4 yaw
                L.m.mav.rc_channels_override_send(L.sysid, L.compid, roll, pitch, thr_pwm, yaw, U, U, U, U)

    def _pwm(self, v: float) -> int:
        return int(max(1000, min(2000, v)))

    def _loop(self) -> None:
        dt = 0.05
        last = time.time()
        angle_max = self.link.params.get("ATC_ANGLE_MAX", {}).get("value", 30.0) or 30.0
        max_stick = min(1.0, 0.8 * self.tilt_max / angle_max)      # a full command can never ask for more than 80 % of the rig travel
        rc_lo = self.link.params.get("RC3_MIN", {}).get("value", 1100.0)
        rc_hi = self.link.params.get("RC3_MAX", {}).get("value", 1900.0)
        while self.enabled:
            time.sleep(dt)
            now = time.time(); step = now - last; last = now
            L = self.link
            if not L.connected:
                return self.trip("lost the Pixhawk heartbeat")
            att = L.msgs.get("ATTITUDE"); age = now - L.msg_t.get("ATTITUDE", 0)
            if att is None or age > ATT_STALE:
                return self.trip("no attitude data")
            tilt = math.hypot(math.degrees(att.roll), math.degrees(att.pitch))
            if tilt > self.tilt_max + TILT_MARGIN:
                return self.trip(f"lean {tilt:.0f} deg is past the rig limit {self.tilt_max:.0f} deg")
            batt = (L.snapshot().get("batt") or {}).get("voltage") or 0
            if batt < MIN_BATT:
                return self.trip(f"battery {batt:.1f} V")
            silent = now - self.last_cmd
            if silent > CMD_DEAD:
                return self.disable("controller went silent")
            with self.lock:
                target = 0.0 if silent > CMD_STALE else self.thr_cmd
                sticks = dict(self.sticks) if silent <= CMD_STALE else {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
            if target > self.thr_cur:
                self.thr_cur = min(target, self.thr_cur + RAMP_UP * step)
            else:
                self.thr_cur = target                                  # drops instantly
            thr_pwm = 1000 if self.thr_cur <= 0.001 else self._pwm(rc_lo + self.thr_cur * (rc_hi - rc_lo))
            roll = self._pwm(1500 + 500 * max(-max_stick, min(max_stick, sticks["roll"])))
            pitch = self._pwm(1500 + 500 * max(-max_stick, min(max_stick, sticks["pitch"])))
            yaw = self._pwm(1500 + 500 * max(-0.3, min(0.3, sticks["yaw"])))
            try:
                self._send(thr_pwm, roll, pitch, yaw, release=False)
            except Exception as e:  # noqa: BLE001
                return self.trip(f"send failed: {e}")

    def status(self) -> dict:
        return {"enabled": self.enabled, "armed_by_us": self.armed_by_us, "cap": self.cap, "tilt_max": self.tilt_max,
                "throttle": round(self.thr_cur, 3), "reason": self.reason, "hard_cap": HARD_CAP}
