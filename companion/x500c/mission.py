"""Autonomous mission: take off -> slow zig-zag search -> find the landing ArUco -> cm-level approach -> descend -> land.
Pure logic (no I/O): `Mission.step(Inputs) -> Out`. The lidar bubble, smoothing and the transmit lock are applied outside.

Switches (RC): CH6 HIGH = autonomous trigger, CH7 HIGH = manual take-over. The Pi never starts a leg unless CH6 went
LOW and then HIGH again, and any CH7 / CH6 / mode change drops the Pi to MANUAL instantly (it then sends nothing).
"""
from __future__ import annotations
import math
from dataclasses import dataclass, field

import numpy as np

from .geom import wrap_pi
from .lidar import Scan


@dataclass
class Seen:                      # one marker sighting, already converted to the EKF local NED frame
    id: int
    t: float
    n: float
    e: float
    range_m: float


@dataclass
class Inputs:
    now: float
    armed: bool
    mode: str                    # e.g. "GUIDED"
    rc6: int
    rc7: int                     # the 3-position autonomy switch: low = off, middle = autonomous, high = manual
    rc_age: float
    yaw: float
    n: float                     # vehicle local north/east, metres
    e: float
    h: float | None              # height above the pad (rangefinder, tilt-corrected, minus pad offset)
    h_age: float
    scan: Scan | None
    scan_age: float
    seen: list[Seen]
    batt_v: float = 99.0
    ekf_ok: bool = True
    on_ground: bool = True
    speed: float = 0.0           # horizontal ground speed from the autopilot's own estimate (m/s): used by the runaway guard
    manual_mode: int = 2         # custom-mode number the pilot's CH6 switch currently selects (what to hand back on LOW)


@dataclass
class Out:
    kind: str = "none"           # none | vel | takeoff | land | arm | mode (arg = custom mode number)
    vn: float = 0.0
    ve: float = 0.0
    vd: float = 0.0
    yaw: float | None = None
    arg: float = 0.0


class Mission:
    def __init__(self, cfg):
        self.c = cfg.mission
        self.sm = cfg.smooth
        self.sw = cfg.switches
        self.guided_id = int(cfg.fc.guided_mode_id)
        self.restore_until = 0.0
        self.t_mode_cmd = 0.0
        self.cam = cfg.camera
        self.dmin = self.c.min_clearance_m
        self.legs = self.c.legs
        self.leg = 0
        self.state = "IDLE"
        self.t_state = 0.0
        self.trig_ready = False
        self.log: list[str] = []
        self.yaw0 = 0.0; self.p0 = (0.0, 0.0)
        self.pause_pos = (0.0, 0.0); self.pause_t = 0.0   # room position and time when the pilot paused (CH7 high)
        self.over_t = 0.0                          # how long the speed has been above the runaway limit
        self.yaw_pre = None                       # heading just BEFORE take-off: the whole flight keeps (and returns to) this heading
        self.wps: list[tuple[float, float]] = []; self.wi = 0
        self.marker = None        # np.array [n, e]
        self.marker_P = 0.0       # variance (m^2)
        self.n_marker_obs = 0
        self.last_seen_t = -1e9
        self.t_leg = 0.0
        self.t_search = 0.0
        self.t_ok = 0.0
        self.last_prog = (0.0, 0.0, 0.0)
        self.yaw_cmd = 0.0
        self.t_batt = None
        self.t_rng_bad = None
        self.sent_land = False
        self.bounds = (0, 0, 0, 0)
        self.prev_now = None
        self.search_pass = 1
        self.max_away = 0.0

    # ------------------------------------------------------------------ helpers
    def say(self, msg: str):
        self.log.append(msg)

    def goto(self, st: str, now: float, why: str = ""):
        self.state, self.t_state = st, now
        self.say(f"{st}" + (f": {why}" if why else ""))

    @property
    def target_id(self) -> int:
        return int(self.legs[min(self.leg, len(self.legs) - 1)].target_marker)

    def _room_xy(self, n, e):
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        dn, de = n - self.p0[0], e - self.p0[1]
        return c * dn + s * de, -s * dn + c * de        # forward, right

    def _room_to_ned_v(self, vf, vr):
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        return c * vf - s * vr, s * vf + c * vr

    def _hold_h(self, h, target, up_limit=None):
        vz = self.sm.kp_z * (target - h)
        lim = self.sm.max_vz_mps if up_limit is None else up_limit
        return -float(np.clip(vz, -lim, lim))           # NED down: negative = climb

    def _cap(self, vn, ve, vmax):
        sp = math.hypot(vn, ve)
        return (vn, ve) if sp <= vmax or sp == 0 else (vn * vmax / sp, ve * vmax / sp)

    def lane_advance(self) -> float:
        """Forward step between zig-zag lanes: configured, or 80 % of what the camera sees along the flight direction."""
        if float(self.c.lane_advance_m) > 0:
            return float(self.c.lane_advance_m)
        cam, hfov = self.cam, math.radians(self.cam.hfov_deg)
        vfov = 2 * math.atan(math.tan(hfov / 2) * cam.height / cam.width)
        along = vfov if int(round(cam.image_rotation_deg)) % 180 == 0 else hfov          # which image axis points along the nose
        height = self.c.flight_height_m + cam.height_at_rest_m
        if cam.pitch_down_deg < 60:                                                         # oblique camera: fall back to a fixed step
            return 1.0
        return max(0.4, 0.8 * 2 * height * math.tan(along / 2))

    # ------------------------------------------------------------------ marker estimate
    def _update_marker(self, seen: list[Seen], dt: float):
        relaunch = 0 < self.leg < len(self.legs) and int(self.legs[self.leg].target_marker) == int(self.legs[self.leg - 1].target_marker)
        if relaunch and self.max_away < float(self.c.relaunch_away_m):
            return                                     # still near the pad we just left: do not "find" it again yet
        down = self.cam.pitch_down_deg >= 70
        for o in seen:
            if o.id != self.target_id or o.range_m > (5.0 if down else 7.0):
                continue
            self.last_seen_t = o.t
            z = np.array([o.n, o.e])
            sig = (0.01 + 0.012 * o.range_m ** 2) if down else (0.03 + 0.035 * o.range_m ** 2)    # a marker seen from above is very accurate
            r = sig ** 2
            if self.marker is None:
                self.marker, self.marker_P, self.n_marker_obs = z, r, 1
                continue
            if np.linalg.norm(z - self.marker) > 0.5 + 0.2 * o.range_m and self.n_marker_obs > 3:
                continue                                  # outlier
            self.marker_P += 0.002 * max(dt, 0.0)         # EKF flow drift
            k = self.marker_P / (self.marker_P + r)
            self.marker = self.marker + k * (z - self.marker)
            self.marker_P = (1 - k) * self.marker_P
            self.n_marker_obs += 1

    # ------------------------------------------------------------------ zig-zag
    def _build_zigzag(self, scan: Scan | None):
        """Lane pattern in room axes (f = forward, r = right) from the take-off pose.
        search_pattern = "grid": your fixed pattern - right half the lane width, forward one step, left the full width, forward one step, right the full
        width, ... for grid_length_m. Each lane is still shortened if the lidar sees a wall closer than that (clearance + margin).
        search_pattern = "zigzag": the old automatic pattern (lane step = 80 % of what the camera sees, extent from the lidar)."""
        grid = getattr(self.c, "search_pattern", "zigzag") == "grid"
        m = self.dmin + self.c.wall_margin_m
        def free(centre):
            v = scan.corridor_free(centre, 0.5) if scan is not None else float("nan")
            if not np.isfinite(v):
                return float("inf") if grid else 5.0        # grid: no wall seen within the lidar's 12 m = free that way
            return v
        dF, dR, dB, dL = free(0), free(90), free(180), free(270)
        fmax, rmax, rmin = max(0.0, dF - m), max(0.0, dR - m), -max(0.0, dL - m)
        if grid:
            half = float(self.c.grid_width_m) / 2.0
            fmax, rmax, rmin = min(fmax, float(self.c.grid_length_m)), min(rmax, half), max(rmin, -half)
            dB = dB if np.isfinite(dB) else 99.0
        self.bounds = (fmax, rmin, rmax, dB)
        adv = float(self.c.grid_step_m) if grid else self.lane_advance()
        pts: list[tuple[float, float]] = []
        f, r = 0.0, 0.0
        if grid:
            side = 1 if getattr(self.c, "grid_first_side", "right") == "right" else -1
        else:
            side = 1 if (rmax - r) >= (r - rmin) else -1
        while True:
            tgt = rmax if side > 0 else rmin
            pts.append((f, tgt)); r = tgt
            if f + adv > fmax:
                break
            f += adv; pts.append((f, r)); side = -side
        self.wps = [p for p in pts if abs(p[1]) > 1e-6 or abs(p[0]) > 1e-6]
        self.wi = 0
        self.say(f"{'grid' if grid else 'zig-zag'} {len(self.wps)} legs, lane step {adv:.2f} m, F<={fmax:.1f} R[{rmin:.1f},{rmax:.1f}]")

    # ------------------------------------------------------------------ main step
    def step(self, i: Inputs) -> Out:
        now = i.now
        dt = min(0.25, max(0.01, now - self.prev_now)) if self.prev_now is not None else 0.05
        self.prev_now = now
        valid = i.rc_age < 1.0 and i.rc7 >= 800
        sw_manual = valid and i.rc7 >= self.sw.high_min_us                   # HIGH   : manual take-over / abort
        sw_off = valid and i.rc7 <= self.sw.low_max_us                       # LOW    : off, CH6 modes as usual
        sw_auto = valid and not sw_manual and not sw_off                     # MIDDLE : autonomous
        if sw_off:
            self.trig_ready = True                                           # the switch must be seen OFF before it can start anything

        active = self.state in ("TAKEOFF", "CLIMB", "SEARCH", "TURN", "TRACK", "APPROACH", "DESCEND")
        engaging = self.state == "ENGAGE"
        landing = self.state in ("LANDING", "FAILSAFE")

        # ---- PAUSE / RESUME: CH7 HIGH while searching = the autopilot goes to FlowHold at once (pilot flies). CH7 back to MIDDLE = resume the SAME
        #      search where it stopped. The pilot's hand fix (e.g. the nose turned back) becomes the new reference: nose = forward again.
        if sw_manual and i.armed and self.state in ("SEARCH", "TRACK", "APPROACH"):
            self.pause_pos = self._room_xy(i.n, i.e); self.pause_t = now
            self.goto("PAUSED", now, "CH7 HIGH: paused. Fix the drone by hand, then CH7 to the MIDDLE to resume (CH7 LOW cancels)")
            return Out()
        if self.state == "PAUSED":
            if not i.armed or i.mode == "LAND" or i.rc_age > 1.0 or sw_off:
                self.trig_ready = False
                self.goto("MANUAL", now, "pilot took over (cancelled while paused)")
                return Out()
            if sw_auto and i.on_ground is False and (i.h or 0.0) > 0.3:
                self.goto("RESUME", now, "CH7 middle: resuming")
                return Out("mode", arg=float(self.guided_id))
            return Out()
        if self.state == "RESUME":
            if sw_manual:
                self.goto("PAUSED", now, "CH7 HIGH again: paused")
                return Out()
            if not sw_auto or not i.armed or i.rc_age > 1.0 or i.mode == "LAND":
                self.trig_ready = False
                self.goto("MANUAL", now, "pilot took over (cancelled while resuming)")
                return Out()
            if i.mode != "GUIDED":
                if now - self.t_state > 4.0:
                    self.goto("PAUSED", now, "the autopilot did not accept Guided: still paused (CH7 high, then middle to try again)")
                    return Out()
                return Out("mode", arg=float(self.guided_id)) if int(now * 2) != int((now - dt) * 2) else Out()
            f_p, r_p = self.pause_pos                       # re-anchor: where the drone is NOW is where the search stopped, nose = forward
            self.yaw0 = self.yaw_cmd = i.yaw
            c, sn = math.cos(self.yaw0), math.sin(self.yaw0)
            self.p0 = (i.n - (c * f_p - sn * r_p), i.e - (sn * f_p + c * r_p))
            self.t_search += now - self.pause_t; self.t_leg += now - self.pause_t
            self.last_prog = (now, i.n, i.e); self.marker = None; self.n_marker_obs = 0
            self.goto("SEARCH", now, f"resumed at waypoint {self.wi + 1} of {len(self.wps)}")
            return Out("vel", 0, 0, self._hold_h(i.h, self.c.flight_height_m), self.yaw0)

        # ---- manual take-over / loss of the trigger: ALWAYS wins, then the Pi sends nothing ----------
        if active or engaging:
            lost = (not sw_auto) or (i.mode != "GUIDED" and not engaging) or i.rc_age > 1.0
        elif landing:                                   # the autopilot is landing (LAND mode); only the pilot's switch matters
            lost = valid and not sw_auto
        else:
            lost = False
        if lost:
            self.trig_ready = False
            self.sent_land = False
            why = "CH7 HIGH (manual)" if sw_manual else ("CH7 LOW" if sw_off else ("mode changed" if i.mode != "GUIDED" else "RC lost"))
            self.goto("MANUAL", now, f"pilot took over ({why})")
            # HIGH is handled by the autopilot itself (aux FlowHold). On LOW/mode change hand back the mode CH6 selects.
            if sw_off and i.mode in ("GUIDED", "LAND"):
                self.restore_until = now + 5.0
                return Out("mode", arg=float(i.manual_mode))
            return Out()
        # ---- runaway guard: the autopilot's velocity loop can overshoot (seen: 0.64 m/s while 0.25 was commanded). Too fast for too long ->
        #      cancel the mission, put the autopilot in BRAKE and hand control to the pilot. Never waits for the pilot to notice.
        if self.state in ("SEARCH", "TURN", "TRACK", "APPROACH", "DESCEND") and i.speed > float(getattr(self.c, "runaway_speed_mps", 0.55)):
            self.over_t += dt
            if self.over_t > 0.4:
                self.over_t = 0.0
                self.say(f"RUNAWAY: speed {i.speed:.2f} m/s: braking, YOU have control")
                self.goto("MANUAL", now, "runaway speed")
                return Out("mode", arg=17.0)          # ArduCopter BRAKE
        else:
            self.over_t = 0.0

        if self.state == "MANUAL":
            if now < self.restore_until and sw_off and i.mode in ("GUIDED", "LAND") and int(now * 2) != int((now - dt) * 2):
                return Out("mode", arg=float(i.manual_mode))
            if self.trig_ready:
                self.goto("IDLE", now, "ready again")
            return Out()

        # ---- IDLE: waiting for a trigger -----------------------------------------------------------
        if self.state in ("IDLE", "LEG_WAIT"):
            self.sent_land = False
            if self.state == "LEG_WAIT" and not i.armed and self.c.auto_arm and sw_auto and now - self.t_state > 5.0 \
                    and i.on_ground and self.trig_ready:
                self.say("auto-arm for the next leg")
                return Out("arm")
            if not (self.trig_ready and sw_auto and i.armed and i.on_ground):
                return Out()
            problems = self._preflight(i)
            if problems:
                if now - self.t_state > 2.0:
                    self.t_state = now
                    self.say("not starting: " + problems)
                return Out()
            self.t_leg = now
            self.search_pass = 1
            self.yaw_pre = i.yaw                  # remember where the nose points on the pad, before the motors lift the drone            self.max_away = 0.0
            self.marker, self.n_marker_obs, self.marker_P = None, 0, 0.0
            if i.mode != "GUIDED":
                self.goto("ENGAGE", now, f"{self.legs[self.leg].name}: switching to Guided")
                self.t_mode_cmd = now
                return Out("mode", arg=float(self.guided_id))
            self.goto("TAKEOFF", now, f"{self.legs[self.leg].name}, looking for marker {self.target_id}")
            return Out("takeoff", arg=self.c.takeoff_height_m)

        if self.state == "ENGAGE":
            if i.mode == "GUIDED":
                self.goto("TAKEOFF", now, f"looking for marker {self.target_id}")
                return Out("takeoff", arg=self.c.takeoff_height_m)
            if now - self.t_state > 4.0:
                self.say("Guided was refused (position estimate not ready?) - nothing started; flip CH7 low then middle to retry")
                self.trig_ready = False
                self.goto("IDLE", now)
                return Out()
            if now - self.t_mode_cmd > 1.0:
                self.t_mode_cmd = now
                return Out("mode", arg=float(self.guided_id))
            return Out()

        # ---- common in-flight safety ---------------------------------------------------------------
        if active:
            why = self._inflight_problem(i)
            if why:
                self.say("FAILSAFE: " + why)
                self.goto("FAILSAFE", now, why)
                self.sent_land = False
        if active and self.state not in ("TAKEOFF", "CLIMB"):
            self.max_away = max(self.max_away, math.hypot(i.n - self.p0[0], i.e - self.p0[1]))
        self._update_marker(i.seen, dt)
        if i.h is None and self.state not in ("FAILSAFE", "LANDING"):
            return Out("vel", 0, 0, 0, self.yaw_cmd)

        if self.state == "TAKEOFF":
            # Airborne (rangefinder) is enough: the autopilot's own height estimate (barometer) can call the takeoff target 'reached' while the
            # rangefinder still reads ~0.35 m. From here the Pi climbs to flight height on the rangefinder (CLIMB).
            if i.h is not None and i.h >= min(0.8 * self.c.takeoff_height_m, 0.25):
                self.yaw0 = self.yaw_pre if self.yaw_pre is not None else i.yaw      # NOT the heading at 25 cm up: the nose may have wandered at lift-off
                self.p0, self.yaw_cmd = (i.n, i.e), self.yaw0
                if abs(wrap_pi(self.yaw0 - i.yaw)) > math.radians(1.0):
                    self.say(f"yaw wandered {math.degrees(wrap_pi(i.yaw - self.yaw0)):+.1f} deg at lift-off: turning back to the pre-takeoff heading")
                self.goto("CLIMB", now)
            elif now - self.t_state > 10.0:
                self.goto("FAILSAFE", now, "takeoff did not lift off")
            if now - self.t_state > 3.0 and (i.h or 0) < 0.1 and int((now - self.t_state) / 3.0) != int((now - self.t_state - dt) / 3.0):
                return Out("takeoff", arg=self.c.takeoff_height_m)      # command may have been missed: repeat every 3 s
            return Out()

        if self.state == "CLIMB":
            vd = self._hold_h(i.h, self.c.flight_height_m, self.c.climb_speed_mps)
            self.t_ok = self.t_ok + dt if abs(i.h - self.c.flight_height_m) < 0.08 else 0.0
            if self.t_ok > 1.5:
                self.t_ok = 0.0
                self._build_zigzag(i.scan)
                self.t_search = now
                self.last_prog = (now, i.n, i.e)
                self.goto("SEARCH", now)
            return Out("vel", 0, 0, vd, self.yaw0)

        if self.state == "SEARCH":
            vd = self._hold_h(i.h, self.c.flight_height_m)
            if self.marker is not None and self.n_marker_obs >= 3 and now - self.last_seen_t < 1.0:
                self.goto("TRACK", now, f"marker {self.target_id} seen")
                return Out("vel", 0, 0, vd, self.yaw0)
            if now - self.t_search > self.c.max_search_s or now - self.t_leg > self.c.max_leg_s:
                self.goto("FAILSAFE", now, "search time over, marker not found")
                return Out()
            if self.wi >= len(self.wps):
                if getattr(self.c, "search_pattern", "zigzag") == "grid" and getattr(self.c, "grid_land_if_not_found", True):
                    self.goto("FAILSAFE", now, f"grid finished ({self.c.grid_length_m:.0f} m forward), marker {self.target_id} not found: landing here")
                    return Out()
                if self.search_pass == 1:
                    self.turn_target = wrap_pi(self.yaw0 + math.pi)
                    self.goto("TURN", now, "first pass done, turning round to search back toward the start")
                    return Out("vel", 0, 0, vd, self.yaw0)
                self.goto("FAILSAFE", now, "whole room searched, marker not found")
                return Out()
            f, r = self._room_xy(i.n, i.e)
            tf, tr = self.wps[self.wi]
            ef, er = tf - f, tr - r
            dist = math.hypot(ef, er)
            if dist < 0.25:
                self.wi += 1
                self.last_prog = (now, i.n, i.e)
                return Out("vel", 0, 0, vd, self.yaw0)
            if math.hypot(i.n - self.last_prog[1], i.e - self.last_prog[2]) > 0.3:
                self.last_prog = (now, i.n, i.e)
            elif now - self.last_prog[0] > 5.0:
                self.say(f"no progress to waypoint {self.wi}, skipping")
                self.wi += 1
                self.last_prog = (now, i.n, i.e)
            sp = min(self.c.search_speed_mps, self.sm.kp_xy * dist)
            vf, vr = ef / dist * sp, er / dist * sp
            vn, ve = self._room_to_ned_v(vf, vr)
            return Out("vel", vn, ve, vd, self.yaw0)

        if self.state == "TURN":                           # rotate in place, slowly, then sweep the room again facing the other way
            vd = self._hold_h(i.h, self.c.flight_height_m)
            if self.marker is not None and self.n_marker_obs >= 3 and now - self.last_seen_t < 1.0:
                self.goto("TRACK", now, f"marker {self.target_id} seen")
                return Out("vel", 0, 0, vd, self.yaw_cmd)
            step = math.radians(self.sm.max_yaw_rate_dps) * dt
            self.yaw_cmd = wrap_pi(self.yaw_cmd + float(np.clip(wrap_pi(self.turn_target - self.yaw_cmd), -step, step)))
            if abs(wrap_pi(self.turn_target - i.yaw)) < math.radians(6) and abs(wrap_pi(self.turn_target - self.yaw_cmd)) < 1e-3:
                self.yaw0, self.p0 = self.turn_target, (i.n, i.e)
                self.search_pass = 2
                self._build_zigzag(i.scan)
                self.last_prog = (now, i.n, i.e)
                self.goto("SEARCH", now, "pass 2")
            return Out("vel", 0, 0, vd, self.yaw_cmd)

        if self.state == "TRACK":                          # stop and let the estimate settle
            vd = self._hold_h(i.h, self.c.flight_height_m)
            if now - self.t_state > 1.2:
                if self.marker is not None:
                    self.goto("APPROACH", now, f"marker at {np.linalg.norm(self.marker - np.array([i.n, i.e])):.2f} m")
                else:
                    self.goto("SEARCH", now, "lost the marker")
            return Out("vel", 0, 0, vd, self.yaw0)

        if self.state == "APPROACH":
            vd = self._hold_h(i.h, self.c.flight_height_m)
            err = self.marker - np.array([i.n, i.e])
            dist = float(np.hypot(*err))
            if now - self.last_seen_t > 8.0 and dist > 0.8:
                self.marker = None; self.n_marker_obs = 0
                self.goto("SEARCH", now, "marker lost for too long, searching again")
                self.wi = max(0, self.wi - 1)
                return Out("vel", 0, 0, vd, self.yaw0)
            sp = min(self.c.approach_speed_mps, self.sm.kp_xy * dist)
            vn, ve = (err / dist * sp) if dist > 1e-6 else (0.0, 0.0)
            self.t_ok = self.t_ok + dt if dist < self.c.land_xy_tol_m else 0.0
            if self.t_ok > 1.0:
                self.t_ok = 0.0
                self.goto("DESCEND", now, f"centred over the marker ({dist * 100:.0f} cm)")
            return Out("vel", float(vn), float(ve), vd, self.yaw0)

        if self.state == "DESCEND":
            err = self.marker - np.array([i.n, i.e])
            dist = float(np.hypot(*err))
            sp = min(0.15, self.sm.kp_xy * dist)
            vn, ve = (err / dist * sp) if dist > 1e-6 else (0.0, 0.0)
            vd = self.c.descend_speed_mps if dist < 0.15 else (0.0 if dist > 0.25 else 0.5 * self.c.descend_speed_mps)
            if i.h is not None and i.h <= self.c.land_hand_off_height_m:
                self.say(f"hand over to the autopilot LAND at {dist * 100:.0f} cm from the marker")
                self.goto("LANDING", now)
                self.sent_land = True
                return Out("land")
            return Out("vel", float(vn), float(ve), float(vd), self.yaw0)

        if self.state == "FAILSAFE":
            if not self.sent_land:
                self.sent_land = True
                return Out("land")
            if i.on_ground and not i.armed:
                self.goto("LEG_DONE", now, "landed (failsafe)")
            return Out()

        if self.state == "LANDING":
            if not i.armed or (i.on_ground and i.h is not None and i.h < 0.12 and now - self.t_state > 3.0):
                self.say(f"landed, leg {self.leg + 1} done")
                self.goto("LEG_DONE", now)
            return Out()

        if self.state == "LEG_DONE":
            self.leg += 1
            self.trig_ready = False
            if self.leg >= len(self.legs):
                self.goto("DONE", now, "all legs complete")
            else:
                self.goto("LEG_WAIT", now, f"next: {self.legs[self.leg].name} (re-arm, CH6 low->high)")
            return Out()

        if self.state == "DONE":
            # Hand the autopilot back to the pilot's CH6 mode (it stays in LAND after a safety landing, and LAND will not arm), and allow a new run
            # (CH7 low again) without restarting the program.
            if not i.armed and i.mode in ("LAND", "GUIDED") and int(now) != int(now - dt):
                return Out("mode", arg=float(i.manual_mode))
            if not i.armed and sw_off:
                self.leg = 0; self.marker = None; self.n_marker_obs = 0; self.sent_land = False; self.trig_ready = True
                self.goto("IDLE", now, "ready for a new run")
            return Out()

        return Out()

    # ------------------------------------------------------------------ checks
    def _preflight(self, i: Inputs) -> str:
        p = []
        if i.scan is None or i.scan_age > 0.6: p.append("no lidar data")
        if i.h is None or i.h_age > 0.5: p.append("no rangefinder")
        if not i.ekf_ok: p.append("EKF has no flow velocity/position")
        if i.batt_v < self.c.min_battery_v + 0.5: p.append(f"battery {i.batt_v:.1f} V")
        if i.scan is not None:
            close = np.nanmin(i.scan.dist_m) if np.isfinite(i.scan.dist_m).any() else 9.9
            if close < self.dmin: p.append(f"obstacle {close:.2f} m (< {self.dmin} m)")
        return ", ".join(p)

    def _inflight_problem(self, i: Inputs) -> str:
        if i.scan is None or i.scan_age > 0.6:
            return "lidar data lost"
        if i.h is None or i.h_age > 1.0:
            return "rangefinder lost"
        if not i.ekf_ok:
            return "EKF lost flow/position"
        if i.batt_v < self.c.min_battery_v:
            self.t_batt = self.t_batt or i.now
            if i.now - self.t_batt > 2.0:
                return f"battery low {i.batt_v:.1f} V"
        else:
            self.t_batt = None
        if i.now - self.t_leg > self.c.max_leg_s:
            return "leg time limit"
        return ""
