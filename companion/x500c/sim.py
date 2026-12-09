"""Tiny physical stand-in for the room, the drone, the lidar and the camera (used by the tests and `tools/sim_run.py`).
Everything here is made-up physics at the level needed to prove the LOGIC: velocity tracking lag, walls, a marker on the floor, a camera cone."""
from __future__ import annotations
import math
import numpy as np

from .lidar import ScanBuilder
from .mission import Inputs, Out, Seen, Mission
from .safety import Supervisor, Slew
from .geom import wrap_pi, cam_to_body_rot


class World:
    def __init__(self, L=10.0, W=6.0, markers=None, seed=0, cam_pitch_deg=90.0, cam_fov_h=69.4, cam_fov_v=42.5, cam_off=(0.105, 0.0, 0.16), cam_rot_deg=0.0):
        self.L, self.W = L, W
        self.markers = {102: (8.0, 0.5)} if markers is None else markers      # id -> (forward, right) metres from the room's near wall centre
        self.rng = np.random.default_rng(seed)
        self.R_bc = cam_to_body_rot(cam_pitch_deg, cam_rot_deg)
        self.fh, self.fv, self.off = math.radians(cam_fov_h), math.radians(cam_fov_v), cam_off
        self.reset(0.0, 0.0, 0.0)

    def reset(self, x, y, yaw):
        self.x, self.y, self.yaw, self.z_up = x, y, yaw, 0.0       # x forward along the room, y right
        self.vx = self.vy = self.vz = 0.0
        self.armed = False; self.mode = "STABILIZE"; self.t = 0.0
        self.cmd = (0.0, 0.0, 0.0, yaw); self.takeoff_to = None
        self.crashed = False; self.min_wall = 99.0

    # ---- physics ---------------------------------------------------------------
    def step(self, dt):
        self.t += dt
        if self.mode == "LAND":
            self.cmd = (0, 0, +0.4 if self.z_up > 0.3 else 0.25, self.yaw); self.takeoff_to = None
        vx_c, vy_c, vd_c, yaw_c = self.cmd
        if self.takeoff_to is not None:
            vd_c = -min(0.5, 1.5 * (self.takeoff_to - self.z_up)); vx_c = vy_c = 0.0
            if self.z_up >= self.takeoff_to - 0.02: self.takeoff_to = None
        if not self.armed or (self.mode not in ("GUIDED", "LAND")):
            vx_c = vy_c = 0.0; vd_c = 0.0 if self.z_up > 0 and self.armed else 0.0
        a = 1.0 - math.exp(-dt / 0.35)                              # first-order velocity tracking (flight data: ~0.3 s)
        self.vx += (vx_c - self.vx) * a; self.vy += (vy_c - self.vy) * a; self.vz += (-vd_c - self.vz) * a
        self.x += self.vx * dt; self.y += self.vy * dt; self.z_up = max(0.0, self.z_up + self.vz * dt)
        self.yaw += np.clip(wrap_pi(yaw_c - self.yaw), -math.radians(25) * dt, math.radians(25) * dt)
        if self.mode == "LAND" and self.z_up <= 0.0 and self.armed:
            self.armed = False
        self.min_wall = min(self.min_wall, self.wall_clear())

    def wall_clear(self):
        return min(self.x, self.L - self.x, self.y + self.W / 2, self.W / 2 - self.y)

    # ---- sensors ---------------------------------------------------------------
    def lidar(self):
        b = ScanBuilder(min_valid=0.2, max_valid=11.0)
        for a10 in range(0, 3600, 12):
            a = a10 / 10
            th = math.radians(a) + self.yaw
            dx, dy = math.cos(th), math.sin(th)
            ts = []
            if dx > 1e-9: ts.append((self.L - self.x) / dx)
            if dx < -1e-9: ts.append((0 - self.x) / dx)
            if dy > 1e-9: ts.append((self.W / 2 - self.y) / dy)
            if dy < -1e-9: ts.append((-self.W / 2 - self.y) / dy)
            b.add(a, min(t for t in ts if t > 0) + float(self.rng.normal(0, 0.01)))
        return b.finish(self.t)

    def rangefinder_h(self):
        return self.z_up + float(self.rng.normal(0, 0.01))

    def camera_sees(self, mid):
        """Marker centre in the camera frame; None if outside the camera cone / too small to decode."""
        mx, my = self.markers[mid]
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = mx - self.x, my - self.y
        fwd, right = cy * dx + sy * dy, -sy * dx + cy * dy                 # body frame, horizontal
        down = self.z_up + 0.31                                            # Pixhawk height above the floor
        pb = np.array([fwd - self.off[0], right - self.off[1], down - self.off[2]])
        xc, yc, zc = self.R_bc.T @ pb                                      # marker in the camera frame
        if zc < 0.2: return None
        if abs(math.atan2(xc, zc)) > self.fh / 2 * 0.92 or abs(math.atan2(yc, zc)) > self.fv / 2 * 0.92: return None
        rng = math.sqrt(xc * xc + yc * yc + zc * zc)
        up_cam = self.R_bc.T @ np.array([0.0, 0.0, -1.0])                  # floor normal seen from the camera
        side_px = 924 * 0.15 / rng * max(0.05, abs(float(up_cam @ (-np.array([xc, yc, zc]) / rng))))   # foreshortening
        if side_px < 19: return None                                       # measured: a 15 cm marker is decoded down to ~19 px
        return xc, yc, zc, rng

    def seen(self, t_now):
        out = []
        for mid in self.markers:
            r = self.camera_sees(mid)
            if r is None or self.rng.random() > 0.8: continue                # ~80 % detection rate at 10 Hz
            xc, yc, zc, rng = r
            sig = 0.01 + 0.012 * rng * rng
            mx, my = self.markers[mid]
            n_true, e_true = mx, my                                         # in the room frame; the sim uses the room frame as "NED"
            out.append((mid, n_true + float(self.rng.normal(0, sig)), e_true + float(self.rng.normal(0, sig)), rng))
        return out


class Cfg:   # minimal stand-in so tests can build a Mission without a TOML file
    pass


def run(cfg, world: World, start=(1.0, 0.0, 0.0), max_s=900.0, rc=None, hook=None, dt=0.05):
    """Close the loop: world <-> Supervisor/Slew <-> Mission. Returns (mission, world, trace)."""
    m = Mission(cfg)
    sup = Supervisor(cfg.mission.min_clearance_m)
    slew = Slew(cfg.smooth.max_accel_mps2)
    world.reset(*start)
    world.armed = True; world.mode = "STABILIZE"
    rc = rc or (lambda t: (1000, 1500))
    trace = []; t = 0.0; max_speed = 0.0; last_cmd = None; max_acc = 0.0; left_wait = m.state not in ('LEG_WAIT', 'DONE')
    while t < max_s:
        rc6, rc7 = rc(t)
        if rc7 >= 1700 and world.mode in ('GUIDED', 'LAND'): world.mode = 'FLOWHOLD'      # the autopilot's own aux function: CH7 HIGH = FlowHold, instantly
        scan = world.lidar() if int(t / dt) % 6 == 0 or 'scan' not in locals() else scan
        seen = []
        if int(t / dt) % 2 == 0:
            for mid, n, e, rr in world.seen(t):
                seen.append(Seen(mid, t, n, e, rr))
        inp = Inputs(now=t, armed=world.armed, mode=world.mode, rc6=rc6, rc7=rc7, rc_age=0.0, yaw=world.yaw, n=world.x, e=world.y,
                     h=world.rangefinder_h(), h_age=0.0, scan=scan, scan_age=0.0, seen=seen, batt_v=23.0, ekf_ok=True, on_ground=world.z_up < 0.15)
        out = m.step(inp)
        if hook: hook(t, m, world, out)
        if out.kind == "takeoff":
            if world.armed and world.mode == "GUIDED": world.takeoff_to = out.arg
        elif out.kind == "land":
            world.mode = "LAND"
        elif out.kind == "arm":
            world.armed = True
        elif out.kind == "mode":
            world.mode = {4: "GUIDED", 9: "LAND"}.get(int(out.arg), "OTHER")
        elif out.kind == "vel":
            # body-frame limit by the lidar bubble, then slew
            c, s = math.cos(world.yaw), math.sin(world.yaw)
            vf, vr = c * out.vn + s * out.ve, -s * out.vn + c * out.ve
            vf, vr, info = sup.limit(vf, vr, scan)
            vn, ve = c * vf - s * vr, s * vf + c * vr
            vn, ve = slew.step((vn, ve), t)
            world.cmd = (vn, ve, out.vd, out.yaw if out.yaw is not None else world.yaw)
        else:
            if m.state in ("MANUAL",):
                world.cmd = (0, 0, 0, world.yaw)
            slew.reset((world.vx, world.vy), t)
        world.step(dt)
        sp = math.hypot(world.vx, world.vy); max_speed = max(max_speed, sp)
        if m.state not in ('LEG_WAIT', 'DONE'):
            left_wait = True
        if left_wait and m.state in ('LEG_WAIT', 'DONE'):
            break
        t += dt
    return m, world, {"max_speed": max_speed, "t": t}
