"""Obstacle supervisor: the last filter before any velocity command leaves the Pi.

For every lidar sector the drone may only approach that obstacle at a speed that shrinks to ZERO at
`min_clearance`. Inside the clearance it is pushed gently away. The wall can therefore never be reached
by anything the mission asks for.
"""
from __future__ import annotations
import math
import numpy as np
from .lidar import N_SECTORS, SECTOR_DEG, Scan


class Supervisor:
    def __init__(self, min_clearance=0.8, slow_zone=1.2, gain=0.8, push_gain=0.6, push_max=0.25):
        self.dmin, self.zone, self.gain, self.push_gain, self.push_max = min_clearance, slow_zone, gain, push_gain, push_max
        self.holding = False                                 # True while something is inside the stop distance (the mission pauses its stuck-timer)
        ang = np.radians(np.arange(N_SECTORS) * SECTOR_DEG)
        self.ux, self.uy = np.cos(ang), np.sin(ang)       # unit vector to each sector, body (forward, right)

    def limit(self, vf: float, vr: float, scan: Scan | None) -> tuple[float, float, dict]:
        """-> (vf, vr, info). `info['closest']` is the nearest return in metres (nan if none)."""
        if scan is None:
            self.holding = False
            return 0.0, 0.0, {"closest": float("nan"), "limited": True, "reason": "no lidar"}
        d = scan.dist_m
        ok = np.isfinite(d)
        info = {"closest": float(np.nanmin(d)) if ok.any() else float("nan"), "limited": False, "reason": ""}
        # Stop distance: anything (any direction) inside it -> hold still until it moves away. No pushing, no sliding.
        self.holding = bool(ok.any() and np.nanmin(d) < self.dmin)
        if self.holding:
            info["limited"], info["reason"] = True, f"obstacle within {self.dmin:.2f} m ({info['closest']:.2f} m): holding until it moves away"
            return 0.0, 0.0, info
        pf = pr = 0.0
        eps = 0.02
        near = np.nonzero(ok & (d < self.dmin + self.zone))[0]
        for k in near[np.argsort(d[near])]:             # nearest first: the wall normal is removed before the diagonal rays
            ux, uy, dist = self.ux[k], self.uy[k], d[k]
            if dist < self.dmin:                             # too close: back away from it (and never approach it)
                push = min(self.push_max, self.push_gain * (self.dmin - dist))
                pf -= push * ux
                pr -= push * uy
                info["limited"], info["reason"] = True, f"inside clearance {dist:.2f} m at {k * SECTOR_DEG:.0f} deg"
                vin = vf * ux + vr * uy
                if vin > 0:
                    vf -= vin * ux; vr -= vin * uy
                continue
            speed = math.hypot(vf, vr)
            if speed < 1e-6:
                continue
            # Would moving along the CURRENT direction bring this point inside the clearance circle? (sliding along a wall: no)
            hx, hy = vf / speed, vr / speed
            b = hx * ux * dist + hy * uy * dist              # direction . P
            c = dist * dist - (self.dmin - eps) ** 2
            disc = b * b - c
            if b <= 0 or disc < 0:
                continue
            t_hit = b - math.sqrt(disc)                      # metres of travel before entering the clearance circle
            if t_hit >= self.zone:
                continue
            vin = vf * ux + vr * uy
            vmax = max(0.0, self.gain * (dist - self.dmin))
            if vin > vmax:
                vf -= (vin - vmax) * ux
                vr -= (vin - vmax) * uy
                info["limited"], info["reason"] = True, f"obstacle {dist:.2f} m at {k * SECTOR_DEG:.0f} deg"
        return vf + pf, vr + pr, info


class Slew:
    """Acceleration limiter so every velocity change is smooth (no snapping)."""

    def __init__(self, max_accel: float):
        self.a, self.v, self.t = max_accel, np.zeros(2), None

    def reset(self, v=(0.0, 0.0), t=None):
        self.v, self.t = np.array(v, float), t

    def step(self, want: tuple[float, float], t: float) -> tuple[float, float]:
        dt = 0.05 if self.t is None else min(0.25, max(0.0, t - self.t))
        self.t = t
        w = np.array(want, float)
        dv = w - self.v
        n = float(np.hypot(*dv))
        lim = self.a * dt
        self.v = w.copy() if n <= lim else self.v + dv / n * lim
        return float(self.v[0]), float(self.v[1])
