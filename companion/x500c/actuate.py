"""The one place a Mission output becomes autopilot messages (shared by the real runtime and the simulator test)."""
from __future__ import annotations
import math

from .fc import CommandsLocked, FlightController
from .geom import body_to_ned_xy, ned_to_body_xy
from .mission import Out
from .safety import Slew, Supervisor


def apply(out: Out, fc: FlightController, sup: Supervisor, slew: Slew, s, scan, t: float, speed_cap: float) -> str:
    """Send `out` to the autopilot. Velocity goes through: speed cap -> lidar bubble -> acceleration limit.
    Returns a short note for the log. If the FlightController is locked (dry run) nothing is sent and the note starts with BLOCKED."""
    try:
        if out.kind == "vel":
            vf, vr = ned_to_body_xy(out.vn, out.ve, s.yaw)
            sp = math.hypot(vf, vr)
            if sp > speed_cap:
                vf, vr = vf * speed_cap / sp, vr * speed_cap / sp
            vf, vr, info = sup.limit(vf, vr, scan)
            vn, ve = body_to_ned_xy(vf, vr, s.yaw)
            vn, ve = slew.step((vn, ve), t)
            note = f"vel n={vn:+.2f} e={ve:+.2f} d={out.vd:+.2f}" + (f" [{info['reason']}]" if info["limited"] else "")
            fc.send_velocity_ned(vn, ve, out.vd, out.yaw if out.yaw is not None else s.yaw)
            return note
        slew.reset((s.vx, s.vy), t)
        if out.kind == "takeoff":
            fc.takeoff(out.arg); return f"takeoff {out.arg} m"
        if out.kind == "land":
            fc.land(); return "land"
        if out.kind == "arm":
            fc.arm(); return "arm"
        if out.kind == "mode":
            fc.set_mode(int(out.arg)); return f"mode {int(out.arg)}"
        return ""
    except CommandsLocked as e:
        return f"BLOCKED (dry run): would {e}"
