#!/usr/bin/env python3
"""Replay of the autonomous mission in a browser: two ArUco markers, three flights (take off, search, land; three times).
Runs the REAL Mission / Supervisor / Slew code against the simple room of x500c.sim (no SITL, no hardware) and writes ONE
self-contained html file with the X500 CAD model, the room, both markers, the flown paths, scopes and the mission log.
  python tools/mission_viz.py                                  # -> logs/mission_viz.html
  python tools/mission_viz.py --targets 102,101,102 --start 1.8,0.0 --marker 8.0,0.5 --yaw 0
The flight plan (which marker each flight lands on) comes from --targets; config.toml is not changed."""
import argparse, base64, copy, json, math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import cv2
from x500c import config
from x500c.config import Cfg
from x500c.geom import body_to_ned_xy, ned_to_body_xy
from x500c.mission import Inputs, Mission, Seen
from x500c.safety import Slew, Supervisor
from x500c.sim import World

HERE = Path(__file__).resolve().parent
MODEL = HERE.parent.parent / "frontend" / "public" / "models" / "x500_frame.bin"

ap = argparse.ArgumentParser()
ap.add_argument("--start", default="1.0,0.0", help="marker 101 (lift-off) = where the drone starts: forward,right metres from the near wall centre")
ap.add_argument("--marker", default="8.0,0.5", help="marker 102 (landing): forward,right")
ap.add_argument("--targets", default="102,101,102", help="marker each flight lands on, in order")
ap.add_argument("--yaw", type=float, default=0.0, help="start heading, degrees (0 = facing down the room)")
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("--out", default=str(HERE.parent / "logs" / "mission_viz.html"))
a = ap.parse_args()

pos = {101: tuple(map(float, a.start.split(","))), 102: tuple(map(float, a.marker.split(",")))}
targets = [int(x) for x in a.targets.split(",")]
raw = copy.deepcopy(config.load().raw())
raw["mission"]["legs"] = [{"name": f"flight {k + 1}", "target_marker": t} for k, t in enumerate(targets)]
cfg = Cfg(raw)

# ---- closed loop: world <-> Mission -> speed cap -> lidar bubble -> slew (same chain as x500c.actuate) ----------------
w = World(markers=dict(pos), seed=a.seed)
w.reset(pos[101][0], pos[101][1], math.radians(a.yaw)); w.armed = True; w.mode = "STABILIZE"
m = Mission(cfg); sup = Supervisor(cfg.mission.min_clearance_m); slew = Slew(cfg.smooth.max_accel_mps2)
cap = cfg.smooth.speed_limit_mps
dt, t, k, scan = 0.05, 0.0, 0, None
t_switch = 0.0                       # when the pilot last armed + started the CH7 LOW -> MIDDLE sequence
frames, events, plans, flights = [], [], [], []
n_log, wps_seen, next_frame, seen_t = 0, None, 0.0, -9.0
leg_start = {"t": None, "from": 101}
min_wall, max_speed = 99.0, 0.0

while t < 3000 and m.state != "DONE":
    if m.state == "LEG_WAIT" and not w.armed and m.t_state + 4.0 < t:       # pilot walks over, re-arms (CH5), CH7 LOW then MIDDLE
        w.armed, w.mode, t_switch = True, "STABILIZE", t
    rc7 = 1000 if (t - t_switch < 2.0 or (m.state == "LEG_WAIT" and not w.armed)) else 1500
    if k % 6 == 0:
        scan = w.lidar()
    seen = [Seen(mid, t, n, e, rr) for mid, n, e, rr in w.seen(t)] if k % 2 == 0 else []
    inp = Inputs(now=t, armed=w.armed, mode=w.mode, rc6=1000, rc7=rc7, rc_age=0.0, yaw=w.yaw, n=w.x, e=w.y, h=w.rangefinder_h(), h_age=0.0,
                 scan=scan, scan_age=0.0, seen=seen, batt_v=23.0, ekf_ok=True, on_ground=w.z_up < 0.15, manual_mode=0)
    leg = m.leg
    out = m.step(inp)
    if out.kind == "takeoff":
        if w.armed and w.mode == "GUIDED": w.takeoff_to = out.arg
    elif out.kind == "land":
        w.mode = "LAND"
    elif out.kind == "mode":
        w.mode = {4: "GUIDED", 9: "LAND"}.get(int(out.arg), "OTHER")
    elif out.kind == "vel":
        vf, vr = ned_to_body_xy(out.vn, out.ve, w.yaw)
        sp = math.hypot(vf, vr)
        if sp > cap: vf, vr = vf * cap / sp, vr * cap / sp
        vf, vr, _ = sup.limit(vf, vr, scan)
        vn, ve = slew.step(body_to_ned_xy(vf, vr, w.yaw), t)
        w.cmd = (vn, ve, out.vd, out.yaw if out.yaw is not None else w.yaw)
    else:
        slew.reset((w.vx, w.vy), t)

    for line in m.log[n_log:]:
        events.append({"t": round(t, 2), "leg": leg, "msg": line})
        if line.startswith("ENGAGE"):
            leg_start["t"] = t
        if line.startswith("LEG_DONE"):
            tgt = targets[leg]; ex, ey = pos[tgt]
            flights.append({"n": leg + 1, "from": leg_start["from"], "to": tgt, "t0": round(leg_start["t"] or 0, 1), "t1": round(t, 1),
                            "err_cm": round(math.hypot(w.x - ex, w.y - ey) * 100, 1), "landed": [round(w.x, 2), round(w.y, 2)],
                            "failsafe": "failsafe" in line})
            leg_start["from"] = tgt if flights[-1]["err_cm"] < 25 else None
    n_log = len(m.log)
    if m.wps is not wps_seen and m.wps:                 # a new zig-zag plan: mission frame (forward, right of the pose it was built at) -> room
        wps_seen = m.wps
        c, s = math.cos(m.yaw0), math.sin(m.yaw0)
        plans.append({"t": round(t, 2), "leg": leg, "pts": [[round(m.p0[0] + c * f - s * r, 3), round(m.p0[1] + s * f + c * r, 3)] for f, r in m.wps]})
    tgt = targets[min(m.leg, len(targets) - 1)]
    if w.camera_sees(tgt) is not None:
        seen_t = t
    if w.armed and w.z_up > 0.3:
        min_wall = min(min_wall, w.wall_clear())
    max_speed = max(max_speed, math.hypot(w.vx, w.vy))
    if t >= next_frame:
        next_frame = t + 0.1
        frames.append([round(t, 2), round(w.x, 3), round(w.y, 3), round(w.z_up, 3), round(w.yaw, 3), m.state,
                       1 if t - seen_t < 0.3 else 0, 1 if w.armed else 0, min(m.leg, len(targets) - 1)])
    w.step(dt); t += dt; k += 1

frames.append([round(t + 1, 2), round(w.x, 3), round(w.y, 3), round(w.z_up, 3), round(w.yaw, 3), m.state, 0, 0, len(targets) - 1])


def marker_png(mid):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
    img = cv2.copyMakeBorder(cv2.aruco.generateImageMarker(d, mid, 300), 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255)   # white margin as printed
    return "data:image/png;base64," + base64.b64encode(cv2.imencode(".png", img)[1].tobytes()).decode()


ch = cfg.camera
hfov = math.radians(ch.hfov_deg); vfov = 2 * math.atan(math.tan(hfov / 2) * ch.height / ch.width)
data = {
    "room": {"L": w.L, "W": w.W, "H": 6.0},
    "markers": [{"id": i, "x": pos[i][0], "y": pos[i][1], "png": marker_png(i)} for i in (101, 102)],
    "marker_size": float(ch.marker_size_m), "targets": targets,
    "cam": {"hfov": hfov, "vfov": vfov, "fwd": float(ch.offset_forward_m), "pix_h": 0.31, "cam_down": float(ch.offset_down_m)},
    "cfg": {"height": cfg.mission.flight_height_m, "speed": cfg.mission.search_speed_mps, "clear": cfg.mission.min_clearance_m,
            "margin": cfg.mission.wall_margin_m, "cap": cap, "land_tol": 0.25, "dt": dt},
    "frames": frames, "events": events, "plans": plans, "flights": flights,
    "summary": {"t": round(t, 1), "min_wall": round(min_wall, 2), "max_speed": round(max_speed, 2), "state": m.state},
}
html = (HERE / "mission_viz.html").read_text().replace("/*__DATA__*/null", json.dumps(data))
html = html.replace("__MODEL_B64__", base64.b64encode(MODEL.read_bytes()).decode() if MODEL.exists() else "")
out = Path(a.out); out.parent.mkdir(parents=True, exist_ok=True); out.write_text(html)
for f in flights:
    print(f"flight {f['n']}: {f['from'] or 'off-marker'} -> {f['to']}  {f['t1'] - f['t0']:5.0f} s  landing error {f['err_cm']:6.1f} cm  {'FAILSAFE (marker not found)' if f['failsafe'] else 'landed on the marker'}")
print(f"total {t:.0f} s simulated | closest wall {min_wall:.2f} m | top speed {max_speed:.2f} m/s\nwrote {out}")
