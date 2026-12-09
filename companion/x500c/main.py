"""Runtime: real FC + lidar + camera -> Mission -> (lidar bubble, smoothing) -> autopilot.

    python -m x500c.main              DRY RUN  : listens, runs sensors, shows what it would do. Sends nothing that moves the drone.
    python -m x500c.main --fly        FLIGHT   : only if config [safety] flight_enabled = true as well.
"""
from __future__ import annotations
import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from . import config as cfgmod
from .aruco import MarkerDetector, body_to_ned
from .camera import V4L2Camera
from . import actuate
from .fc import FlightController
from .lidar import RPLidar
from .mission import Inputs, Mission, Seen
from .safety import Slew, Supervisor

HZ = 20.0


def resolve_fly(fly_flag: bool, cfg) -> bool:
    """Flying needs BOTH the --fly flag and [safety] flight_enabled = true. Anything else is a dry run."""
    return bool(fly_flag and cfg.safety.flight_enabled)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--config"); ap.add_argument("--fly", action="store_true", help="really allow commands (also needs flight_enabled=true)")
    ap.add_argument("--no-camera", action="store_true", help="diagnostics: do not open the camera (power testing)")
    ap.add_argument("--no-lidar", action="store_true", help="diagnostics: do not start the lidar (power testing)")
    ap.add_argument("--view-port", type=int, default=8767); ap.add_argument("--no-view", action="store_true", help="do not serve the read-only camera/lidar page")
    ap.add_argument("--fc"); ap.add_argument("--secs", type=float, default=0, help="stop after N seconds (0 = run until Ctrl-C)")
    a = ap.parse_args(argv)
    cfg = cfgmod.load(a.config)
    fly = resolve_fly(a.fly, cfg)
    if a.fly and not cfg.safety.flight_enabled:
        print("REFUSED: --fly given but config [safety] flight_enabled is false. Staying in DRY RUN.")
    print("=" * 70)
    print("FLIGHT ENABLED: the Pi may arm/take off/move the drone when CH6 triggers it." if fly else
          "DRY RUN: the Pi will NOT arm, take off, change mode or send any velocity. Safe to run with the battery connected.")
    print("=" * 70)

    fc = FlightController(a.fc or cfg.fc.device, cfg.fc.baud, commands_enabled=fly, guided_id=cfg.fc.guided_mode_id, land_id=cfg.fc.land_mode_id)
    fc.start(); fc.require_alive()
    print("autopilot link up, sysid/comp", fc.target)
    try:
        print("flight-mode table FLTMODE1-6:", fc.load_mode_table(), "mode channel", fc.mode_ch)
    except Exception as e:
        print("could not read the mode table:", e)

    lc = cfg.lidar
    class NoLidar:
        rev_count = 0
        def latest(self): return None
        def stop(self): pass
    class NoCam:
        width, height, fps_est = cfg.camera.width, cfg.camera.height, 0.0
        def latest(self, n=-1): return None
        def stop(self): pass
    if a.no_lidar:
        lidar = NoLidar(); print("lidar: DISABLED (--no-lidar)")
    else:
        lidar = RPLidar(lc.port, lc.baud, lc.motor_pwm, scan_mode=getattr(lc, 'scan_mode', 'standard'), yaw_offset_deg=lc.yaw_offset_deg, clockwise=lc.clockwise,
                        min_valid=lc.min_valid_m, max_valid=lc.max_valid_m, mask_deg=lc.mask_deg)
        lidar.start(); print("lidar spinning")
        time.sleep(3.0)                # stagger start-up: the lidar motor and the camera each draw a surge from the Pi's 5 V
    cv2.setNumThreads(2)
    cc = cfg.camera
    cam = NoCam() if a.no_camera else V4L2Camera(cc.device, cc.width, cc.height, cc.fps)
    det = MarkerDetector(cam.width, cam.height, cc.hfov_deg, cc.marker_size_m, cc.pitch_down_deg,
                         (cc.offset_forward_m, cc.offset_right_m, cc.offset_down_m), cc.dictionary, image_rotation_deg=cc.image_rotation_deg)
    print("camera: DISABLED (--no-camera)" if a.no_camera else f"camera {cam.width}x{cam.height}")

    lv = None
    if not a.no_view:
        try:
            from .liveview import LiveView
            lv = LiveView(cfg, cam, lidar, port=a.view_port); print(f"live view (read-only): http://<pi-ip>:{a.view_port}/")
        except Exception as e:
            print("live view not started:", e)
    mission = Mission(cfg)
    sup = Supervisor(cfg.mission.min_clearance_m)
    slew = Slew(cfg.smooth.max_accel_mps2)
    logdir = Path(__file__).resolve().parent.parent / cfg.logging.dir; logdir.mkdir(exist_ok=True)
    logf = open(logdir / time.strftime("run-%Y%m%d-%H%M%S.jsonl"), "w")

    stop = {"v": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(v=True)); signal.signal(signal.SIGTERM, lambda *_: stop.update(v=True))

    rest = None                       # rangefinder reading while sitting on the pad
    last_n, t_status, t_obs, t_log, nlog = -1, 0.0, 0.0, 0.0, 0
    seen_ids = {}; t_start = time.monotonic(); n_said = 0; det_ms = 0.0
    speed_cap = cfg.smooth.speed_limit_mps

    while not stop["v"] and not (a.secs and time.monotonic() - t_start > a.secs):
        t0 = time.monotonic()
        fc.alive()                     # heartbeat to the flight controller's watchdog only while this loop is running
        s = fc.snapshot()
        scan = lidar.latest()
        scan_age = (t0 - scan.t) if scan else 99.0
        rng = fc.tilt_corrected_range(s)
        rng_age = t0 - s.rng_t if s.rng_t else 99.0
        on_ground = (s.landed_state == 1) or (not s.armed) or (rng is not None and rest is not None and rng - rest < 0.12)
        if rng is not None and (not s.armed) and rng < 1.0:
            rest = rng if rest is None else 0.9 * rest + 0.1 * rng          # learn the pad height while on the ground
        h = None if (rng is None or rest is None) else rng - rest

        # camera -> marker sightings in the EKF local frame (pose taken at the moment the picture was taken)
        seen: list[Seen] = []
        r = cam.latest(last_n)
        if r is not None:
            frame, tcap, last_n = r
            tcap -= cc.latency_s
            pose = fc.state_at(tcap) or (s.roll, s.pitch, s.yaw, s.x, s.y, s.z)
            g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            ts = time.perf_counter()
            lv_d = []
            for o in det.detect(g, tcap, pose[0], pose[1]):
                lv_d.append({"id": o.id, "corners": o.corners.tolist(), "range": round(o.range_m, 2), "fwd": round(float(o.body[0]), 2), "right": round(float(o.body[1]), 2)})
                p = body_to_ned(o.body, *pose)
                seen.append(Seen(o.id, t0, float(p[0]), float(p[1]), o.range_m))
                seen_ids[o.id] = (round(o.range_m, 2), round(float(o.body[0]), 2), round(float(o.body[1]), 2))
            det_ms = 0.8 * det_ms + 0.2 * (time.perf_counter() - ts) * 1000
            if lv: lv.dets = lv_d

        flags = s.ekf_flags
        ekf_ok = bool(flags & 0x2) and bool(flags & (0x8 | 0x10)) and (s.flow_quality < 0 or s.flow_quality >= 15 or not s.armed)
        rc6, rc7 = s.rc.get(6, 0), s.rc.get(7, 0)
        inp = Inputs(now=t0, armed=s.armed, mode=s.mode, rc6=rc6, rc7=rc7, rc_age=(t0 - s.rc_t) if s.rc_t else 99.0, yaw=s.yaw, n=s.x, e=s.y,
                     h=h, h_age=rng_age, scan=scan, scan_age=scan_age, seen=seen, batt_v=s.batt_v if s.batt_v > 1 else 99.0, ekf_ok=ekf_ok, on_ground=on_ground,
                     manual_mode=fc.pilot_mode_id(s.rc), speed=math.hypot(s.vx, s.vy))
        out = mission.step(inp)
        if lv: lv.mission = mission.state
        if sup.holding: mission.last_prog = (t0, s.x, s.y)       # waiting for an obstacle to move away is not 'no progress'

        # ---- act (every vehicle command goes through the lock inside FlightController) -----------
        note = actuate.apply(out, fc, sup, slew, s, scan, t0, speed_cap)

        for line in mission.log[n_said:]:
            print(f"[{t0 - t_start:7.1f}s] MISSION: {line}")
            try: fc.statustext(line)
            except Exception: pass
        n_said = len(mission.log)
        if note.startswith("BLOCKED") and t0 - t_obs > 2.0:
            t_obs = t0; print(f"[{t0 - t_start:7.1f}s] {note}")
        if scan is not None and t0 - fc.last_obstacle_tx > 0.2 and cfg.fc.send_obstacle_distance:
            fc.last_obstacle_tx = t0; fc.send_obstacle_distance(scan.sector_cm())
        if t0 - t_status > 2.0:
            t_status = t0
            close = float(np.nanmin(scan.dist_m)) if scan is not None and np.isfinite(scan.dist_m).any() else float("nan")
            print(f"[{t0 - t_start:7.1f}s] {mission.state:8s} mode={s.mode or '?':9s} armed={int(s.armed)} CH6={rc6} CH7={rc7}(3-pos: low off / mid AUTO / high MANUAL) "
                  f"h={'--' if h is None else f'{h:.2f}'} closest={close:.2f} m lidar={lidar.rev_count} cam={cam.fps_est:.0f}fps det={det_ms:.0f}ms seen={seen_ids}")
        if t0 - t_log > 0.1:
            t_log = t0
            logf.write(json.dumps({"t": round(t0 - t_start, 2), "st": mission.state, "mode": s.mode, "armed": s.armed, "rc6": rc6, "rc7": rc7, "h": h,
                                   "n": s.x, "e": s.y, "yaw": s.yaw, "cmd": note, "seen": [(o.id, round(o.range_m, 2)) for o in seen]}) + "\n")
        time.sleep(max(0.0, 1.0 / HZ - (time.monotonic() - t0)))

    print("stopping")
    lidar.stop(); cam.stop(); fc.stop(); logf.close()


if __name__ == "__main__":
    main()
