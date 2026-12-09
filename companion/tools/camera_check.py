#!/usr/bin/env python3
"""Bench tool: open the D415 colour camera, measure fps, detect markers, and (with a marker lying flat) estimate the camera pitch.
Read-only: never talks to the autopilot.   Usage: python tools/camera_check.py [--device 4] [--secs 10] [--save out.jpg]"""
import argparse, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import cv2, numpy as np
from x500c.camera import V4L2Camera
from x500c.aruco import MarkerDetector
from x500c import config

ap = argparse.ArgumentParser()
ap.add_argument("--device", type=int); ap.add_argument("--secs", type=float, default=10); ap.add_argument("--save"); ap.add_argument("--config"); ap.add_argument("--orient", action="store_true", help="find image_rotation_deg: push the drone FORWARD ~30 cm over a textured surface")
a = ap.parse_args()
cfg = config.load(a.config); c = cfg.camera
cam = V4L2Camera(a.device if a.device is not None else c.device, c.width, c.height, c.fps)
det = MarkerDetector(cam.width, cam.height, c.hfov_deg, c.marker_size_m, c.pitch_down_deg, (c.offset_forward_m, c.offset_right_m, c.offset_down_m), c.dictionary, image_rotation_deg=c.image_rotation_deg)
print(f"camera {cam.width}x{cam.height}")
if a.orient:
    from x500c.geom import rotation_from_shift
    print("ORIENTATION TEST: in 3 s start sliding the drone straight FORWARD (nose first) about 30 cm over the floor/table, level, slowly. Recording 8 s ...")
    time.sleep(3)
    prev, n0, tot, t0 = None, -1, np.zeros(2), time.time()
    win = None
    while time.time() - t0 < 8:
        r = cam.latest(n0)
        if r is None: time.sleep(0.005); continue
        f, t, n0 = r
        g = cv2.resize(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), (320, 180)).astype(np.float32)
        if win is None: win = cv2.createHanningWindow((320, 180), cv2.CV_32F)
        if prev is not None:
            (dx, dy), resp = cv2.phaseCorrelate(prev, g, win)
            if resp > 0.1 and abs(dx) < 60 and abs(dy) < 60: tot += (dx, dy)
        prev = g
    print(f"total scene shift (px at 320x180): dx={tot[0]:.0f} dy={tot[1]:.0f}")
    if np.hypot(*tot) < 15: print("not enough motion seen - slide the drone further/more slowly over a textured surface and retry"); cam.stop(); sys.exit(1)
    rot = rotation_from_shift(*tot)
    print(f"==> set  image_rotation_deg = {rot}  in config.toml  ([camera] section)")
    cam.stop(); sys.exit(0)
t0, n, last, dts = time.time(), -1, None, []
seen = {}
while time.time() - t0 < a.secs:
    r = cam.latest(n)
    if r is None:
        time.sleep(0.005); continue
    f, t, n = r; last = f
    g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
    ts = time.perf_counter(); obs = det.detect(g, t); dts.append(time.perf_counter() - ts)
    for o in obs:
        seen[o.id] = o
        print(f"id {o.id:4d} range {o.range_m:5.2f} m  side {o.size_px:5.1f}px  body(fwd,right,down)=({o.body[0]:.2f},{o.body[1]:.2f},{o.body[2]:.2f})  "
              f"err {o.err_px:.2f}px  camera-pitch-if-level {det.camera_pitch_from_marker(o):5.1f} deg")
print(f"frames delivered ~{cam.fps_est:.1f} fps; detection {1000*np.mean(dts):.1f} ms/frame (max {1000*np.max(dts):.1f}); markers seen: {sorted(seen)}")
if a.save and last is not None:
    cv2.imwrite(a.save, last); print("saved", a.save)
cam.stop()
