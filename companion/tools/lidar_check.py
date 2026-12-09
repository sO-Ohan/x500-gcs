#!/usr/bin/env python3
"""Bench tool: spin the RPLIDAR, print what it sees around the drone (read-only, never talks to the autopilot).
Use it to find the lidar's yaw offset (point at a wall in front) and to spot parts of the drone it sees (set lidar.mask_deg).
Usage: python tools/lidar_check.py [--port /dev/ttyUSB0] [--secs 8]"""
import argparse, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import numpy as np
from x500c.lidar import RPLidar, N_SECTORS, SECTOR_DEG
from x500c import config

ap = argparse.ArgumentParser(); ap.add_argument("--port"); ap.add_argument("--secs", type=float, default=8); ap.add_argument("--config")
a = ap.parse_args(); c = config.load(a.config).lidar
lid = RPLidar(a.port or c.port, c.baud, c.motor_pwm, scan_mode=getattr(c, 'scan_mode', 'standard'), yaw_offset_deg=c.yaw_offset_deg, clockwise=c.clockwise,
              min_valid=c.min_valid_m, max_valid=c.max_valid_m, mask_deg=c.mask_deg)
try:
    lid.start()
    t0 = time.time(); last = None
    while time.time() - t0 < a.secs:
        time.sleep(0.5)
    sc = lid.latest()
    print(f"revolutions: {lid.rev_count} in {a.secs:.0f} s -> {lid.rev_count / a.secs:.1f} Hz; error: {lid.error or 'none'}")
    if sc is None:
        print("NO SCAN received"); sys.exit(1)
    print(f"points in last revolution: {sc.n_points}; sectors with data: {int(np.isfinite(sc.dist_m).sum())}/{N_SECTORS}")
    names = {0: "front", 45: "front-right", 90: "right", 135: "back-right", 180: "back", 225: "back-left", 270: "left", 315: "front-left"}
    for deg, nm in names.items():
        v = sc.min_in(deg, 20)
        print(f"  {nm:11s} ({deg:3d} deg): " + ("--" if np.isnan(v) else f"{v:5.2f} m"))
    print("closest of all:", f"{np.nanmin(sc.dist_m):.2f} m at {int(np.nanargmin(sc.dist_m)) * SECTOR_DEG:.0f} deg" if np.isfinite(sc.dist_m).any() else "none")
finally:
    lid.stop()
