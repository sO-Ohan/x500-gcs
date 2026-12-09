#!/usr/bin/env python3
"""READ-ONLY: print what the autopilot says (mode, armed, RC channels, rangefinder, flow). Sends nothing but a heartbeat.
Usage: python tools/fc_listen.py [--secs 10] [--device ...]"""
import argparse, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from x500c import config
from x500c.fc import FlightController
ap = argparse.ArgumentParser(); ap.add_argument("--secs", type=float, default=10); ap.add_argument("--device"); ap.add_argument("--config")
a = ap.parse_args(); c = config.load(a.config)
fc = FlightController(a.device or c.fc.device, c.fc.baud, commands_enabled=False)    # lock ON: cannot command the vehicle
fc.start(); print("autopilot found:", fc.target)
t0 = time.time()
while time.time() - t0 < a.secs:
    time.sleep(1.0)
    s = fc.snapshot()
    print(f"mode={s.mode} armed={s.armed} CH5-9={[s.rc.get(i) for i in range(5, 10)]} rng={s.rng_m} flowq={s.flow_quality} "
          f"ekf=0x{s.ekf_flags:x} landed={s.landed_state} batt={s.batt_v:.2f}V att(r,p,y)=({s.roll:.2f},{s.pitch:.2f},{s.yaw:.2f}) pos=({s.x:.2f},{s.y:.2f},{s.z:.2f})")
