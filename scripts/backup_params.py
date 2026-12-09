#!/usr/bin/env python3
"""Dump every parameter from the flight controller to a .param file (Mission Planner / QGC compatible)."""
import sys, time, datetime
from pymavlink import mavutil

dev = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM1'
out = sys.argv[2] if len(sys.argv) > 2 else f"profile/backups/{datetime.datetime.now():%Y%m%d-%H%M%S}.param"
m = mavutil.mavlink_connection(dev, baud=115200)
m.wait_heartbeat(timeout=10)
m.mav.param_request_list_send(m.target_system, m.target_component)
params, total, last = {}, None, time.time()
while time.time() - last < 5:
    r = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
    if not r: continue
    last = time.time()
    total = r.param_count
    params[r.param_id] = r.param_value
    if len(params) >= total: break
missing = total - len(params) if total else None
with open(out, 'w') as f:
    for k in sorted(params): f.write(f"{k},{params[k]:.9g}\n")
print(f"saved {len(params)}/{total} params -> {out}" + (f"  (MISSING {missing})" if missing else ""))
