"""SITL check of gcs/nudge.py (SIMULATOR ONLY - refuses anything but tcp:127.0.0.1).

  ~/sitl/ardupilot/build/sitl/bin/arducopter --model quad -I0 --home 23.8103,90.4125,15,0 \
      --defaults ~/sitl/ardupilot/Tools/autotest/default_params/copter.parm      (in a scratch dir)
  cd backend && .venv/bin/python -m tests.sitl_nudge

Takes off to 3 m in the simulator, holds, nudges 10 cm in each direction and checks the drone really moved that much,
walks right until the fence limit refuses, flies home, and checks a pilot mode change releases the nudger.
"""
import math
import sys
import time

from pymavlink import mavutil

from gcs.link import Link
from gcs.nudge import Nudger, NudgeError

DEV = sys.argv[1] if len(sys.argv) > 1 else "tcp:127.0.0.1:5760"
assert DEV.startswith("tcp:127.0.0.1"), "simulator only"
L = Link(); L.connect(DEV)
t0 = time.time()
while not (L.connected and L.param_count and len(L.params) >= L.param_count):
    assert time.time() - t0 < 120, "no SITL / params"
    time.sleep(0.5)
print("SITL connected,", len(L.params), "params")

import json, pathlib
PROFILE = json.loads((pathlib.Path(__file__).resolve().parents[2] / "profile" / "x500_v3115_6s.json").read_text())
STAGE = {x["name"]: x["value"] for x in next(st for st in PROFILE["stages"] if st["id"] == "H")["params"]}   # the real stage H
for k, v in STAGE.items():
    ok, now = L.set_param(k, v); assert ok, k
N = Nudger(L)
FAILS = []


def check(name, cond, info=""):
    print(("PASS " if cond else "FAIL ") + name, info); cond or FAILS.append(name)


def lp():
    m = L.msgs["LOCAL_POSITION_NED"]; return m.x, m.y, m.z


def settle(sec=6):
    time.sleep(sec)


def body_delta(a, b):
    yaw = N.yaw if N.yaw is not None else L.msgs["ATTITUDE"].yaw; dn, de = b[0] - a[0], b[1] - a[1]
    return dn * math.cos(yaw) + de * math.sin(yaw), -dn * math.sin(yaw) + de * math.cos(yaw), -(b[2] - a[2])   # forward, right, up


# refuses on the ground (not armed)
try:
    N.hold(allow_gps=True); check("refuse when disarmed", False)
except NudgeError as e:
    check("refuse when disarmed", True, f"({e})")

# take off in the simulator
t0 = time.time()
while L.msgs.get("GPS_RAW_INT") is None or L.msgs["GPS_RAW_INT"].fix_type < 3 or "HOME_POSITION" not in L.msgs:
    assert time.time() - t0 < 90, "no GPS/home in SITL"; time.sleep(1)
time.sleep(5)
L.set_mode("GUIDED"); time.sleep(1)
for _ in range(20):
    if L.arm(True) == 0: break
    time.sleep(2)
L.send_command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 3)
t0 = time.time()
while -L.msgs["LOCAL_POSITION_NED"].z < 2.8:
    assert time.time() - t0 < 40, "takeoff failed"; time.sleep(0.5)
settle(4)
print("airborne at", round(-lp()[2], 2), "m")

try:
    N.hold(allow_gps=False); check("refuse without RTK (SITL GPS is 3D)", N._best_fix()[0] >= 5)
except NudgeError as e:
    check("refuse without RTK (SITL GPS is 3D)", True, f"({e})")
N.hold(allow_gps=True); settle(3)
pts = []
for _ in range(20):
    pts.append(lp()); time.sleep(0.5)
noise = max(math.dist(pts[0][:2], p[:2]) for p in pts)
print(f"hover wander over 10 s (no command): {noise * 100:.1f} cm")
yaw0 = L.msgs["ATTITUDE"].yaw
for axis, sign in (("right", 1), ("right", -1), ("forward", 1), ("forward", -1), ("up", 1), ("up", -1)):
    a = lp(); N.move(**{axis: 0.1 * sign}); settle(5); b = lp()
    f, r, u = body_delta(a, b); got = {"right": r, "forward": f, "up": u}[axis]
    off = [v for k, v in (("right", r), ("forward", f), ("up", u)) if k != axis]
    check(f"nudge {axis} {sign * 10:+d} cm", abs(got - 0.1 * sign) < 0.04 and max(map(abs, off)) < 0.04, f"moved {got * 100:+.1f} cm, cross-axis {max(map(abs, off)) * 100:.1f} cm")

try:
    N.move(right=1.5); check("refuse 1.5 m step", False)
except NudgeError as e:
    check("refuse 1.5 m step", True, f"({e})")
refused = None
for i in range(8):
    try:
        N.move(right=1.0); settle(3)
    except NudgeError as e:
        refused = str(e); break
st = N.state()
check("fence limit refuses at radius-1 m", refused is not None and st["target"]["dist"] <= 4.0 + 1e-6, f"target {st['target']['dist']:.2f} m · {refused}")
settle(4)
check("heading held during nudges", abs(math.remainder(L.msgs["ATTITUDE"].yaw - yaw0, 2 * math.pi)) < math.radians(3), f"{math.degrees(L.msgs['ATTITUDE'].yaw - yaw0):+.1f} deg")
check("drone stayed inside 4.2 m", st["pos"]["dist"] < 4.2, f"{N.state()['pos']['dist']:.2f} m")
N.home(); settle(8)
check("home returns over take-off point", N.state()["pos"]["dist"] < 0.3, f"{N.state()['pos']['dist']:.2f} m")

L.set_mode("LOITER"); time.sleep(1.5)        # pilot flips a switch
try:
    N.move(right=0.1); check("pilot mode change releases", False)
except NudgeError as e:
    check("pilot mode change releases", not N.active, f"({e})")

# autopilot fence (not the nudger). (1) a GUIDED target outside the fence must be rejected by ArduPilot itself
L.set_mode("GUIDED"); time.sleep(1.5)
h = L.msgs["HOME_POSITION"]; z = lp()[2]
with L.lock:
    L.m.mav.set_position_target_local_ned_send(0, L.sysid, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0x0DF8, h.x + 7.0, h.y, z, 0, 0, 0, 0, 0, 0, 0, 0)
time.sleep(8)
out = math.hypot(lp()[0] - h.x, lp()[1] - h.y)
check("autopilot rejects a target outside the fence", out < 0.5, f"stayed {out:.2f} m from home")
# (2) push north at 1.5 m/s for 15 s with velocity commands: must stop at the edge (avoidance) or breach -> RTL, never fly away
t0 = time.time(); far = 0; mode = 4
while time.time() - t0 < 15:
    with L.lock:
        L.m.mav.set_position_target_local_ned_send(0, L.sysid, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, 0x0DC7, 0, 0, 0, 1.5, 0, 0, 0, 0, 0, 0, 0)
    far = max(far, math.hypot(lp()[0] - h.x, lp()[1] - h.y)); mode = L.msgs["HEARTBEAT"].custom_mode
    if mode != 4: break
    time.sleep(0.2)
check("velocity push stays inside ~5.5 m", far < 5.5, f"max {far:.2f} m from home, mode now {mode} (4 Guided, 6 RTL)")
if mode == 6:
    t0 = time.time()
    while L.snapshot()["vehicle"]["armed"] and time.time() - t0 < 60:
        time.sleep(1)
    d = math.hypot(lp()[0] - h.x, lp()[1] - h.y)
    check("RTL landed near take-off point", d < 1.0, f"{d:.2f} m")

L.set_mode("LAND")
t0 = time.time()
while L.snapshot()["vehicle"]["armed"] and time.time() - t0 < 60:
    time.sleep(1)
print("landed/disarmed:", not L.snapshot()["vehicle"]["armed"])
print("RESULT:", "ALL PASS" if not FAILS else f"FAILED {FAILS}")
sys.exit(1 if FAILS else 0)
