#!/usr/bin/env python3
"""End-to-end test against a REAL ArduCopter 4.7.1 simulator (SITL) - never against hardware.
Runs the real FlightController + Mission + Supervisor + actuate path; only lidar/camera/rangefinder-room come from x500c.sim.
  python tools/sitl_run.py --binary ~/sitl/ardupilot/build/sitl/bin/arducopter
The simulated PILOT arms, flips CH6 low then high (autonomous trigger) and may flip CH7 (take-over) with --takeover-at SECONDS."""
import argparse, math, os, subprocess, sys, time, socket
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from pymavlink import mavutil
from x500c import config, actuate
from x500c.fc import FlightController
from x500c.mission import Mission, Inputs, Seen
from x500c.safety import Supervisor, Slew
from x500c.sim import World

ap = argparse.ArgumentParser()
ap.add_argument("--binary", required=True); ap.add_argument("--defaults"); ap.add_argument("--takeover-at", type=float, default=0)
ap.add_argument("--marker", default="8.0,0.5"); ap.add_argument("--start", default="1.0,0.0"); ap.add_argument("--max-s", type=float, default=600)
ap.add_argument("--legs", type=int, default=1)
ap.add_argument("--pi-dies-at", type=float, default=0, help="seconds after the trigger: the Pi 'crashes' (stops heartbeat and commands) while flying; the FC watchdog must take over")
ap.add_argument("--aux", type=int, default=71, help="RC7_OPTION to simulate (71 FlowHold needs a flow sensor, which the simulator lacks: use 70 AltHold there)")
a = ap.parse_args()
cfg = config.load()
mx, my = map(float, a.marker.split(",")); sx, sy = map(float, a.start.split(","))

work = Path("/tmp/x500_sitl"); work.mkdir(exist_ok=True)
extra = work / "extra.parm"
extra.write_text("\n".join(["SERIAL1_PROTOCOL 2", "SERIAL2_PROTOCOL 2", "DISARM_DELAY 60", "FLTMODE1 0", "FLTMODE2 0", "FLTMODE3 0", "FLTMODE4 2", "FLTMODE5 5", "FLTMODE6 22", "FLTMODE_CH 6", f"RC7_OPTION {a.aux}", "GUID_TIMEOUT 1", "RNGFND1_TYPE 100", "RNGFND1_ORIENT 25", "RNGFND1_MAX 12",
                             "RNGFND1_MIN 0.01", "FS_THR_ENABLE 0", "FS_GCS_ENABLE 0", "ARMING_SKIPCHK 0", "SIM_GPS1_ENABLE 1", "BRD_SAFETYENABLE 0", "SCR_ENABLE 1", "SCR_HEAP_SIZE 200000", ""]))
(work / "scripts").mkdir(exist_ok=True)
(work / "scripts" / "x500_pi_watchdog.lua").write_text((Path(__file__).resolve().parent.parent / "fc_scripts" / "x500_pi_watchdog.lua").read_text())
repo = Path(a.binary).resolve().parents[3]
defaults = a.defaults or str(repo / "Tools/autotest/default_params/copter.parm")
cmd = [a.binary, "-w", "--model", "+", "--speedup", "1", "--defaults", f"{defaults},{extra}", "--home", "-35.363261,149.165230,584,0", "-I0"]
print("starting SITL:", " ".join(cmd))
sitl = subprocess.Popen(cmd, cwd=work, stdout=open(work / "sitl.log", "w"), stderr=subprocess.STDOUT)
try:
    pilot = None
    for _ in range(60):
        try:
            pilot = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)   # the simulator waits for this first client
            break
        except OSError:
            time.sleep(1)
    pilot.wait_heartbeat(timeout=60)
    print("pilot link up")
    fc = FlightController("tcp:127.0.0.1:5763", 115200, commands_enabled=True, guided_id=4, land_id=9)   # SITL ONLY
    fc.start(); print("companion link up")

    rc = {1: 1500, 2: 1500, 3: 1000, 4: 1500, 5: 1000, 6: 1000, 7: 1000, 8: 1000}   # CH6 = ordinary mode switch (Stabilize); CH7 3-pos: 1000 off / 1500 AUTONOMOUS / 2000 manual
    def send_rc():
        pilot.mav.rc_channels_override_send(pilot.target_system, pilot.target_component, *[rc.get(i, 0) for i in range(1, 9)])
    def pump(sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            send_rc(); time.sleep(0.1)

    print("waiting for EKF / GPS ...")
    pump(2)
    t0 = time.time()
    while time.time() - t0 < 150 and not (fc.snapshot().ekf_flags & 0x18):      # horizontal position (relative or absolute)
        pump(1)
    print("EKF position ready, flags 0x%x after %.0f s" % (fc.snapshot().ekf_flags, time.time() - t0))
    t0 = time.time()
    while time.time() - t0 < 120:
        pilot.mav.command_long_send(pilot.target_system, pilot.target_component, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        pump(2)
        if fc.snapshot().armed: break
    s = fc.snapshot()
    if not s.armed:
        print("autopilot says:", [t[2] for t in list(s.texts)[-8:]])
    assert s.armed, "SITL would not arm (EKF/GPS not ready?) - see /tmp/x500_sitl/sitl.log"
    print("armed (by the simulated pilot) mode", s.mode)

    world = World(L=10.0, W=6.0, markers={102: (mx, my)}, seed=1)
    mission = Mission(cfg); sup = Supervisor(cfg.mission.min_clearance_m); slew = Slew(cfg.smooth.max_accel_mps2)
    t_start = time.monotonic(); n_said = 0; legs_done = 0; trigger_t = None; min_wall = 99.0; max_speed = 0.0
    rest = None; last_state = ""
    while time.monotonic() - t_start < a.max_s:
        t0 = time.monotonic(); el = t0 - t_start
        s = fc.snapshot()
        # simulated pilot switches: CH6 low for 3 s then HIGH; optional CH7 take-over
        rc[7] = 1000 if el < 3 else 1500
        if a.takeover_at and el > a.takeover_at: rc[7] = 2000
        send_rc()
        if a.pi_dies_at and el > a.pi_dies_at and s.mode == "GUIDED" and s.armed and (-s.z) > 0.8:
            alt0 = -s.z; t_die = time.monotonic(); modes = []; texts = []; alts = []
            print(f"[{el:6.1f}s] *** Pi crashes now: heartbeat and commands stop (flying in {s.mode} at {alt0:.2f} m) ***", flush=True)
            fc._gate = True; fc._alive_t = 0.0      # the Pi's main loop 'freezes': heartbeat stops, no more commands (the link itself keeps listening)
            rc[3] = 1500                              # the pilot keeps the throttle stick in the MIDDLE (mid = hold height in AltHold/FlowHold)
            t_die = time.monotonic(); seen_texts = set()
            while time.monotonic() - t_die < 9:
                send_rc(); time.sleep(0.1)
                ss = fc.snapshot(); tt = round(time.monotonic() - t_die, 1)
                if not modes or modes[-1][1] != ss.mode: modes.append((tt, ss.mode))
                alts.append(-ss.z)
                for t in list(ss.texts):
                    if "PIWD" in t[2] and t[2] not in seen_texts: seen_texts.add(t[2]); texts.append((tt, t[2]))
            changed = [x for x in modes if x[1] != "GUIDED"]
            print("mode history after the crash:", modes[:1], "...", modes[-1:], "| first non-GUIDED:", changed[:1])
            print("watchdog messages:", texts)
            print(f"altitude: before {alt0:.2f} m, min {min(alts, default=0):.2f}, last {alts[-1] if alts else 0:.2f} m")
            ok = bool(changed) and changed[0][0] < 4.0 and changed[0][1] in ("FLOWHOLD", "ALT_HOLD", "STABILIZE") and bool(texts) and bool(alts) and min(alts) > alt0 - 0.6
            print("PASS" if ok else "FAIL"); sys.exit(0 if ok else 1)
        # sensors
        world.x, world.y, world.yaw, world.z_up = s.x + sx, s.y + sy, s.yaw, max(0.0, -s.z)
        min_wall = min(min_wall, world.wall_clear()) if s.armed and world.z_up > 0.3 else min_wall
        max_speed = max(max_speed, math.hypot(s.vx, s.vy))
        scan = world.lidar(); scan.t = t0
        seen = [Seen(mid, t0, n - sx, e - sy, rr) for mid, n, e, rr in world.seen(t0)]
        rng = fc.tilt_corrected_range(s)
        if rng is not None and not s.armed: rest = rng
        h = (rng - (rest or 0.0)) if rng is not None and rest is not None else -s.z
        inp = Inputs(now=t0, armed=s.armed, mode=s.mode, rc6=s.rc.get(6, rc[6]) if s.rc else rc[6], rc7=s.rc.get(7, rc[7]) if s.rc else rc[7], manual_mode=0,
                     rc_age=(t0 - s.rc_t) if s.rc_t else 0.0, yaw=s.yaw, n=s.x, e=s.y, h=h, h_age=0.0, scan=scan, scan_age=0.0, seen=seen,
                     batt_v=23.0, ekf_ok=True, on_ground=(s.landed_state == 1) or world.z_up < 0.12)
        out = mission.step(inp)
        if int(el * 2) != getattr(sys.modules[__name__], '_lastdbg', -1) and int(el) % 2 == 0:
            _lastdbg = int(el * 2); sys.modules[__name__]._lastdbg = _lastdbg
            print(f"[{el:5.1f}s] dbg state={mission.state} mode={s.mode} armed={s.armed} rc6/7={inp.rc6}/{inp.rc7} age={inp.rc_age:.1f} h={h:.2f} landed={s.landed_state} texts={[t[2] for t in list(s.texts)[-2:]]}", flush=True)
        note = actuate.apply(out, fc, sup, slew, s, scan, t0, cfg.smooth.speed_limit_mps)
        for line in mission.log[n_said:]:
            print(f"[{el:6.1f}s] MISSION: {line}  (alt {world.z_up:.2f} m, room pos {world.x:.2f},{world.y:.2f}, mode {s.mode})")
        n_said = len(mission.log)
        if mission.state in ("LEG_WAIT", "DONE") and mission.leg >= a.legs:
            break
        if mission.state == "LEG_WAIT" and mission.leg < a.legs:        # pilot re-arms and flips CH6 low -> high for the next leg
            rc[7] = 1000; pump(3)
            for _ in range(20):
                pilot.mav.command_long_send(pilot.target_system, pilot.target_component, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
                pump(1)
                if fc.snapshot().armed: break
            rc[7] = 1500
        if mission.state == "MANUAL" and a.takeover_at: break
        time.sleep(max(0.0, 0.05 - (time.monotonic() - t0)))
    s = fc.snapshot()
    time.sleep(3)
    s = fc.snapshot()
    err = math.hypot(world.x - mx, world.y - my)
    print(f"RESULT state={mission.state} leg={mission.leg} armed={s.armed} mode={s.mode} landing error vs marker = {err*100:.0f} cm, "
          f"min wall clearance in flight {min_wall:.2f} m, max horizontal speed {max_speed:.2f} m/s, blocked-commands {len(fc.blocked)}")
    ok = (mission.state in ("LEG_WAIT", "DONE") and err < 0.25) if not a.takeover_at else (mission.state == "MANUAL" and s.mode == {71: "FLOWHOLD", 70: "ALT_HOLD"}[a.aux])
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)
finally:
    sitl.terminate()
