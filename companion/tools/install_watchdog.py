#!/usr/bin/env python3
"""Install the Pi watchdog (fc_scripts/x500_pi_watchdog.lua) ON THE FLIGHT CONTROLLER, so that if the Pi dies during an autonomous
flight the autopilot itself switches to FlowHold and the pilot has the sticks back.
Dry run by default. With --apply: refuses if armed, backs up SCR_* values, uploads the script over MAVLink FTP (to /APM/scripts/),
checks it byte for byte, sets SCR_ENABLE=1 and reboots the autopilot, then waits for the 'PIWD: Pi watchdog loaded' message.
It sends no arming, no mode change and no motion. (The reboot only restarts the flight controller; the drone must be disarmed.)
  python tools/install_watchdog.py                    # look only
  python tools/install_watchdog.py --apply            # install"""
import argparse, json, sys, tempfile, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from pymavlink import mavutil
from pymavlink.mavftp import MAVFTP
from x500c import config

ap = argparse.ArgumentParser(); ap.add_argument("--apply", action="store_true"); ap.add_argument("--device"); ap.add_argument("--config")
ap.add_argument("--remote", default="/APM/scripts/x500_pi_watchdog.lua"); ap.add_argument("--heap", type=int, default=100000, help="SCR_HEAP_SIZE if it is smaller than this")
a = ap.parse_args(); c = config.load(a.config)
src = Path(__file__).resolve().parent.parent / "fc_scripts" / "x500_pi_watchdog.lua"
dev = a.device or c.fc.device

def connect():
    m = mavutil.mavlink_connection(dev, baud=c.fc.baud, source_system=245, source_component=191)
    t0 = time.time()
    while time.time() - t0 < 15:                          # wait for the AUTOPILOT's heartbeat (not a ground station / onboard computer)
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if hb is not None and hb.type not in (6, 18, 27) and hb.get_srcSystem() != 0:
            m.target_system, m.target_component = hb.get_srcSystem(), hb.get_srcComponent()
            return m, hb
    raise TimeoutError("no autopilot heartbeat")
m, hb = connect()
armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
print("autopilot", m.target_system, m.target_component, "ARMED" if armed else "disarmed")

def get(name, mm=None):
    mm = mm or m
    mm.mav.param_request_read_send(mm.target_system, mm.target_component, name.encode(), -1)
    msg = mm.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
    while msg is not None and msg.param_id.rstrip("\x00") != name:
        msg = mm.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
    return None if msg is None else msg.param_value
cur = {k: get(k) for k in ("SCR_ENABLE", "SCR_HEAP_SIZE")}
print(f"  SCR_ENABLE {cur['SCR_ENABLE']} -> 1     SCR_HEAP_SIZE {cur['SCR_HEAP_SIZE']} (need >= {a.heap})")
print(f"  script {src.name} ({src.stat().st_size} bytes) -> {a.remote}")
if not a.apply:
    print("dry run: nothing written (use --apply)"); sys.exit(0)
if armed:
    print("REFUSED: vehicle is armed"); sys.exit(1)

bdir = Path(__file__).resolve().parents[2] / "profile" / "backups"
if bdir.exists():
    (bdir / time.strftime("%Y%m%d-%H%M%S-before-pi-watchdog.param")).write_text("".join(f"{k},{v:.9g}\n" for k, v in cur.items() if v is not None))
log = bdir.parent / "changelog.jsonl" if bdir.exists() else None

def setp(name, v):
    m.mav.param_set_send(m.target_system, m.target_component, name.encode(), float(v), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    got = get(name); ok = got is not None and abs(got - v) < 1e-6
    print(f"  {name}: wrote {v}, autopilot says {got} {'OK' if ok else 'FAILED'}")
    if log: log.open("a").write(json.dumps({"t": time.time(), "stage": "pi watchdog", "name": name, "old": cur.get(name), "want": v, "got": got, "ok": ok}) + "\n")
    return ok

ftp = MAVFTP(m, m.target_system, m.target_component)
d = a.remote.rsplit("/", 1)[0]
ftp.cmd_mkdir([d])                                   # fine if it already exists
ftp.cmd_put([str(src), a.remote])
r = ftp.process_ftp_reply("CreateFile", timeout=60)                  # drives the transfer to the end
print("  upload:", r.display_message() if hasattr(r, "display_message") else r)
tmp = Path(tempfile.mkdtemp()) / "check.lua"
ftp2 = MAVFTP(m, m.target_system, m.target_component)
ftp2.cmd_get([a.remote, str(tmp)])
ftp2.process_ftp_reply("OpenFileRO", timeout=60)
same = tmp.exists() and tmp.read_bytes() == src.read_bytes()
print("  read-back identical:", same)
if not same:
    print("FAILED: the script on the autopilot does not match; not enabling scripting"); sys.exit(1)

ok = setp("SCR_ENABLE", 1)
if cur["SCR_HEAP_SIZE"] is not None and cur["SCR_HEAP_SIZE"] < a.heap: ok &= setp("SCR_HEAP_SIZE", a.heap)
if not ok: print("FAILED setting parameters"); sys.exit(1)
print("  rebooting the autopilot ...")
m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
time.sleep(4); m.close()
loaded = False
t0 = time.time()
while time.time() - t0 < 60 and not loaded:
    try:
        m2, _ = connect()
    except Exception:
        time.sleep(2); continue
    t1 = time.time()
    while time.time() - t1 < 25:
        msg = m2.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
        if msg is not None and "PIWD" in msg.text:
            print("  autopilot says:", msg.text); loaded = "loaded" in msg.text
            if loaded: break
    m2.close()
print("INSTALLED and running" if loaded else "NOT CONFIRMED: no 'PIWD: Pi watchdog loaded' message seen; check the Messages panel / SCR_ENABLE")
sys.exit(0 if loaded else 1)
