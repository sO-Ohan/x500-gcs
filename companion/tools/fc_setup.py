#!/usr/bin/env python3
"""Companion-related autopilot settings: CH6 = autonomous trigger (flight-mode slot 6 = GUIDED), CH7 = manual take-over (aux 71 = FLOWHOLD),
short Guided timeout. Prints a diff; with --apply it backs up the old values and writes the new ones. Refuses if the vehicle is armed.
It sends ONLY parameter reads/writes - no arming, no mode change, no motion."""
import argparse, json, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from pymavlink import mavutil
from x500c import config

WANT = {
    "FLTMODE6": (22, "CH6 top position = FlowHold again, as before (CH6 is your ordinary mode switch)"),
    "RC7_OPTION": (71, "CH7 HIGH = FlowHold: instant manual take-over by the autopilot itself, even if the Pi is dead"),
    "GUID_TIMEOUT": (1.0, "if the Pi stops talking, Guided stops moving after 1 s (was 3 s)"),
}
ap = argparse.ArgumentParser(); ap.add_argument("--apply", action="store_true"); ap.add_argument("--device"); ap.add_argument("--config"); ap.add_argument("--backup-dir")
a = ap.parse_args(); c = config.load(a.config)
m = mavutil.mavlink_connection(a.device or c.fc.device, baud=c.fc.baud, source_system=245, source_component=191)
hb = m.wait_heartbeat(timeout=10)
armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
print("autopilot", m.target_system, m.target_component, "ARMED" if armed else "disarmed")
def get(name):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
    while msg is not None and msg.param_id.rstrip("\x00") != name:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
    return None if msg is None else msg.param_value
cur = {k: get(k) for k in WANT}
for k, (v, why) in WANT.items():
    print(f"  {k:13s} now {cur[k]}  ->  {v}   ({why})" + ("   (already set)" if cur[k] == v else ""))
if not a.apply:
    print("dry run: nothing written (use --apply)"); sys.exit(0)
if armed:
    print("REFUSED: vehicle is armed"); sys.exit(1)
bdir = Path(a.backup_dir) if a.backup_dir else Path(__file__).resolve().parents[2] / "profile" / "backups"
if bdir.exists():
    (bdir / time.strftime("%Y%m%d-%H%M%S-before-companion-setup.param")).write_text("".join(f"{k},{v:.9g}\n" for k, v in cur.items() if v is not None))
log = (bdir.parent / "changelog.jsonl") if bdir.exists() else None
for k, (v, why) in WANT.items():
    if cur[k] == v: continue
    m.mav.param_set_send(m.target_system, m.target_component, k.encode(), float(v), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    got = get(k)
    ok = got is not None and abs(got - v) < 1e-6
    print(f"  {k}: wrote {v}, autopilot says {got} {'OK' if ok else 'FAILED'}")
    if log: log.open("a").write(json.dumps({"t": time.time(), "stage": "companion setup: CH6 autonomous / CH7 take-over", "name": k, "old": cur[k], "want": v, "got": got, "ok": ok}) + "\n")
