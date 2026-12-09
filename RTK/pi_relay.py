#!/usr/bin/env python3
"""RTK correction relay for the Pi.  GCS (base station)  --TCP-->  this relay  -->  Pixhawk (GPS_RTCM_DATA)  and  optional rover serial.

The GCS sends the base station's RTCM3 stream to TCP port 5762. Every complete, CRC-checked RTCM3 frame is
  1. fragmented into MAVLink GPS_RTCM_DATA and written to the Pixhawk THROUGH the local mavbridge (tcp 127.0.0.1:5760), because the
     bridge owns the Pixhawk's USB port; the autopilot passes the corrections to its GPS(es) (GPS_INJECT_TO=127 = all);
  2. written unchanged to --rover (a u-blox/rover RTK receiver plugged into the Pi, e.g. /dev/ttyACM1@115200), if given.
A status line (JSON) goes back to the GCS once a second.  SECURITY: only the IPs in --allow may connect, same as mavbridge.
  python RTK/pi_relay.py --allow 192.168.1.10 [--rover /dev/ttyACM1@115200]
"""
import argparse, json, os, socket, sys, threading, time

os.environ.setdefault("MAVLINK20", "1")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rtcm3  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=5762)
ap.add_argument("--mav", default="tcp:127.0.0.1:5760", help="MAVLink endpoint of the Pixhawk (the mavbridge)")
ap.add_argument("--rover", default="", help="optional rover receiver, DEVICE@BAUD, gets the raw RTCM3 frames")
ap.add_argument("--allow", default="192.168.10.95,192.168.20.95,192.168.1.10,127.0.0.1", help="comma separated client IPs that may connect")
ap.add_argument("--stale", type=float, default=10.0, help="seconds without corrections before the status says so")
a = ap.parse_args()
allow = {x.strip() for x in a.allow.split(",") if x.strip()}

st = {"frames": 0, "bytes": 0, "to_fc": 0, "to_rover": 0, "too_big": 0, "bad_crc": 0, "types": {}, "t_last": 0.0,
      "fc_link": False, "rover_link": None, "gps": {}, "clients": 0, "last_error": ""}
lock = threading.Lock()
mav = {"m": None}
rover = {"ser": None}
seq = [0]


def log(*x):
    print(time.strftime("%H:%M:%S"), *x, flush=True)


def mav_loop():
    """Keep a MAVLink connection to the bridge; drain what the Pixhawk sends (so the bridge never backs up) and note GPS state."""
    from pymavlink import mavutil
    while True:
        try:
            m = mavutil.mavlink_connection(a.mav, source_system=255, source_component=192)
            mav["m"] = m; st["fc_link"] = True; log("mavlink up", a.mav)
            while True:
                msg = m.recv_match(blocking=True, timeout=2)
                if msg is None:
                    continue
                t = msg.get_type()
                if t in ("GPS_RAW_INT", "GPS2_RAW"):
                    st["gps"][t] = {"fix": msg.fix_type, "sats": msg.satellites_visible, "rtk_age_ms": getattr(msg, "rtk_age", None),
                                    "acc_mm": getattr(msg, "h_acc", None)}
        except Exception as e:
            st["last_error"] = f"mavlink: {e}"
        mav["m"] = None; st["fc_link"] = False
        time.sleep(2)


def open_rover():
    if not a.rover:
        return
    import serial
    dev, _, baud = a.rover.partition("@")
    while True:
        try:
            rover["ser"] = serial.Serial(dev, int(baud or 115200), timeout=0.2, write_timeout=1)
            st["rover_link"] = True; log("rover open", dev)
            while rover["ser"].is_open:
                rover["ser"].read(512)                  # the rover's own output is not needed here; keep its buffer empty
        except Exception as e:
            st["last_error"] = f"rover: {e}"
        rover["ser"] = None; st["rover_link"] = False
        time.sleep(2)


def forward(frame: bytes):
    with lock:
        st["frames"] += 1; st["bytes"] += len(frame); st["t_last"] = time.time()
        t = rtcm3.msg_type(frame); st["types"][str(t)] = st["types"].get(str(t), 0) + 1
        m = mav["m"]
        if m is not None:
            frags = rtcm3.fragments(frame, seq[0]); seq[0] = (seq[0] + 1) & 0x1F
            if not frags:
                st["too_big"] += 1
            else:
                try:
                    for flags, n, data in frags:
                        m.mav.gps_rtcm_data_send(flags, n, data)
                    st["to_fc"] += 1
                except Exception as e:
                    st["last_error"] = f"to FC: {e}"
        s = rover["ser"]
        if s is not None:
            try:
                s.write(frame); st["to_rover"] += 1
            except Exception as e:
                st["last_error"] = f"to rover: {e}"


def status_json() -> bytes:
    with lock:
        d = dict(st); d["age"] = (time.time() - st["t_last"]) if st["t_last"] else None
        d["stale"] = d["age"] is None or d["age"] > a.stale; d["t"] = time.time()
        return (json.dumps(d) + "\n").encode()


def client(c, addr):
    fr = rtcm3.Framer()
    with lock:
        st["clients"] += 1
    c.settimeout(1.0); last = 0.0
    try:
        while True:
            try:
                d = c.recv(4096)
                if not d:
                    break
                for f in fr.feed(d):
                    forward(f)
                with lock:
                    st["bad_crc"] = max(st["bad_crc"], fr.bad_crc)
            except socket.timeout:
                pass
            if time.time() - last >= 1.0:
                c.sendall(status_json()); last = time.time()
    except OSError:
        pass
    finally:
        with lock:
            st["clients"] -= 1
        c.close(); log("client left", addr)


threading.Thread(target=mav_loop, daemon=True).start()
threading.Thread(target=open_rover, daemon=True).start()
srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); srv.bind(("0.0.0.0", a.port)); srv.listen(4)
log(f"rtk relay: tcp 0.0.0.0:{a.port} -> {a.mav}" + (f" + rover {a.rover}" if a.rover else "") + f", allowed {sorted(allow)}")
while True:
    c, addr = srv.accept()
    if addr[0] not in allow:
        log("REFUSED", addr); c.close(); continue
    c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    log("client connected", addr)
    threading.Thread(target=client, args=(c, addr), daemon=True).start()
