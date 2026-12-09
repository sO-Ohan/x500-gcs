#!/usr/bin/env python3
"""Tiny read-only health server for the Pi (stdlib only): CPU load, temperature, 5 V rail state and an ESTIMATE of the Pi's power draw.
The ground station polls it and shows it in the Power panel. A Pi 4 has no current sensor, so watts are a model, not a measurement:
  watts ~ 2.7 (idle, Wi-Fi) + 0.93 per busy CPU core + 0.8 RealSense plugged in + 0.4 Pixhawk on USB.
For a real reading add an INA226 module in series with the Pi's 5 V feed.
Only the IPs in --allow may read it.   python tools/pistat.py --allow 192.168.10.95,127.0.0.1"""
import argparse, glob, json, subprocess, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=8766)
ap.add_argument("--allow", default="192.168.10.95,192.168.20.95,192.168.1.10,127.0.0.1")
a = ap.parse_args(); allow = {x.strip() for x in a.allow.split(",") if x.strip()}


def _local_nets():
    """The Pi's own Wi-Fi subnet(s), so view-only pages work from any device on whichever network it is on (3a, the Bullet, ...)."""
    import ipaddress, subprocess
    nets = []
    try:
        out = subprocess.run(["ip", "-4", "-o", "addr", "show", "wlan0"], capture_output=True, text=True, timeout=3).stdout.split()
        nets += [ipaddress.ip_interface(t).network for t in out if "/" in t and t[0].isdigit()]
    except Exception:
        pass
    return nets

def _allowed(ip, allow, nets):
    import ipaddress
    try:
        return ip in allow or any(ipaddress.ip_address(ip) in n for n in nets)
    except ValueError:
        return ip in allow

FLAGS = {0: "under-voltage now", 1: "frequency capped now", 2: "throttled now", 3: "soft temp limit now",
         16: "under-voltage since boot", 17: "frequency capped since boot", 18: "throttled since boot", 19: "soft temp limit since boot"}
state = {"t": 0}


def cpu_times():
    v = [int(x) for x in open("/proc/stat").readline().split()[1:]]
    return sum(v), v[3] + v[4]            # total, idle+iowait


def usb_ids():
    out = set()
    for p in glob.glob("/sys/bus/usb/devices/*/idVendor"):
        try: out.add(open(p).read().strip())
        except OSError: pass
    return out


def vc(*args):
    try: return subprocess.run(["vcgencmd", *args], capture_output=True, text=True, timeout=2).stdout.strip()
    except Exception: return ""


def loop():
    t0, i0 = cpu_times()
    while True:
        time.sleep(1.0)
        t1, i1 = cpu_times()
        busy = 0.0 if t1 == t0 else 1.0 - (i1 - i0) / (t1 - t0); t0, i0 = t1, i1
        try: temp = float(open("/sys/class/thermal/thermal_zone0/temp").read()) / 1000
        except Exception: temp = None
        try: mhz = int(open("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq").read()) / 1000
        except Exception: mhz = None
        try: now_uv = any(open(p).read().strip() == "1" for p in glob.glob("/sys/class/hwmon/hwmon*/in0_lcrit_alarm"))
        except Exception: now_uv = False
        try: thr = int(vc("get_throttled").split("=")[1], 16)
        except Exception: thr = 0
        ids = usb_ids()
        watts = 2.7 + 0.93 * busy * 4 + (0.8 if "8086" in ids else 0) + (0.4 if "3162" in ids else 0)
        state.update(t=time.time(), cpu_pct=round(busy * 100), temp_c=temp and round(temp, 1), mhz=mhz,
                     undervolt_now=now_uv or bool(thr & 1), flags=[n for b, n in FLAGS.items() if thr & (1 << b)],
                     watts_est=round(watts, 1), amps_est=round(watts / 5.1, 2), measured=False,
                     realsense="8086" in ids, pixhawk="3162" in ids)


class H(BaseHTTPRequestHandler):
    def do_GET(self):
        if not _allowed(self.client_address[0], allow, _local_nets()):
            self.send_error(403); return
        b = json.dumps(state).encode()
        self.send_response(200); self.send_header("Content-Type", "application/json"); self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
    def log_message(self, *_): pass


threading.Thread(target=loop, daemon=True).start()
print(f"pistat on :{a.port}, allowed {sorted(allow)}", flush=True)
ThreadingHTTPServer(("0.0.0.0", a.port), H).serve_forever()
