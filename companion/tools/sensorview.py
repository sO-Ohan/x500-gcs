#!/usr/bin/env python3
"""Live sensor view + annotation page for the Pi (bench tool, READ-ONLY toward the drone: never talks to the autopilot).
Shows the straight-down D415 camera and the RPLIDAR scan in a browser, with ArUco detections. You draw on them to say which way is
the drone's nose; the page works out `image_rotation_deg` (camera) and `yaw_offset_deg` / `mask_deg` (lidar) and can write them to config.toml.
Needs the lidar and the camera for itself: stop x500-companion / main.py first.
  python tools/sensorview.py --allow 192.168.10.95,127.0.0.1      then open http://<pi-ip>:8767/"""
import argparse, json, re, sys, threading, time, shutil
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
import cv2, numpy as np
from x500c import config
from x500c.aruco import MarkerDetector

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=8767); ap.add_argument("--allow", default="192.168.10.95,192.168.20.95,192.168.1.10,127.0.0.1")
ap.add_argument("--config"); ap.add_argument("--no-lidar", action="store_true"); ap.add_argument("--no-camera", action="store_true")
a = ap.parse_args(); allow = {x.strip() for x in a.allow.split(",") if x.strip()}
CFG_PATH = Path(a.config) if a.config else ROOT / "config.toml"
cfg = config.load(a.config); cc, lc = cfg.camera, cfg.lidar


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

S = {"jpg": None, "dets": [], "cam_fps": 0.0, "cam_err": "", "lid_err": "", "frame": (cc.width, cc.height), "t": 0.0}
lock = threading.Lock(); latest_raw = {"f": None}

lidar = None
if not a.no_lidar:
    try:
        from x500c.lidar import RPLidar
        lidar = RPLidar(lc.port, lc.baud, lc.motor_pwm, scan_mode=getattr(lc, 'scan_mode', 'standard'), yaw_offset_deg=0.0, clockwise=True, min_valid=lc.min_valid_m, max_valid=lc.max_valid_m, mask_deg=[])
        lidar.start(); print("lidar spinning", flush=True); time.sleep(3.0)      # stagger: lidar surge first, then the camera
    except Exception as e:
        S["lid_err"] = repr(e); print("lidar failed:", e, flush=True); lidar = None

def cam_loop():
    try:
        from x500c.camera import V4L2Camera
        cam = V4L2Camera(cc.device, cc.width, cc.height, cc.fps)
    except Exception as e:
        S["cam_err"] = repr(e); print("camera failed:", e, flush=True); return
    S["frame"] = (cam.width, cam.height)
    det = MarkerDetector(cam.width, cam.height, cc.hfov_deg, cc.marker_size_m, cc.pitch_down_deg, (cc.offset_forward_m, cc.offset_right_m, cc.offset_down_m), cc.dictionary, image_rotation_deg=cc.image_rotation_deg)
    n = -1; k = 0
    while True:
        r = cam.latest(n)
        if r is None: time.sleep(0.01); continue
        f, t, n = r; k += 1
        if k % 2: continue                                         # ~7 fps to the browser is plenty
        dets = []
        for o in det.detect(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY), t):
            dets.append({"id": o.id, "corners": o.corners.tolist(), "range": round(o.range_m, 2), "fwd": round(float(o.body[0]), 2), "right": round(float(o.body[1]), 2)})
        small = cv2.resize(f, (960, int(960 * f.shape[0] / f.shape[1])))
        ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 70])
        with lock:
            S["jpg"], S["dets"], S["cam_fps"], S["t"] = jpg.tobytes(), dets, cam.fps_est, time.time(); latest_raw["f"] = f
threading.Thread(target=cam_loop, daemon=True).start() if not a.no_camera else None

def current_cfg():
    c = config.load(a.config)
    return {"image_rotation_deg": c.camera.image_rotation_deg, "yaw_offset_deg": c.lidar.yaw_offset_deg, "mask_deg": [list(m) for m in c.lidar.mask_deg]}

def write_config(img_rot, yaw_off, masks):
    txt = CFG_PATH.read_text()
    shutil.copy(CFG_PATH, CFG_PATH.with_name(CFG_PATH.name + time.strftime(".bak-%Y%m%d-%H%M%S")))
    def sub(txt, key, val, section):
        i = txt.index(f"[{section}]"); j = txt.find("\n[", i + 1); j = len(txt) if j < 0 else j
        body = re.sub(rf"(?m)^{key}\s*=\s*[^#\n]*", f"{key} = {val} ".ljust(len(key) + 3 + len(str(val)) + 1), txt[i:j], count=1)
        return txt[:i] + body + txt[j:]
    if img_rot is not None: txt = sub(txt, "image_rotation_deg", int(round(img_rot)) % 360, "camera")
    if yaw_off is not None: txt = sub(txt, "yaw_offset_deg", f"{float(yaw_off) % 360:.1f}", "lidar")
    if masks is not None: txt = sub(txt, "mask_deg", json.dumps([[round(m[0] % 360, 1), round(m[1] % 360, 1)] + ([round(m[2], 2)] if len(m) > 2 else []) for m in masks]), "lidar")
    CFG_PATH.write_text(txt)

class H(BaseHTTPRequestHandler):
    def _ok(self, ctype, body, code=200):
        self.send_response(code); self.send_header("Content-Type", ctype); self.send_header("Content-Length", str(len(body))); self.send_header("Cache-Control", "no-store"); self.end_headers(); self.wfile.write(body)
    def do_GET(self):
        if not _allowed(self.client_address[0], allow, _local_nets()): return self.send_error(403)
        p = self.path.split("?")[0]
        if p == "/":
            return self._ok("text/html; charset=utf-8", (Path(__file__).with_name("view.html")).read_bytes())
        if p == "/annotate":
            return self._ok("text/html; charset=utf-8", (Path(__file__).with_name("sensorview.html")).read_bytes())
        if p == "/state.json":
            with lock: dets, fps, err, fr, t = S["dets"], S["cam_fps"], S["cam_err"], S["frame"], S["t"]
            pts = [[round(x, 1), round(d, 3)] for x, d in (lidar.latest_points() if lidar else [])]
            st = {"lidar": pts, "revs": lidar.rev_count if lidar else 0, "lidar_err": S["lid_err"] or (lidar.error if lidar else "off"),
                  "dets": dets, "cam_fps": round(fps, 1), "cam_err": err, "frame": fr, "cam_age": round(time.time() - t, 1) if t else None, "config": current_cfg()}
            return self._ok("application/json", json.dumps(st).encode())
        if p == "/cam.jpg":
            with lock: j = S["jpg"]
            return self._ok("image/jpeg", j) if j else self.send_error(503, "no frame yet")
        self.send_error(404)
    def do_POST(self):
        if self.client_address[0] not in allow: return self.send_error(403)      # saving to config.toml: explicit addresses only
        n = int(self.headers.get("Content-Length", 0)); d = json.loads(self.rfile.read(n) or b"{}")
        if self.path == "/api/apply":
            ir, yo, mk = d.get("image_rotation_deg"), d.get("yaw_offset_deg"), d.get("mask_deg")
            try:
                if ir is not None: ir = float(ir)
                if yo is not None: yo = float(yo)
                if mk is not None: mk = [[float(v) for v in m] for m in mk if len(m) in (2, 3)]
            except Exception:
                return self._ok("application/json", b'{"ok":false,"error":"bad numbers"}', 400)
            write_config(ir, yo, mk)
            ad = ROOT / "annotations"; ad.mkdir(exist_ok=True); tag = time.strftime("%Y%m%d-%H%M%S")
            (ad / f"annotation-{tag}.json").write_text(json.dumps({"applied": {"image_rotation_deg": ir, "yaw_offset_deg": yo, "mask_deg": mk}, "notes": d.get("notes", []), "lidar": [[round(x, 1), round(y, 3)] for x, y in (lidar.latest_points() if lidar else [])]}))
            with lock: f = latest_raw["f"]
            if f is not None: cv2.imwrite(str(ad / f"annotation-{tag}.jpg"), f)
            print("applied", ir, yo, mk, flush=True)
            return self._ok("application/json", json.dumps({"ok": True, "config": current_cfg(), "saved": f"annotations/annotation-{tag}"}).encode())
        self.send_error(404)
    def log_message(self, *_): pass

print(f"sensor view on :{a.port}, allowed {sorted(allow)}; config {CFG_PATH}", flush=True)
try:
    ThreadingHTTPServer(("0.0.0.0", a.port), H).serve_forever()
finally:
    if lidar: lidar.stop()
