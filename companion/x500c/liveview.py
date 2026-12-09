"""Read-only live view served by the running companion program (same page and same URLs as tools/sensorview.py, but it shares the camera and
lidar the mission is already using, so you can WATCH the sensors during a flight). Runs in its own threads: if anything here fails the
mission loop is not affected. The page's Save button is refused (403): nothing can be changed from here."""
from __future__ import annotations
import json, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import cv2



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


class LiveView:
    def __init__(self, cfg, cam, lidar, port=8767, allow=("192.168.10.95", "192.168.20.95", "192.168.1.10", "127.0.0.1")):
        self.cfg, self.cam, self.lidar, self.allow = cfg, cam, lidar, set(allow)
        self.dets: list[dict] = []; self.mission = ""; self.jpg: bytes | None = None; self.jpg_t = 0.0
        tools = Path(__file__).resolve().parent.parent / "tools"
        self.page = (tools / "view.html").read_bytes(); self.page_annotate = (tools / "sensorview.html").read_bytes()
        lv = self

        class H(BaseHTTPRequestHandler):
            def _ok(self, ctype, body, code=200):
                self.send_response(code); self.send_header("Content-Type", ctype); self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store"); self.end_headers(); self.wfile.write(body)

            def do_GET(self):
                if not _allowed(self.client_address[0], lv.allow, _local_nets()): return self.send_error(403)
                p = self.path.split("?")[0]
                if p == "/": return self._ok("text/html; charset=utf-8", lv.page)
                if p == "/annotate": return self._ok("text/html; charset=utf-8", lv.page_annotate)
                if p == "/state.json": return self._ok("application/json", json.dumps(lv.state()).encode())
                if p == "/cam.jpg": return self._ok("image/jpeg", lv.jpg) if lv.jpg else self.send_error(503)
                self.send_error(404)

            def do_POST(self):
                self.send_error(403, "read-only while the mission program is running")

            def log_message(self, *_): pass

        for attempt in range(40):                               # the previous program may still be releasing the port
            try:
                self.server = ThreadingHTTPServer(("0.0.0.0", port), H); break
            except OSError:
                if attempt == 39: raise
                time.sleep(0.5)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        threading.Thread(target=self._encode, daemon=True).start()

    def state(self):
        lc, cc = self.cfg.lidar, self.cfg.camera
        off = float(lc.yaw_offset_deg)
        try:
            pts = [[round((a - off) % 360, 1), round(d, 3)] for a, d in self.lidar.latest_points()]     # back to the lidar's own angle
        except Exception:
            pts = []
        return {"lidar": pts, "revs": getattr(self.lidar, "rev_count", 0), "lidar_err": getattr(self.lidar, "error", "") or "",
                "dets": self.dets, "cam_fps": round(getattr(self.cam, "fps_est", 0.0), 1), "cam_err": "", "frame": [self.cam.width, self.cam.height],
                "cam_age": round(time.time() - self.jpg_t, 1) if self.jpg_t else None, "mission": self.mission,
                "config": {"image_rotation_deg": cc.image_rotation_deg, "yaw_offset_deg": off, "mask_deg": [list(m) for m in lc.mask_deg]}}

    def _encode(self):
        n = -1
        while True:
            try:
                r = self.cam.latest(n)
                if r is None: time.sleep(0.05); continue
                f, _, n = r
                small = cv2.resize(f, (640, int(640 * f.shape[0] / f.shape[1])))
                ok, j = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 65])
                if ok: self.jpg, self.jpg_t = j.tobytes(), time.time()
                time.sleep(0.2)                                  # ~4 fps is plenty and keeps the Pi's CPU free for the mission
            except Exception:
                time.sleep(0.5)
