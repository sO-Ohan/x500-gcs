#!/usr/bin/env python3
"""Turn the mission replay (logs/mission_viz.html, made by tools/mission_viz.py) into an .mp4 with a scripted camera
(orbit + zoom in on take-offs and landings). Needs system python3 with playwright + its chromium, and ffmpeg.
  python3 tools/mission_video.py                         # -> logs/x500_mission.mp4 (30 s, 1280x720, 24 fps, ~7 min to render)
  python3 tools/mission_video.py --secs 2 --out /tmp/test.mp4"""
import argparse, math, subprocess, time
from pathlib import Path
from playwright.sync_api import sync_playwright
LOGS = Path(__file__).resolve().parent.parent / "logs"
ap = argparse.ArgumentParser()
ap.add_argument("--html", default=str(LOGS / "mission_viz.html")); ap.add_argument("--out", default=str(LOGS / "x500_mission.mp4"))
ap.add_argument("--secs", type=float, default=30.0); ap.add_argument("--fps", type=int, default=24)
ap.add_argument("--size", default="1280x720")
a = ap.parse_args()
OUT, FPS, DUR = a.out, a.fps, a.secs
VW, VH = map(int, a.size.split("x"))
N = int(FPS * DUR)
# keyframes over video fraction u: (u, zoom, follow, elevation deg)
K = [(0, 1.0, 0.0, 30), (.05, 2.4, .85, 22), (.14, 2.0, .7, 35), (.26, 1.1, .2, 55), (.36, 1.0, 0, 80), (.44, 2.6, .9, 25),
     (.55, 1.6, .5, 40), (.66, 1.0, .1, 30), (.78, 2.5, .9, 20), (.9, 1.4, .4, 45), (1.0, 1.0, 0, 30)]
def ease(x): return x * x * (3 - 2 * x)
def cam(u):
    for a, b in zip(K, K[1:]):
        if a[0] <= u <= b[0]:
            f = ease((u - a[0]) / (b[0] - a[0])); return [a[i] + (b[i] - a[i]) * f for i in (1, 2, 3)]
    return K[-1][1:]
ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "image2pipe", "-framerate", str(FPS), "-c:v", "mjpeg", "-i", "-",
                       "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", OUT], stdin=subprocess.PIPE)
with sync_playwright() as p:
    b = p.chromium.launch(args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader"])
    pg = b.new_page(viewport={"width": VW, "height": VH})
    pg.goto(Path(a.html).resolve().as_uri() + "?rec"); pg.wait_for_function("window.recReady === true", timeout=30000)
    T = pg.evaluate("window.recFrame(0, 0.785, 0.52, 1, 0, 0)")
    pg.wait_for_timeout(500)
    t0 = time.time()
    for k in range(N):
        u = k / (N - 1)
        z, fo, el = cam(u); az = math.radians(45) + math.radians(320) * ease(u)
        pg.evaluate(f"window.recFrame({u * T:.3f}, {az:.4f}, {math.radians(el):.4f}, {z:.3f}, {fo:.3f}, {T / N:.4f})")
        ff.stdin.write(pg.screenshot(type="jpeg", quality=88))
        if k % 120 == 0: print(f"frame {k}/{N}  {time.time() - t0:.0f}s", flush=True)
    b.close()
ff.stdin.close(); ff.wait(); print("done", OUT)
