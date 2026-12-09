"""Camera sources. The RealSense D415 colour stream is a plain UVC/V4L2 camera, so no librealsense is needed."""
from __future__ import annotations
import threading
import time

import cv2


class V4L2Camera:
    def __init__(self, device=4, width=1280, height=720, fps=30):
        self.cap = cv2.VideoCapture(device if isinstance(device, int) else str(device), cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera {device}")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.width, self.height = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self._frame, self._t, self._n = None, 0.0, 0
        self._lock = threading.Lock()
        self._run = True
        self.fps_est = 0.0
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        t_prev = time.monotonic()
        while self._run:
            ok = self.cap.grab()
            t = time.monotonic()
            if not ok:
                time.sleep(0.01)
                continue
            ok, f = self.cap.retrieve()
            if not ok:
                continue
            with self._lock:
                self._frame, self._t, self._n = f, t, self._n + 1
            self.fps_est = 0.9 * self.fps_est + 0.1 / max(1e-3, t - t_prev)
            t_prev = t

    def latest(self, after_n: int = -1):
        """-> (frame_bgr, capture_time, counter) of the newest frame (or None)."""
        with self._lock:
            if self._frame is None or self._n == after_n:
                return None
            return self._frame, self._t, self._n

    def stop(self):
        self._run = False
        time.sleep(0.05)
        self.cap.release()
