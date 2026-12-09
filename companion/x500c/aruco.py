"""ArUco (ORIGINAL dictionary, as printed by make_markers.py) detection + 3D pose + conversion to the drone's frames."""
from __future__ import annotations
import math
import time
from dataclasses import dataclass

import cv2
import numpy as np

from .geom import cam_to_body_rot, rot_nb


def intrinsics(width: int, height: int, hfov_deg: float) -> np.ndarray:
    fx = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
    return np.array([[fx, 0, width / 2], [0, fx, height / 2], [0, 0, 1.0]])


@dataclass
class Obs:
    id: int
    t: float                    # capture time (monotonic)
    cam: np.ndarray             # marker centre in the camera frame (x right, y down, z forward), metres
    body: np.ndarray            # marker centre in the body frame relative to the Pixhawk (forward, right, down)
    size_px: float              # shortest apparent side
    err_px: float               # reprojection error
    corners: np.ndarray
    normal_cam: np.ndarray      # marker "up" axis in the camera frame

    @property
    def range_m(self) -> float:
        return float(np.linalg.norm(self.cam))


class MarkerDetector:
    def __init__(self, width, height, hfov_deg, marker_size_m, pitch_down_deg, offset_body, dictionary="ARUCO_ORIGINAL", min_px=10.0, image_rotation_deg=0.0):
        self.K = intrinsics(width, height, hfov_deg)
        self.D = np.zeros(5)
        self.size = marker_size_m
        s = marker_size_m / 2
        self.obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)   # TL TR BR BL, marker lies in z=0, z = up out of the face
        self.R_bc = cam_to_body_rot(pitch_down_deg, image_rotation_deg)
        self.off = np.array(offset_body, float)
        self.min_px = min_px
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, "DICT_" + dictionary))
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p.minMarkerPerimeterRate = 0.01
        self.det = cv2.aruco.ArucoDetector(d, p)

    def detect(self, gray: np.ndarray, t: float, roll=0.0, pitch=0.0, want_ids=None) -> list[Obs]:
        corners, ids, _ = self.det.detectMarkers(gray)
        out: list[Obs] = []
        if ids is None:
            return out
        # which way is "up" in the camera frame, from the autopilot's attitude (resolves the planar-pose ambiguity)
        up_body_ned = rot_nb(roll, pitch, 0.0).T @ np.array([0, 0, -1.0])
        up_cam = self.R_bc.T @ up_body_ned
        for c, i in zip(corners, ids.flatten()):
            if want_ids is not None and int(i) not in want_ids:
                continue
            c = c.reshape(4, 2).astype(np.float32)
            side = min(np.linalg.norm(c[(k + 1) % 4] - c[k]) for k in range(4))
            if side < self.min_px:
                continue
            n, rvecs, tvecs, errs = cv2.solvePnPGeneric(self.obj, c, self.K, self.D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            best = None
            for rv, tv, er in zip(rvecs, tvecs, errs):
                if tv[2, 0] <= 0:
                    continue
                R, _ = cv2.Rodrigues(rv)
                score = float(R[:, 2] @ up_cam)
                if best is None or score > best[0]:
                    best = (score, tv.reshape(3), R[:, 2].copy(), float(np.ravel(er)[0]) if np.size(er) else 0.0)
            if best is None or best[0] < 0.3:          # a floor marker must face upwards
                continue
            _, tv, nz, er = best
            out.append(Obs(int(i), t, tv, self.R_bc @ tv + self.off, float(side), er, c, nz))
        return out

    def camera_pitch_from_marker(self, obs: Obs) -> float:
        """For a level, stationary drone looking at a marker lying flat: the camera pitch-down (deg) that makes the marker normal vertical."""
        ax, ay, az = obs.normal_cam[2], obs.normal_cam[0], obs.normal_cam[1]     # = M @ n_cam (valid for image_rotation 0)
        return math.degrees(math.atan2(-ax, -az))


def body_to_ned(body: np.ndarray, roll, pitch, yaw, x, y, z) -> np.ndarray:
    return np.array([x, y, z]) + rot_nb(roll, pitch, yaw) @ body
