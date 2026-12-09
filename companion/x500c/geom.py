"""Small, dependency-light geometry helpers. Frames: body = FRD (forward, right, down); NED = north, east, down."""
from __future__ import annotations
import math
import numpy as np


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def rot_nb(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotation matrix body(FRD) -> NED."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([
        [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
        [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
        [-sp, sr * cp, cr * cp],
    ])


def ned_to_body_xy(vn: float, ve: float, yaw: float) -> tuple[float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vn + s * ve, -s * vn + c * ve


def body_to_ned_xy(vf: float, vr: float, yaw: float) -> tuple[float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vf - s * vr, s * vf + c * vr


def cam_to_body_rot(pitch_down_deg: float, image_rotation_deg: float = 0.0) -> np.ndarray:
    """Camera (OpenCV: x right, y down, z forward) -> body FRD.

    pitch_down_deg: how far the optical axis looks below the horizon (90 = straight down).
    image_rotation_deg (0/90/180/270): which way the image 'top' points when looking straight down:
        0 = top of the image is the drone's nose, 90 = image RIGHT is the nose, 180 = image BOTTOM is the nose, 270 = image LEFT is the nose.
    """
    m = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)  # cam -> body at zero pitch
    a = -math.radians(pitch_down_deg)
    ry = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
    r = math.radians(image_rotation_deg)
    rz = np.array([[math.cos(r), math.sin(r), 0], [-math.sin(r), math.cos(r), 0], [0, 0, 1]])
    return ry @ m @ rz


def rotation_from_shift(dx: float, dy: float) -> int:
    """Image-rotation setting from how the floor texture slides in the image while the drone is pushed FORWARD.
    (dx, dy) = scene shift in pixels, x right, y down. The scene slides away from the nose, so the nose is the opposite direction."""
    fx, fy = -dx, -dy
    ang = math.degrees(math.atan2(fx, -fy))          # 0 = image up, 90 = image right, 180 = image down, 270 = image left
    return int(round(ang / 90.0) * 90) % 360
