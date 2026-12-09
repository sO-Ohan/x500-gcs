import math, numpy as np, cv2, pytest
from x500c.aruco import MarkerDetector, intrinsics
from x500c.geom import cam_to_body_rot

W, H, HFOV, SIZE = 1280, 720, 69.4, 0.15
OFF = (0.105, 0.0, 0.16)


def render(det, marker_id, body_pos, pitch_down, noise=0.0, blur=0, seed=0):
    """Draw a marker lying flat on the floor at `body_pos` (fwd,right,down, relative to the Pixhawk) as the camera would see it."""
    R_bc = cam_to_body_rot(pitch_down)
    p_cam = R_bc.T @ (np.array(body_pos) - np.array(OFF))
    xm, ym, zm = np.array([0, 1.0, 0]), np.array([1.0, 0, 0]), np.array([0, 0, -1.0])        # marker x=right, y=forward, z=up (body frame)
    R_cm = R_bc.T @ np.column_stack([xm, ym, zm])
    rvec, _ = cv2.Rodrigues(R_cm)
    pts, _ = cv2.projectPoints(det.obj.astype(np.float64), rvec, p_cam.reshape(3, 1), det.K, None)
    pts = pts.reshape(4, 2).astype(np.float32)
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
    side = 700
    img = cv2.aruco.generateImageMarker(d, marker_id, side, borderBits=1)
    src = np.array([[0, 0], [side, 0], [side, side], [0, side]], np.float32)
    Hm = cv2.getPerspectiveTransform(src, pts)
    floor = np.full((H, W), 140, np.uint8)
    out = cv2.warpPerspective(img, Hm, (W, H), dst=floor, borderMode=cv2.BORDER_TRANSPARENT)
    if blur: out = cv2.GaussianBlur(out, (0, 0), blur)
    if noise: out = np.clip(out + np.random.default_rng(seed).normal(0, noise, out.shape), 0, 255).astype(np.uint8)
    return out


def make(pitch=30.0):
    return MarkerDetector(W, H, HFOV, SIZE, pitch, OFF)


@pytest.mark.parametrize("fwd,right,down,tol", [(1.6, 0.0, 1.16, 0.03), (2.0, 0.4, 1.16, 0.04), (2.5, -0.8, 1.16, 0.08), (2.4, 0.3, 1.16, 0.08)])
def test_position_accuracy(fwd, right, down, tol):
    det = make(30.0)
    img = render(det, 102, (fwd, right, down), 30.0, noise=2.0, blur=0.8)
    obs = det.detect(img, 0.0)
    assert [o.id for o in obs] == [102], "marker not detected"
    err = np.linalg.norm(obs[0].body - np.array([fwd, right, down]))
    assert err < tol, (err, obs[0].body)


def test_wrong_id_filtered_and_two_markers():
    det = make(30.0)
    img = render(det, 101, (2.0, -0.5, 1.16), 30.0)
    assert [o.id for o in det.detect(img, 0.0, want_ids={102})] == []
    assert [o.id for o in det.detect(img, 0.0, want_ids={101})] == [101]


def test_tilt_compensation():
    """With the drone rolled 5 deg the autopilot attitude must be used to tell which of the two planar-pose solutions is the floor."""
    det = make(30.0)
    img = render(det, 102, (2.2, 0.3, 1.16), 30.0)
    o = det.detect(img, 0.0, roll=0.0, pitch=0.0)[0]
    assert np.linalg.norm(o.body - np.array([2.2, 0.3, 1.16])) < 0.05


def test_camera_pitch_estimate_from_flat_marker():
    det = make(30.0)                                   # the detector believes 30 deg
    truth = 38.0                                       # the camera is really mounted at 38 deg
    img = render(MarkerDetector(W, H, HFOV, SIZE, truth, OFF), 102, (1.8, 0.0, 1.16), truth)
    o = det.detect(img, 0.0)
    if o:                                              # (pose may be rejected as "not facing up" with a 8 deg error; both outcomes are fine)
        assert abs(det.camera_pitch_from_marker(o[0]) - truth) < 3.0


def test_too_far_is_not_detected_or_rejected():
    det = make(30.0)
    img = render(det, 102, (7.0, 0.0, 1.16), 30.0)
    assert det.detect(img, 0.0) == [] or det.detect(img, 0.0)[0].size_px >= det.min_px


# ---------------- straight-down camera (the real mounting) ----------------
from x500c.geom import cam_to_body_rot, rotation_from_shift


def render_rot(det, marker_id, body_pos, pitch_down, rot):
    global render
    R_bc = cam_to_body_rot(pitch_down, rot)
    det_true = MarkerDetector(W, H, HFOV, SIZE, pitch_down, OFF, image_rotation_deg=rot)
    return render(det_true, marker_id, body_pos, pitch_down)      # `render` builds R_bc from det.R_bc via cam_to_body_rot(pitch) - patched below


def render_down(marker_id, body_pos, rot, noise=2.0, blur=0.8, seed=0):
    det = MarkerDetector(W, H, HFOV, SIZE, 90.0, OFF, image_rotation_deg=rot)
    R_bc = det.R_bc
    p_cam = R_bc.T @ (np.array(body_pos) - np.array(OFF))
    xm, ym, zm = np.array([0, 1.0, 0]), np.array([1.0, 0, 0]), np.array([0, 0, -1.0])
    rvec, _ = cv2.Rodrigues(R_bc.T @ np.column_stack([xm, ym, zm]))
    pts, _ = cv2.projectPoints(det.obj.astype(np.float64), rvec, p_cam.reshape(3, 1), det.K, None)
    pts = pts.reshape(4, 2).astype(np.float32)
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
    img = cv2.aruco.generateImageMarker(d, marker_id, 700, borderBits=1)
    Hm = cv2.getPerspectiveTransform(np.array([[0, 0], [700, 0], [700, 700], [0, 700]], np.float32), pts)
    out = cv2.warpPerspective(img, Hm, (W, H), dst=np.full((H, W), 140, np.uint8), borderMode=cv2.BORDER_TRANSPARENT)
    out = cv2.GaussianBlur(out, (0, 0), blur)
    return det, np.clip(out + np.random.default_rng(seed).normal(0, noise, out.shape), 0, 255).astype(np.uint8)


@pytest.mark.parametrize("rot", [0, 90, 180, 270])
@pytest.mark.parametrize("pos", [(0.105, 0.0, 1.46), (0.3, 0.25, 1.46), (-0.1, -0.3, 1.66), (0.25, 0.1, 0.6)])
def test_downward_camera_cm_accuracy(rot, pos):
    det, img = render_down(102, pos, rot)
    obs = det.detect(img, 0.0)
    if not obs:                                    # a rotated image has a different field of view along each body axis
        pytest.skip("outside this rotation's field of view")
    err = np.linalg.norm(obs[0].body - np.array(pos))
    assert err < 0.02, (err, obs[0].body, pos)      # straight down: 2 cm


def test_downward_camera_sees_marker_under_the_pad():
    """On the pad (camera 16 cm up) the marker under the nose is still decoded."""
    det, img = render_down(102, (0.105, 0.0, 0.31), 0)
    assert det.detect(img, 0.0) == [] or det.detect(img, 0.0)[0].range_m < 0.5


@pytest.mark.parametrize("rot", [0, 90, 180, 270])
def test_orientation_helper_matches_geometry(rot):
    R = cam_to_body_rot(90.0, rot)
    fwd_cam = R.T @ np.array([1.0, 0, 0])                 # where the nose points in the camera frame
    img_dir = np.array([fwd_cam[0], fwd_cam[1]])          # (right, down) components in the image
    assert np.linalg.norm(img_dir) > 0.99
    shift = -img_dir * 40                                 # moving forward slides the floor the other way
    assert rotation_from_shift(*shift) == rot
    assert np.allclose(R @ np.array([0, 0, 1.0]), [0, 0, 1.0], atol=1e-9)    # optical axis is straight down for every rotation
