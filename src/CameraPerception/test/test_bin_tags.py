"""Bin ArUco marker helpers (no ROS needed)."""
import cv2
import numpy as np

from fastener_detector.aruco import ArucoDetector, ArucoParams
from fastener_detector.bin_tag_node import match_markers, parse_ids, quat_to_matrix
from fastener_detector.sim_wrist_camera_node import parse_sim_tags


def test_parse_ids():
    assert parse_ids('20-28') == list(range(20, 29))
    assert parse_ids('20, 22; 25-26') == [20, 22, 25, 26]
    assert parse_ids('') == []


def test_parse_sim_tags():
    assert parse_sim_tags('0:22, 1:21, 2:20') == {0: 22, 1: 21, 2: 20}


def test_quat_identity_and_yaw():
    assert np.allclose(quat_to_matrix(0, 0, 0, 1), np.eye(3))
    s = np.sqrt(0.5)
    R = quat_to_matrix(0, 0, s, s)          # 90 deg about z
    assert np.allclose(R @ [1, 0, 0], [0, 1, 0])


def test_tag_pose_distance():
    """A 20 mm tag 0.25 m in front of a 460 px camera is found at ~0.25 m."""
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    gen = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    m = cv2.copyMakeBorder(gen(d, 21, 120), 30, 30, 30, 30,
                           cv2.BORDER_CONSTANT, value=255)
    f, z, s = 460.0, 0.25, 0.010 * 1.5          # half side incl. border
    c = np.array([320, 240])
    half = f * s / z
    dst = np.array([c + [-half, -half], c + [half, -half],
                    c + [half, half], c + [-half, half]], np.float32)
    src = np.array([[0, 0], [180, 0], [180, 180], [0, 180]], np.float32)
    img = np.full((480, 640), 200, np.uint8)
    H = cv2.getPerspectiveTransform(src, dst)
    warped = cv2.warpPerspective(m, H, (640, 480), borderValue=0)
    mask = cv2.warpPerspective(np.full_like(m, 255), H, (640, 480))
    img[mask > 0] = warped[mask > 0]
    det = ArucoDetector(ArucoParams(enabled=True, dictionary='DICT_4X4_50',
                                    marker_length_m=0.020, fx=f, fy=f, cx=320,
                                    cy=240, mask_margin=0.0))
    found = det.detect(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
    assert [k.id for k in found] == [21]
    assert abs(found[0].tvec[2] - z) < 0.01


# ---- matching markers to bin slots ------------------------------------ #
# Rack front face: 3 x 3 marker spots, 107 mm apart sideways, 61 mm apart
# vertically, in a 'base' frame where the rack face is the plane x = -0.45
def _spots():
    out = {}
    for i in range(9):
        r, c = divmod(i, 3)
        out[i] = np.array([-0.45, 0.107 * (c - 1), 0.328 - 0.061 * r])
    return out


def _camera_45():
    """Camera 0.37 m from the middle marker, looking 45 deg down at it.
    Optical frame: z forward, x right (= base +y facing the rack), y down."""
    target = np.array([-0.45, 0.0, 0.267])
    z = np.array([-np.cos(np.pi / 4), 0.0, -np.sin(np.pi / 4)])
    x = np.array([0.0, 1.0, 0.0])
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x, y, z])
    T[:3, 3] = target - 0.37 * z
    return T


def _seen(T, spots, placed, depth_scale):
    """Marker centres in the camera frame as solvePnP would give them with a
    focal length off by depth_scale (depth wrong, sideways right)."""
    Ti = np.linalg.inv(T)
    out = {}
    for b, mid in placed.items():
        p = Ti[:3, :3] @ spots[b] + Ti[:3, 3]
        p[2] /= depth_scale
        out[mid] = p
    return out


def test_match_exact_focal_length():
    spots, T = _spots(), _camera_45()
    placed = {0: 22, 1: 21, 2: 20, 4: 24, 8: 28}
    found, scale, _ = match_markers(_seen(T, spots, placed, 1.0), T, spots, 0.03)
    assert found == {mid: b for b, mid in placed.items()}
    assert abs(scale - 1.0) < 0.02


def test_match_wrong_focal_length():
    """fx guessed 35 % too big (as with the GUI's rough guess on a wide
    camera): every depth is 35 % off, the fit still puts each marker in its
    bin and recovers the scale."""
    spots, T = _spots(), _camera_45()
    placed = {b: 20 + b for b in range(9)}
    for k in (0.65, 1.35, 1.8):
        found, scale, _ = match_markers(_seen(T, spots, placed, k), T, spots, 0.03)
        assert found == {mid: b for b, mid in placed.items()}, k
        assert abs(scale - k) < 0.03


def test_single_marker_wrong_focal_length():
    spots, T = _spots(), _camera_45()
    found, _, _ = match_markers(_seen(T, spots, {6: 26}, 1.4), T, spots, 0.03)
    assert found == {26: 6}


def test_marker_off_the_rack_is_ignored():
    spots, T = _spots(), _camera_45()
    pts = _seen(T, spots, {4: 24}, 1.0)
    Ti = np.linalg.inv(T)
    stray = np.array([-0.30, 0.25, 0.10])          # well away from the rack
    pts[27] = Ti[:3, :3] @ stray + Ti[:3, 3]
    found, _, _ = match_markers(pts, T, spots, 0.03)
    assert found == {24: 4}


def test_two_markers_same_bin_rejected():
    spots, T = _spots(), _camera_45()
    pts = _seen(T, spots, {4: 24}, 1.0)
    pts[25] = pts[24] + np.array([0.004, 0.0, 0.0])
    found, _, _ = match_markers(pts, T, spots, 0.03)
    assert found == {}
