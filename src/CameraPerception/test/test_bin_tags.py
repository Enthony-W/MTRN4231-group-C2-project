"""Bin ArUco tag helpers (no ROS needed)."""
import cv2
import numpy as np

from fastener_detector.aruco import ArucoDetector, ArucoParams
from fastener_detector.bin_tag_node import parse_tag_types, quat_to_matrix
from fastener_detector.sim_wrist_camera_node import parse_sim_tags


def test_parse_tag_types():
    assert parse_tag_types('20:hex_screw, 21:hex_bolt;22: washer') == {
        20: 'hex_screw', 21: 'hex_bolt', 22: 'washer'}
    assert parse_tag_types('') == {}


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
    det = ArucoDetector(ArucoParams(dictionary='DICT_4X4_50', marker_length_m=0.020,
                                    fx=f, fy=f, cx=320, cy=240))
    found = det.detect(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
    assert [k.id for k in found] == [21]
    assert abs(found[0].tvec[2] - z) < 0.01
