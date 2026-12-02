"""Tray localiser on a synthetic overhead photo: tray centre, the detector's
tray_markers frame (marker 0, x -> 3, y -> 1) and the rack pose."""
import math

import cv2
import numpy as np

from fastener_detector.aruco import Marker
from fastener_detector.tray_localiser_node import (
    DEFAULTS, fit_rigid_2d, locate_tray_in_photo, make_detectors, pick_tray_markers,
    tray_marker_frame)


def rot(yaw):
    return np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])


def draw_marker(img, dictionary, marker_id, centre_xy, to_px, size_m=0.07):
    gen = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
    m = gen(d, marker_id, 200)
    m = cv2.copyMakeBorder(m, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
    h = size_m * 280 / 200 / 2          # half side incl. white border
    c = np.asarray(centre_xy)
    pts = [c + (-h, h), c + (h, h), c + (h, -h), c + (-h, -h)]   # TL TR BR BL (y up)
    dst = np.float32([to_px(p) for p in pts])
    src = np.float32([[0, 0], [280, 0], [280, 280], [0, 280]])
    H = cv2.getPerspectiveTransform(src, dst)
    warped = cv2.warpPerspective(m, H, (img.shape[1], img.shape[0]), borderValue=0)
    mask = cv2.warpPerspective(np.full_like(m, 255), H, (img.shape[1], img.shape[0]))
    img[mask > 0] = cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR)[mask > 0]


def make_scene(tray_c=(-0.48, -0.40), tray_yaw=0.3, rack=(-0.57, -0.03, -1.48), hide='',
               swap=False):
    params = dict(DEFAULTS)
    # camera looking down at an angle: base (x, y) -> pixels via a homography
    s = 900.0
    A = np.array([[0.0, -s, 0.0], [-s, 0.0, 0.0], [0.0, 0.0, 1.0]])
    A[0, 2], A[1, 2] = 0.25 * s, -0.05 * s      # put the work area on the image
    tilt = np.array([[1.0, 0.05, 0.0], [0.02, 1.0, 0.0], [0.00004, 0.00002, 1.0]])
    H = tilt @ A

    def to_px(p):
        v = H @ [p[0], p[1], 1.0]
        return v[:2] / v[2]

    img = np.full((1200, 1300, 3), 235, np.uint8)
    ref = np.reshape(params['reference_xy'], (-1, 2))
    for i, xy in zip(params['reference_ids'], ref):
        draw_marker(img, params['reference_dictionary'], i, xy, to_px)
    # tray markers as the detector expects: 0 BL, 1 TL, 2 TR, 3 BR (from above)
    dx, dy = 0.27 / 2, 0.18 / 2
    local = {0: (-dx, -dy), 1: (-dx, dy), 2: (dx, dy), 3: (dx, -dy)}
    if swap:                                   # stuck in the wrong order
        local[1], local[3] = local[3], local[1]
    R = rot(tray_yaw)
    tray_xy = {i: np.asarray(tray_c) + R @ v for i, v in local.items()}
    for i, xy in tray_xy.items():
        if 'tray' not in hide:
            draw_marker(img, params['tray_dictionary'], i, xy, to_px, 0.05)
    Rr = rot(rack[2])
    rack_local = np.reshape(params['rack_marker_xy'], (-1, 2))
    for i, v in zip(params['rack_ids'], rack_local):
        if 'rack' in hide.split() or f'rack{i}' in hide.split():
            continue
        size = 0.05 if v[1] < 0 else 0.025         # back pair 50 mm, front 25 mm
        draw_marker(img, params['rack_dictionary'], i, np.asarray(rack[:2]) + Rr @ v, to_px, size)
    return img, params, tray_xy


def test_fit_rigid_2d():
    local = [(0.0, 0.0), (0.2, 0.0), (0.0, 0.1)]
    R = rot(0.7)
    table = [tuple(np.array([1.0, -2.0]) + R @ p) for p in local]
    x, y, yaw = fit_rigid_2d(local, table)
    assert abs(x - 1.0) < 1e-9 and abs(y + 2.0) < 1e-9 and abs(yaw - 0.7) < 1e-9


def test_marker_frame_order_check():
    good = {0: (0, 0), 1: (0, 1), 2: (2, 1), 3: (2, 0)}
    f = tray_marker_frame(good)
    assert f['y_ok'] and abs(f['yaw']) < 1e-9 and f['origin'] == (0.0, 0.0)
    mirrored = {0: (0, 0), 1: (0, -1), 2: (2, -1), 3: (2, 0)}
    assert not tray_marker_frame(mirrored)['y_ok']


def test_locate_tray_and_rack_in_photo():
    img, params, tray_xy = make_scene()
    tray, _ = locate_tray_in_photo(img, params, make_detectors(params))
    assert np.allclose(tray['centre'], (-0.48, -0.40), atol=0.004)
    mf = tray['marker_frame']
    assert mf['y_ok']
    assert np.allclose(mf['origin'], tray_xy[0], atol=0.004)
    assert abs(mf['yaw'] - 0.3) < math.radians(1.0)
    rack = tray['rack']
    assert rack is not None and rack['seen'] == [4, 5, 14, 15]
    assert abs(rack['x'] + 0.57) < 0.005 and abs(rack['y'] + 0.03) < 0.005
    assert abs(rack['yaw'] + 1.48) < math.radians(1.5)


def test_rack_missing_still_finds_tray():
    img, params, _ = make_scene()
    params = dict(params, rack_ids=[40, 41])      # not in the picture
    tray, _ = locate_tray_in_photo(img, params, make_detectors(params))
    assert tray['rack'] is None
    assert np.allclose(tray['centre'], (-0.48, -0.40), atol=0.004)


def test_wrong_marker_order_is_flagged():
    img, params, _ = make_scene(swap=True)
    tray, _ = locate_tray_in_photo(img, params, make_detectors(params))
    assert not tray['marker_frame']['y_ok']


def test_tray_hidden_raises():
    import pytest
    img, params, _ = make_scene(hide='tray')
    with pytest.raises(ValueError):
        locate_tray_in_photo(img, params, make_detectors(params))


def test_rack_from_any_two_markers():
    """The panel hides one pair (or one of each): any 2 markers still give the pose."""
    for hidden in ('rack4 rack5', 'rack14 rack15', 'rack4 rack15', 'rack5 rack14 rack15'):
        img, params, _ = make_scene(hide=hidden)
        tray, _ = locate_tray_in_photo(img, params, make_detectors(params))
        rack = tray['rack']
        if hidden.count('rack') >= 3:
            assert rack is None, hidden
            continue
        assert rack is not None, hidden
        assert abs(rack['x'] + 0.57) < 0.006 and abs(rack['y'] + 0.03) < 0.006, (hidden, rack)
        assert abs(rack['yaw'] + 1.48) < math.radians(2.0), (hidden, rack)


def box_marker(marker_id, cx, cy, w, h):
    """A detected marker as a w x h pixel box centred on (cx, cy)."""
    c = np.float32([[cx - w / 2, cy - h / 2], [cx + w / 2, cy - h / 2],
                    [cx + w / 2, cy + h / 2], [cx - w / 2, cy + h / 2]])
    return Marker(marker_id, c, 'DICT_ARUCO_ORIGINAL')


def test_border_strip_read_as_marker_0_is_ignored():
    """The lab's overhead camera read the tray's black border as a second
    marker 0 (57 x 192 mm next to the real 47 mm squares): the real one is used."""
    real = [box_marker(0, 160, 456, 47, 47), box_marker(1, 95, 287, 47, 48),
            box_marker(2, 350, 188, 47, 47), box_marker(3, 416, 358, 48, 47)]
    strip = box_marker(0, 223, 235, 192, 57)
    for found in (real + [strip], [strip] + real):      # either order
        seen = pick_tray_markers(found, [0, 1, 2, 3])
        assert sorted(seen) == [0, 1, 2, 3]
        assert seen[0].center == (160.0, 456.0)


def test_square_look_alike_of_the_wrong_size_is_ignored():
    real = [box_marker(i, 100 + 200 * i, 100, 50, 50) for i in range(4)]
    big = box_marker(0, 500, 400, 130, 130)
    seen = pick_tray_markers(real + [big], [0, 1, 2, 3])
    assert seen[0].center == (100.0, 100.0)


def test_only_tray_ids_are_kept_and_missing_ones_stay_missing():
    found = [box_marker(0, 100, 100, 50, 50), box_marker(7, 300, 100, 50, 50),
             box_marker(2, 500, 100, 50, 50)]
    assert sorted(pick_tray_markers(found, [0, 1, 2, 3])) == [0, 2]
    assert pick_tray_markers([], [0, 1, 2, 3]) == {}
