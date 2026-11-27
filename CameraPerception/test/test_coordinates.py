"""Coordinate maths against known geometry (no cameras, no ROS)."""
import math

import cv2
import numpy as np
import pytest

from fastener_detector.coordinates import (
    GlobalMapper, Piece, RefMarker, TargetSelector, TrayMarkers, TrayPose, apply_h,
    full_quad, local_h_from_markers, parse_ids, parse_ref_markers,
    base_marker_refs, pick_quaternion, ref_marker_corners,
    spacing_from_centres, tray_pose_from_markers, wrap180)


class FakeMarker:
    def __init__(self, mid, corners):
        self.id = mid
        self.corners = np.asarray(corners, np.float64)

    @property
    def center(self):
        c = self.corners.mean(axis=0)
        return float(c[0]), float(c[1])


def camera2_h():
    """global mm -> camera 2 pixels: an oblique view of the table."""
    g = np.array([[-900, -50], [-50, -50], [-50, -650], [-900, -650]],
                 np.float32)
    px = np.array([[180, 120], [1150, 90], [1240, 690], [60, 650]],
                  np.float32)
    return cv2.getPerspectiveTransform(g, px)


REFS = parse_ref_markers('10,-100,-100,0; 11,-850,-100,90; 12,-850,-600; '
                         '13,-100,-600,0')
SIZE = 50.0


def visible_markers(Hg2p, ids):
    return [FakeMarker(i, apply_h(Hg2p, ref_marker_corners(REFS[i], SIZE)))
            for i in ids]


def test_parse():
    assert REFS[11].yaw == 90 and REFS[12].yaw == 0
    assert REFS[13].x == -100 and REFS[13].y == -600
    with pytest.raises(ValueError):
        parse_ref_markers('1,2')


@pytest.mark.parametrize('ids', [[10], [10, 12], [10, 11, 12, 13]])
def test_global_mapper(ids):
    Hg2p = camera2_h()
    gm = GlobalMapper(REFS, SIZE)
    H = gm.update(visible_markers(Hg2p, ids))
    assert H is not None
    pts = np.array([[-400, -300], [-800, -550], [-150, -120]], float)
    back = apply_h(H, apply_h(Hg2p, pts))
    # one marker extrapolates; still sub-mm with perfect corners
    assert np.abs(back - pts).max() < 0.5


def test_mapper_centres_need_four():
    gm = GlobalMapper(REFS, 0.0)
    assert gm.update(visible_markers(camera2_h(), [10, 11, 12])) is None
    assert gm.update(visible_markers(camera2_h(), [10, 11, 12, 13])) \
        is not None


def _order(p):
    from fastener_detector.work_area import _order_corners
    return _order_corners(np.asarray(p, np.float32))


TM = TrayMarkers((0, 1, 2, 3), 280.0, 190.0, 30.0)


def tablet_markers(l2px, tm=TM, ids=(0, 1, 2, 3)):
    """Tablet markers seen through local-mm -> pixel homography l2px
    (stuck on upright: printed top towards local +y)."""
    loc = tm.local_centres()
    h = tm.size / 2
    out = []
    for i in ids:
        x, y = loc[i]
        c = [(x - h, y + h), (x + h, y + h), (x + h, y - h), (x - h, y - h)]
        out.append(FakeMarker(i, apply_h(l2px, c)))
    return out


def l2g(pose):
    t = math.radians(pose.angle)
    return np.array([[math.cos(t), -math.sin(t), pose.ox],
                     [math.sin(t), math.cos(t), pose.oy], [0, 0, 1]])


@pytest.mark.parametrize('true_angle', [0.0, 20.0, -35.0, 160.0, -120.0])
@pytest.mark.parametrize('ids', [(0, 1, 2, 3), (0, 2), (1, 3), (0, 1, 3)])
def test_tray_pose_from_markers(true_angle, ids):
    Hg2p = camera2_h()
    H = GlobalMapper(REFS, SIZE).update(visible_markers(Hg2p, [10, 12]))
    truth = TrayPose(-600.0, -480.0, true_angle, TM.dx, TM.dy)
    seen = tablet_markers(Hg2p @ l2g(truth), ids=ids)
    pose = tray_pose_from_markers(seen, TM, H)
    assert abs(pose.ox - truth.ox) < 0.5 and abs(pose.oy - truth.oy) < 0.5
    assert abs(wrap180(pose.angle - true_angle)) < 0.1
    assert pose.fit_error < 0.5
    # one marker is not enough
    assert tray_pose_from_markers(seen[:1], TM, H) is None


def test_wrong_spacing_shows_as_fit_error():
    Hg2p = camera2_h()
    H = GlobalMapper(REFS, SIZE).update(visible_markers(Hg2p, [10, 12]))
    truth = TrayPose(-600.0, -480.0, 15.0, TM.dx, TM.dy)
    seen = tablet_markers(Hg2p @ l2g(truth))
    wrong = TrayMarkers(TM.ids, TM.dx + 20, TM.dy, TM.size)
    assert tray_pose_from_markers(seen, wrong, H).fit_error > 5


def camera1_h(tilt=3.0):
    """tray-local mm -> camera 1 pixels: top-down, screen up = local +y,
    slightly rotated and keystoned."""
    loc = np.array([[0, 0], [TM.dx, 0], [TM.dx, TM.dy], [0, TM.dy]],
                   np.float32)
    s, c, t = 3.0, np.array([640, 360]), math.radians(tilt)
    px = []
    for x, y in loc:
        v = np.array([x - TM.dx / 2, -(y - TM.dy / 2)]) * s
        px.append(c + [v[0] * math.cos(t) - v[1] * math.sin(t),
                       v[0] * math.sin(t) + v[1] * math.cos(t)])
    px = np.array(px, np.float32)
    px[2] += (6, -4)
    return cv2.getPerspectiveTransform(loc, px)


@pytest.mark.parametrize('ids,size', [((0, 1, 2, 3), 0.0),
                                      ((0, 1, 2, 3), 30.0),
                                      ((0, 2, 3), 30.0), ((2,), 30.0)])
def test_local_and_global_coordinates(ids, size):
    tm = TrayMarkers(TM.ids, TM.dx, TM.dy, size)
    Hl2p = camera1_h()
    seen = tablet_markers(Hl2p, TrayMarkers(TM.ids, TM.dx, TM.dy, 30.0), ids)
    H, got_ids = local_h_from_markers(seen, tm)
    assert H is not None and got_ids == sorted(ids)
    parts = np.array([[40, 30], [150, 100], [260, 170], [-10, 50]], float)
    got = apply_h(H, apply_h(Hl2p, parts))
    assert np.abs(got - parts).max() < 0.5
    tray = TrayPose(-600.0, -480.0, 25.0, TM.dx, TM.dy)
    gx, gy = tray.to_global(*got[1])
    t = math.radians(25)
    exp = tray.origin + np.array([[math.cos(t), -math.sin(t)],
                                  [math.sin(t), math.cos(t)]]) @ parts[1]
    assert abs(gx - exp[0]) < 0.6 and abs(gy - exp[1]) < 0.6


def test_local_needs_all_four_without_size():
    seen = tablet_markers(camera1_h(), ids=(0, 1, 3))
    H, ids = local_h_from_markers(seen, TrayMarkers(TM.ids, TM.dx, TM.dy))
    assert H is None and ids == [0, 1, 3]


def test_parse_ids_and_pose_dict():
    assert parse_ids('0, 1,2,3') == (0, 1, 2, 3)
    with pytest.raises(ValueError):
        parse_ids('0,1,2')
    p = TrayPose(-600.0, -480.0, 25.0, 280.0, 190.0, 0.3, (0, 2),
                 (-500.0, -400.0))
    q = TrayPose.from_dict(p.to_dict())
    assert np.allclose(q.corners(), p.corners(), atol=0.1)
    assert q.white_center == (-500.0, -400.0)


def test_full_quad_from_clipped_polygon():
    true = np.array([[-40, 100], [700, 60], [740, 520], [-20, 560]],
                    np.float64)
    # what the finder sees in a 640x480 image: clipped polygon
    img = np.zeros((480, 640), np.uint8)
    cv2.fillConvexPoly(img, np.round(true).astype(np.int32), 255)
    cs, _ = cv2.findContours(img, cv2.RETR_EXTERNAL,
                             cv2.CHAIN_APPROX_SIMPLE)
    poly = cv2.approxPolyDP(cs[0], 2, True).reshape(-1, 2)
    q = full_quad(poly, img.shape)
    # only 2 real tray edges are visible here -> cannot rebuild
    assert q is None
    # a whole tray in view: its 4 corners as they are
    whole = np.array([[60, 40], [600, 60], [580, 440], [40, 420]], float)
    assert np.abs(full_quad(whole, img.shape) - _order(whole)).max() < 1e-3
    # one corner cut off by the bottom edge: all 4 tray edges still partly
    # visible -> the hidden corner is rebuilt
    true2 = np.array([[60, 40], [600, 60], [630, 520], [40, 420]], float)
    img[:] = 0
    cv2.fillConvexPoly(img, np.round(true2).astype(np.int32), 255)
    cs, _ = cv2.findContours(img, cv2.RETR_EXTERNAL,
                             cv2.CHAIN_APPROX_SIMPLE)
    poly = cv2.approxPolyDP(cs[0], 2, True).reshape(-1, 2)
    q = full_quad(poly, img.shape)
    assert q is not None
    assert np.abs(q - _order(true2)).max() < 4


def test_selector_priority_and_stickiness():
    sel = TargetSelector()
    w = Piece('washer', 0.9, (10, 10), glob=(-100, -100))
    b1 = Piece('hex_bolt', 0.9, (50, 50), glob=(-300, -300))
    b2 = Piece('hex_bolt', 0.9, (90, 20), glob=(-200, -150))   # nearer base
    assert sel.select([w, b1, b2]) is b2
    # b2 jitters by 3 mm and a nearer bolt appears: keep b2
    b2j = Piece('hex_bolt', 0.9, (92, 21), glob=(-198, -149))
    b3 = Piece('hex_bolt', 0.9, (95, 120), glob=(-100, -90))
    assert sel.select([w, b1, b2j, b3]) is b2j
    # a screw shows up: screws come first
    s = Piece('hex_screw', 0.8, (200, 100), glob=(-500, -400))
    assert sel.select([w, b1, b2j, s]) is s
    # target picked up -> next screw / bolt
    assert sel.select([w, b1, b3]) is b3
    assert sel.select([]) is None


def test_pick_quaternion_points_down():
    x, y, z, w = pick_quaternion(30.0)
    assert abs(x * x + y * y + z * z + w * w - 1) < 1e-9
    # rotate tool z-axis (0,0,1) by q -> should be (0,0,-1)
    q = np.array([w, x, y, z])
    v = np.array([0, 0, 0, 1.0])

    def mul(a, b):
        return np.array([
            a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]])
    r = mul(mul(q, v), q * np.array([1, -1, -1, -1]))
    assert np.allclose(r[1:], [0, 0, -1], atol=1e-9)


# ---------------------------------------------------------------------- #
# Base-marker mode: marker 10 at the robot base = (0, 0), axes from the
# camera picture (up = +x, left = +y, right = -y, down = -x)
# ---------------------------------------------------------------------- #
def _camera_over_table(cam_rot_deg):
    """table mm (any frame, marker at (0,0)) -> pixels: camera 2 looking
    down at a slight slant, turned cam_rot_deg relative to the table."""
    # 0.9 px/mm, picture centre (640, 360), then a mild perspective tilt
    t = math.radians(cam_rot_deg)
    c, s = math.cos(t), math.sin(t)
    A = np.array([[0.9 * c, 0.9 * s, 640.0],
                  [0.9 * s, -0.9 * c, 360.0],   # table y up -> picture up
                  [0.00004, 0.00010, 1.0]])
    return A


def _base_marker(Ht2p, yaw):
    ref = RefMarker(10, 0.0, 0.0, yaw)
    return FakeMarker(10, apply_h(Ht2p, ref_marker_corners(ref, SIZE)))


@pytest.mark.parametrize('cam_rot', [0.0, 30.0, -115.0])
@pytest.mark.parametrize('marker_yaw', [0.0, 90.0, 137.0])
def test_base_marker_axes_follow_picture(cam_rot, marker_yaw):
    Ht2p = _camera_over_table(cam_rot)
    gm = GlobalMapper(base_marker_refs(10), SIZE, image_axes_id=10)
    H = gm.update([_base_marker(Ht2p, marker_yaw)])
    assert H is not None
    centre = apply_h(Ht2p, [(0.0, 0.0)])[0]
    g = apply_h(H, [centre,
                    centre + (0, -50),     # up in picture
                    centre + (50, 0),      # right
                    centre + (0, 50),      # down
                    centre + (-50, 0)])    # left
    assert np.abs(g[0]).max() < 0.5                      # marker = (0, 0)
    up, right, down, left = g[1:]
    assert up[0] > 40 and abs(up[1]) < 1.0               # +x
    assert down[0] < -40 and abs(down[1]) < 5.0          # -x
    assert right[1] < -40 and abs(right[0]) < 5.0        # -y
    assert left[1] > 40 and abs(left[0]) < 5.0           # +y
    # still a true-scale (rigid) map: distances on the table are kept
    a, b = (-300.0, -200.0), (-650.0, -480.0)
    ga, gb = apply_h(H, apply_h(Ht2p, [a, b]))
    assert abs(np.linalg.norm(ga - gb) - math.dist(a, b)) < 1.0


def test_base_marker_ignores_marker_rotation():
    Ht2p = _camera_over_table(20.0)
    Hs = []
    for yaw in (0.0, 63.0, 180.0):
        gm = GlobalMapper(base_marker_refs(10), SIZE, image_axes_id=10)
        Hs.append(gm.update([_base_marker(Ht2p, yaw)]))
    pts = apply_h(Ht2p, [(-400.0, -250.0), (-120.0, -600.0)])
    out = [apply_h(H, pts) for H in Hs]
    assert np.abs(out[0] - out[1]).max() < 0.5
    assert np.abs(out[0] - out[2]).max() < 0.5


def test_base_marker_params():
    from fastener_detector.locator import ref_markers_from
    cfg = {'base_marker_id': 10, 'ref_markers': '11,1,2'}
    refs, axes = ref_markers_from(cfg.get)
    assert axes == 10 and list(refs) == [10] and refs[10].x == 0.0
    cfg['base_marker_id'] = -1
    refs, axes = ref_markers_from(cfg.get)
    assert axes is None and list(refs) == [11]


# ---------------------------------------------------------------------- #
# End to end: camera 2 measures tray markers 0-3 (spacing NOT configured),
# camera 1 picks one part and converts tray-local -> global
# ---------------------------------------------------------------------- #
def _camera2_base_view(k=0.8, p=0.00025, q=-0.00015):
    """global mm -> camera 2 pixels. Base marker 10 at the picture centre;
    up = +x, left = +y; a perspective tilt that keeps directions at the
    marker exact (so the true global frame is known exactly)."""
    A = np.array([[0.0, -k, 640.0], [-k, 0.0, 360.0], [0.0, 0.0, 1.0]])
    T, Ti = np.eye(3), np.eye(3)
    T[:2, 2], Ti[:2, 2] = (640.0, 360.0), (-640.0, -360.0)
    P = np.eye(3)
    P[2, :2] = (p, q)
    return T @ P @ Ti @ A


class _NoWorkArea:
    def update(self, frame):
        return None


def _det(label, px, box=None):
    from fastener_detector.classifier import Detection
    x, y = px
    return Detection(label, 0.9, (int(x) - 10, int(y) - 10, 20, 20),
                     np.zeros((0, 1, 2), np.int32),
                     None if box is None else np.asarray(box, np.float64))


@pytest.mark.parametrize('tray_angle', [15.0, -160.0])
def test_end_to_end_camera2_measures_tray_and_camera1_target(tray_angle):
    from fastener_detector.locator import PartLocator, TrayLocator
    params = {'base_marker_id': 10, 'ref_markers': '',
              'ref_marker_size_mm': 50.0, 'tray_marker_ids': '0,1,2,3',
              'tray_marker_spacing_x_mm': 0.0,
              'tray_marker_spacing_y_mm': 0.0, 'tray_marker_size_mm': 0.0}
    true = TrayPose(-180.0, -220.0, tray_angle, TM.dx, TM.dy)
    Hg2p = _camera2_base_view()
    frame = np.zeros((720, 1280, 3), np.uint8)
    # camera 2: base marker + tablet markers 0-3 (warped quadrilateral)
    cam2 = [FakeMarker(10, apply_h(Hg2p, ref_marker_corners(
        RefMarker(10, 0.0, 0.0, 33.0), 50.0)))]
    h = 15.0
    for mid, (lx, ly) in TM.local_centres().items():
        loc = [(lx - h, ly + h), (lx + h, ly + h), (lx + h, ly - h),
               (lx - h, ly - h)]
        cam2.append(FakeMarker(mid, apply_h(
            Hg2p, [true.to_global(*v) for v in loc])))
    tray_loc = TrayLocator(params.get)
    for _ in range(3):
        out2 = tray_loc.update(frame, cam2, _NoWorkArea())
    assert out2['tray_status'] == 'ok', out2
    # each marker centre measured in global mm
    for mid, (lx, ly) in TM.local_centres().items():
        got = out2['tray_marker_centres_mm'][str(mid)]
        assert np.allclose(got, true.to_global(lx, ly), atol=1.0)
    # spacing measured although the config says 0
    assert np.allclose(out2['tray_spacing_mm'], [TM.dx, TM.dy], atol=1.0)
    pose = tray_loc.pose
    assert abs(wrap180(pose.angle - tray_angle)) < 0.3
    assert pose.to_dict()['marker_centres_mm']['3']

    # camera 1: tablet markers + a washer (nearest), a bolt and a screw
    Hl2p = camera1_h()
    cam1 = tablet_markers(Hl2p, TrayMarkers(TM.ids, TM.dx, TM.dy, 30.0))
    screw_local = (200.0, 120.0)
    sp = apply_h(Hl2p, [screw_local])[0]
    box = apply_h(Hl2p, [(170, 115), (230, 115), (230, 125), (170, 125)])
    dets = [_det('washer', apply_h(Hl2p, [(20.0, 20.0)])[0]),
            _det('hex_bolt', apply_h(Hl2p, [(60.0, 150.0)])[0]),
            _det('hex_screw', sp, box)]
    part_loc = PartLocator(params.get, lambda: tray_loc.pose)
    out1 = part_loc.update(frame, dets, cam1)
    t = out1['target']
    assert out1['status'].startswith('ok'), out1['status']
    assert t['label'] == 'hex_screw'                    # screw first
    assert np.allclose(t['local_mm'], screw_local, atol=1.5)
    assert np.allclose(t['global_mm'], true.to_global(*screw_local),
                       atol=2.0)
    assert out1['remaining'] == {'hex_screw': 1, 'hex_bolt': 1, 'washer': 1}


def test_spacing_from_centres_partial():
    c = {0: (0, 0), 3: (280, 0), 1: (0, 190)}
    assert spacing_from_centres(c, (0, 1, 2, 3)) == (280.0, 190.0)
    assert spacing_from_centres({0: (0, 0)}, (0, 1, 2, 3)) == (None, None)
