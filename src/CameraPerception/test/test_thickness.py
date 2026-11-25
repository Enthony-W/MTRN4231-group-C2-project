"""Washer / hex bolt by thickness from (synthetic) RealSense D435 depth.

The depth images are rendered like the wrist camera sees the tray: 1280x720,
D435 colour intrinsics, ~0.37 m above the tray and tilted, 1 mm depth noise
and missing pixels (worse on shiny metal).

Run:  python3 -m pytest test/test_thickness.py -q
"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from fastener_detector.depth_source import (  # noqa: E402
    HttpDepthClient, depth_from_imgmsg)
from fastener_detector.thickness import (  # noqa: E402
    HEX_BOLT, WASHER, DepthFrame, Measurement, ThicknessParams,
    label_from_height, measure_height, verify_detections, verify_label)

W, H = 1280, 720
FX = FY = 910.0
CX, CY = 640.0, 360.0


def _rot_x(deg):
    a = np.radians(deg)
    return np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)],
                     [0, np.sin(a), np.cos(a)]])


def render(parts, dist=0.37, tilt_deg=12.0, noise_mm=1.0, drop=0.05,
           part_drop=0.3, seed=0):
    """Depth (uint16 mm) of a tray at `dist` m along the optical axis,
    tilted by tilt_deg, with parts on it. parts: (kind, x_mm, y_mm, size)
    in tray coordinates (x right, y down in the picture):
      ('washer', x, y, (od_mm, id_mm, thick_mm))
      ('bolt',   x, y, (length_mm, dia_mm))      lying down, along x
      ('block',  x, y, (w_mm, h_mm, thick_mm))
    Returns the DepthFrame and {index: bbox px} for each part."""
    rng = np.random.default_rng(seed)
    R = _rot_x(tilt_deg)                   # tray frame -> camera frame
    n = R @ np.array([0.0, 0.0, -1.0])     # tray normal, towards camera
    origin = np.array([0.0, 0.0, dist])    # tray point on the optical axis
    ex, ey = R @ np.array([1.0, 0, 0]), R @ np.array([0, 1.0, 0])
    vv, uu = np.mgrid[0:H, 0:W]
    ray = np.stack([(uu - CX) / FX, (vv - CY) / FY, np.ones((H, W))], -1)
    t = (origin @ n) / (ray @ n)           # ray hits the tray plane
    hit = ray * t[..., None]
    tx = (hit - origin) @ ex * 1000.0      # tray coordinates, mm
    ty = (hit - origin) @ ey * 1000.0
    height = np.zeros((H, W))
    on_part = np.zeros((H, W), bool)
    boxes = {}
    for i, (kind, px, py, size) in enumerate(parts):
        dx, dy = tx - px, ty - py
        if kind == 'washer':
            od, idia, th = size
            r = np.hypot(dx, dy)
            m = (r <= od / 2) & (r >= idia / 2)
            h = np.where(m, th, 0.0)
            foot = r <= od / 2
        elif kind == 'bolt':
            length, dia = size
            m = (np.abs(dx) <= length / 2) & (np.abs(dy) <= dia / 2)
            h = np.where(m, np.sqrt(np.clip((dia / 2) ** 2 - dy ** 2, 0, None))
                         + dia / 2, 0.0)
            foot = m
        else:
            bw, bh, th = size
            m = (np.abs(dx) <= bw / 2) & (np.abs(dy) <= bh / 2)
            h = np.where(m, th, 0.0)
            foot = m
        height = np.maximum(height, h)
        on_part |= m
        vs, us = np.nonzero(foot)
        boxes[i] = (us.min(), vs.min(), us.max() - us.min() + 1,
                    vs.max() - vs.min() + 1)
    # move each pixel's surface up by its height, along the tray normal
    t2 = (origin @ n + height / 1000.0) / (ray @ n)
    z = ray[..., 2] * t2 * 1000.0
    z += rng.normal(0.0, noise_mm, z.shape)
    z[rng.random(z.shape) < drop] = 0
    z[on_part & (rng.random(z.shape) < part_drop)] = 0
    depth = np.clip(z, 0, 65535).astype(np.uint16)
    return DepthFrame(depth, 0.001, FX, FY, CX, CY), boxes


def classify(frame, box, **kw):
    m = measure_height(frame, box)
    return label_from_height(m.height_mm), m


@pytest.mark.parametrize('thick', [1.5, 2.5, 3.5, 4.5])
def test_washers_measure_thin(thick):
    frame, boxes = render([('washer', 0, 0, (18.0, 8.5, thick))], seed=1)
    label, m = classify(frame, boxes[0])
    assert m.reason == 'ok'
    assert abs(m.height_mm - thick) < 0.8, m
    assert label == WASHER


@pytest.mark.parametrize('length,dia', [(30, 6), (25, 8), (40, 10)])
def test_bolts_lying_down_measure_thick(length, dia):
    frame, boxes = render([('bolt', 10, -20, (length, dia))], seed=2)
    label, m = classify(frame, boxes[0])
    assert m.height_mm >= 6.0 - 0.3, m
    assert label == HEX_BOLT or dia == 6, m      # 6 mm: right at the limit


def test_nut_from_above_is_a_bolt():
    """A hex bolt head / nut seen from above: ~6.5 mm tall block."""
    frame, boxes = render([('block', -30, 15, (12, 12, 6.8))], seed=3)
    label, m = classify(frame, boxes[0])
    assert label == HEX_BOLT, m


def test_straight_down_and_steep_camera():
    for tilt in (0.0, 25.0):
        frame, boxes = render([('washer', 0, 0, (18, 8.5, 2.0)),
                               ('bolt', 40, 0, (30, 8))], tilt_deg=tilt,
                              seed=4)
        assert classify(frame, boxes[0])[0] == WASHER, tilt
        assert classify(frame, boxes[1])[0] == HEX_BOLT, tilt


def test_many_noisy_trials_never_swap():
    """Random positions, noise and dropouts: a washer is never called a
    bolt and the reverse (an unmeasurable one keeps its colour label)."""
    rng = np.random.default_rng(7)
    swaps = 0
    for k in range(25):
        wt = rng.uniform(1.0, 4.5)
        bd = rng.uniform(7.0, 10.0)
        frame, boxes = render(
            [('washer', rng.uniform(-60, 0), rng.uniform(-40, 40),
              (rng.uniform(12, 24), 8.5, wt)),
             ('bolt', rng.uniform(30, 70), rng.uniform(-40, 40),
              (rng.uniform(20, 40), bd))],
            tilt_deg=rng.uniform(0, 20), noise_mm=rng.uniform(0.5, 1.5),
            part_drop=rng.uniform(0.1, 0.5), seed=100 + k)
        lw, _ = classify(frame, boxes[0])
        lb, _ = classify(frame, boxes[1])
        swaps += (lw == HEX_BOLT) + (lb == WASHER)
    assert swaps == 0


def test_box_from_a_smaller_detector_picture():
    """The detector may work on a shrunk copy (max_width): the box is
    scaled up to the depth image."""
    frame, boxes = render([('bolt', 0, 0, (30, 8))], seed=5)
    x, y, w, h = boxes[0]
    small = (x / 2, y / 2, w / 2, h / 2)
    m = measure_height(frame, small, image_size=(W // 2, H // 2))
    assert label_from_height(m.height_mm) == HEX_BOLT, m


def test_no_depth_on_shiny_part_keeps_colour_label():
    frame, boxes = render([('washer', 0, 0, (18, 8.5, 2.0))], part_drop=0.97,
                          seed=6)
    m = measure_height(frame, boxes[0])
    assert m.height_mm is None and 'shiny' in m.reason
    label, note = verify_label(HEX_BOLT, m)
    assert label == HEX_BOLT and note.startswith('kept')


def test_verify_label_decisions():
    p = ThicknessParams()
    ok = Measurement(2.0, 'ok')
    thick = Measurement(8.0, 'ok')
    between = Measurement(5.5, 'ok')
    assert verify_label(WASHER, ok, p)[0] == WASHER
    assert verify_label(HEX_BOLT, ok, p) == (WASHER, 'CHANGED from hex_bolt '
                                             '(2.0 mm thick)')
    assert verify_label(WASHER, thick, p)[0] == HEX_BOLT
    assert verify_label(WASHER, between, p)[0] == WASHER          # kept
    assert verify_label(HEX_BOLT, between, p)[0] == HEX_BOLT      # kept
    assert verify_label('hex_screw', thick, p) == ('hex_screw', 'not checked')
    assert label_from_height(5.0) == WASHER
    assert label_from_height(6.0) == HEX_BOLT
    assert label_from_height(5.5) is None


def _two_parts(seed=11):
    return render([('washer', -40, 0, (18, 8.5, 2.5)),
                   ('bolt', 40, 0, (30, 8))], seed=seed)


def test_verify_detections_fixes_swapped_labels():
    frame, b = _two_parts()
    dets = [{'label': 'hex_bolt', 'score': 0.8, 'bbox': list(b[0])},
            {'label': 'washer', 'score': 0.7, 'bbox': list(b[1])},
            {'label': 'hex_screw', 'score': 0.9, 'bbox': [600, 300, 40, 9]}]
    out, report = verify_detections(dets, frame, (W, H))
    assert [d['label'] for d in out] == [WASHER, HEX_BOLT, 'hex_screw']
    assert out[0]['colour_label'] == HEX_BOLT
    assert len(report) == 2 and report[0]['note'].startswith('CHANGED')
    assert dets[0]['label'] == HEX_BOLT          # input left alone
    # no depth image: nothing changes
    out, report = verify_detections(dets, None, (W, H))
    assert [d['label'] for d in out] == [HEX_BOLT, WASHER, 'hex_screw']
    assert all(r['note'].startswith('kept') for r in report)


def test_depth_from_ros_image_message():
    """realsense2_camera aligned depth: 16UC1 mm, rows padded (step)."""
    from types import SimpleNamespace as NS
    frame, b = _two_parts()
    d = frame.depth
    padded = np.zeros((H, W + 8), np.uint16)
    padded[:, :W] = d
    msg = NS(height=H, width=W, encoding='16UC1', is_bigendian=0,
             step=(W + 8) * 2, data=padded.tobytes())
    info = NS(width=W * 2, k=[FX * 2, 0, CX * 2, 0, FY * 2, CY * 2, 0, 0, 1])
    f = depth_from_imgmsg(msg, info, 0.001, 12.5)
    assert f.depth.shape == (H, W) and np.array_equal(f.depth, d)
    assert abs(f.fx - FX) < 1e-6 and abs(f.cy - CY) < 1e-6   # rescaled
    assert label_from_height(measure_height(f, b[1]).height_mm) == HEX_BOLT
    with pytest.raises(ValueError):
        depth_from_imgmsg(NS(height=1, width=1, encoding='bgr8', step=3,
                             data=b'xxx'))


def test_http_depth_client():
    """Talks to a /depth endpoint like webcam_http_server.py --realsense."""
    import threading
    import cv2
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    frame, b = _two_parts()
    png = cv2.imencode('.png', frame.depth)[1].tobytes()

    class Hd(BaseHTTPRequestHandler):
        def do_GET(self):
            if not self.path.startswith('/depth'):
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('X-Depth-Scale', '0.001')
            for k, v in (('Fx', FX), ('Fy', FY), ('Cx', CX), ('Cy', CY)):
                self.send_header('X-' + k, repr(v))
            self.end_headers()
            self.wfile.write(png)

        def log_message(self, *a):
            pass
    srv = ThreadingHTTPServer(('127.0.0.1', 0), Hd)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        port = srv.server_address[1]
        c = HttpDepthClient(f'http://127.0.0.1:{port}/video')
        assert c.url.endswith('/depth')
        f = c.fetch()
        assert f is not None and f.fx == FX and f.depth.dtype == np.uint16
        assert label_from_height(measure_height(f, b[0]).height_mm) == WASHER
        assert c.fetch() is f                         # reused for a moment
    finally:
        srv.shutdown()
    dead = HttpDepthClient('http://127.0.0.1:9/', timeout_s=0.3)
    assert dead.fetch() is None and dead.error


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
