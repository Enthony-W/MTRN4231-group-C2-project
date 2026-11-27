"""Synthetic-image tests for the classical classifier (no ROS needed).

Run:  python3 -m pytest test/test_classifier.py -q
"""
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from fastener_detector.classifier import (  # noqa: E402
    FastenerClassifier, ClassifierParams, HEX_BOLT, HEX_SCREW, WASHER,
    HEX_HEAD_TOP, OTHER)


def side_view_polygon(head_len=40, head_w=70, shank_len=220, shank_w=40,
                      thread_from=0.0, pitch=7, depth=4):
    """Outline of a bolt/screw seen from the side, head on the left.

    thread_from: fraction of the shank (measured from the head) where the
    thread starts. 0 -> fully threaded (screw), 0.5 -> half threaded (bolt).
    """
    top, bot = [], []
    x0 = head_len
    t_start = x0 + thread_from * shank_len
    xs = np.arange(x0, x0 + shank_len + 1, 1.0)
    for x in xs:
        if x >= t_start:
            ph = ((x - t_start) % pitch) / pitch
            tri = 1 - abs(2 * ph - 1)                 # 0..1 triangle wave
            ph2 = ((x - t_start + pitch / 2) % pitch) / pitch
            tri2 = 1 - abs(2 * ph2 - 1)
            top.append((x, -shank_w / 2 + depth * tri))
            bot.append((x, shank_w / 2 - depth * tri2))
        else:
            top.append((x, -shank_w / 2))
            bot.append((x, shank_w / 2))
    pts = [(0, -head_w / 2), (head_len, -head_w / 2)] + top + \
        bot[::-1] + [(head_len, head_w / 2), (0, head_w / 2)]
    return np.array(pts, np.float64)


def place(img, poly, cx, cy, angle_deg, colour=40):
    t = np.deg2rad(angle_deg)
    R = np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])
    p = poly - poly.mean(axis=0)
    p = p @ R.T + (cx, cy)
    cv2.fillPoly(img, [np.round(p).astype(np.int32)], colour, cv2.LINE_AA)


def hexagon(cx, cy, r, rot=0.0):
    a = np.deg2rad(rot) + np.arange(6) * np.pi / 3
    return np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], 1).astype(np.int32)


def make_scene(angle):
    img = np.full((720, 1280), 220, np.uint8)
    place(img, side_view_polygon(thread_from=0.0), 300, 200, angle)    # screw
    place(img, side_view_polygon(thread_from=0.55), 300, 520, -angle)  # bolt
    cv2.circle(img, (700, 200), 70, 40, -1, cv2.LINE_AA)               # washer
    cv2.circle(img, (700, 200), 32, 220, -1, cv2.LINE_AA)
    cv2.ellipse(img, (700, 520), (75, 55), angle, 0, 360, 40, -1)      # tilted
    cv2.ellipse(img, (700, 520), (34, 25), angle, 0, 360, 220, -1)
    cv2.fillPoly(img, [hexagon(1000, 200, 70, angle)], 40)             # nut
    cv2.circle(img, (1000, 200), 30, 220, -1)
    cv2.fillPoly(img, [hexagon(1000, 520, 70, angle)], 40)             # top view
    noise = np.random.default_rng(0).normal(0, 4, img.shape)
    img = np.clip(img + noise, 0, 255).astype(np.uint8)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def label_at(dets, x, y):
    for d in dets:
        if cv2.pointPolygonTest(d.contour, (float(x), float(y)), False) >= 0:
            return d
    return None


def test_scene_all_angles():
    clf = FastenerClassifier(ClassifierParams(show_other=True, mode='thread'))
    for angle in (0, 17, 45, 90, 133, 180, 250):
        dets = clf.detect(make_scene(angle))
        got = {k: label_at(dets, *xy) for k, xy in {
            'screw': (300, 200), 'bolt': (300, 520), 'washer': (700, 200),
            'washer_tilt': (700, 520), 'top': (1000, 520)}.items()}
        assert got['screw'] and got['screw'].label == HEX_SCREW, (angle, got['screw'] and got['screw'].info)
        assert got['bolt'] and got['bolt'].label == HEX_BOLT, (angle, got['bolt'] and got['bolt'].info)
        assert got['washer'].label == WASHER, angle
        assert got['washer_tilt'].label == WASHER, angle
        assert got['top'].label == HEX_HEAD_TOP, (angle, got['top'].info)
        # nut: centre is a hole, test a point on the body instead
        nut = label_at(dets, 1000 + 50, 200)
        assert nut is not None and nut.label == OTHER, (angle, nut and nut.label, nut and nut.info)


def test_light_parts_on_dark_background():
    img = 255 - make_scene(30)
    dets = FastenerClassifier(ClassifierParams(mode='thread')).detect(img)
    labels = sorted(d.label for d in dets)
    assert labels.count(WASHER) == 2 and HEX_SCREW in labels and HEX_BOLT in labels, labels


def make_paper_scene(angle, h=1280, w=720, seed=0):
    """Shape mode: lined paper with a shadow, two long cap screws,
    two nyloc nuts (dark middle) and a washer (paper visible in the hole)."""
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:h, 0:w]
    shade = 185 - 45 * (xx / w) * (1 - yy / h)       # soft shadow
    img = np.dstack([shade + 6, shade + 3, shade]).astype(np.float64)
    for y0 in range(40, h, 64):                    # blue ruled lines
        y1 = y0 + int(0.15 * w)
        cv2.line(img, (0, y0), (w, y1), (175, 135, 115), 2)
    lined = img.copy()
    def bar(cx, cy, length, width, ang):
        box = cv2.boxPoints(((cx, cy), (length, width), ang)).astype(np.int32)
        cv2.fillPoly(img, [box], (70, 70, 70))
        cv2.circle(img, tuple(np.int32(cv2.boxPoints(((cx, cy), (length, width), ang))[[0, 1]].mean(0))),
                   int(width * 0.8), (60, 60, 60), -1)
    bar(500, 300, 420, 30, 80 + angle)
    bar(330, 640, 400, 28, 35 + angle)
    for cx, cy in ((230, 270), (200, 1000)):        # nyloc nuts
        cv2.fillPoly(img, [hexagon(cx, cy, 55, angle)], (95, 95, 95))
        cv2.circle(img, (cx, cy), 28, (45, 45, 45), -1)
    cv2.ellipse(img, (520, 1000), (70, 55), angle, 0, 360, (130, 130, 130), -1)
    hole = np.zeros(img.shape[:2], np.uint8)        # paper shows through
    cv2.ellipse(hole, (520, 1000), (34, 26), angle, 0, 360, 255, -1)
    img[hole > 0] = lined[hole > 0]
    img += rng.normal(0, 4, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def test_shape_mode_on_lined_paper():
    clf = FastenerClassifier(ClassifierParams())       # mode='shape'
    for angle in (0, 20, 45, 70):
        dets = clf.detect(make_paper_scene(angle))
        labels = sorted(d.label for d in dets)
        assert labels == sorted([HEX_SCREW, HEX_SCREW, HEX_BOLT, HEX_BOLT,
                                 WASHER]), (angle, labels)


if __name__ == '__main__':
    test_scene_all_angles()
    test_light_parts_on_dark_background()
    test_shape_mode_on_lined_paper()
    from fastener_detector.classifier import draw_detections
    clf = FastenerClassifier(ClassifierParams())
    sc = make_paper_scene(20)
    cv2.imwrite('synthetic_paper.png', draw_detections(sc, clf.detect(sc)))
    clf = FastenerClassifier(ClassifierParams(show_other=True, mode='thread'))
    sc = make_scene(17)
    cv2.imwrite('synthetic_result.png', draw_detections(sc, clf.detect(sc)))
    print('all tests passed')


def make_crowded_scene(seed=1, h=1280, w=720):
    """Many small nuts and washers close together, some touching."""
    rng = np.random.default_rng(seed)
    img = np.full((h, w, 3), (196, 192, 190), np.float64)
    for y0 in range(30, h, 48):
        cv2.line(img, (0, y0), (w, y0 + 40), (178, 138, 118), 2)
    lined = img.copy()

    def nut(cx, cy, r):
        cv2.fillPoly(img, [hexagon(cx, cy, r, 10)], (100, 100, 100))
        cv2.circle(img, (cx, cy), int(r * 0.45), (40, 40, 40), -1)

    def washer(cx, cy, r):
        cv2.circle(img, (cx, cy), r, (120, 120, 120), -1)
        hole = np.zeros((h, w), np.uint8)
        cv2.circle(hole, (cx, cy), int(r * 0.45), 255, -1)
        img[hole > 0] = lined[hole > 0]

    # two nuts touching
    nut(200, 300, 40)
    nut(276, 300, 40)
    # a row of small parts with small gaps
    nut(150, 600, 18)
    washer(192, 600, 18)
    nut(234, 600, 18)
    # a washer with a nut lying against it
    washer(480, 500, 70)
    nut(560, 590, 34)
    # loose ones
    washer(500, 900, 30)
    nut(250, 950, 25)
    img += rng.normal(0, 3, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def test_crowded_parts_stay_separate():
    dets = FastenerClassifier(ClassifierParams()).detect(make_crowded_scene())
    labels = sorted(d.label for d in dets)
    assert labels.count(HEX_BOLT) == 6, labels
    assert labels.count(WASHER) == 3, labels


def paste_marker(img, marker_id, cx, cy, side, dict_name='DICT_4X4_50',
                 tilt=0.0):
    """Print an ArUco marker (with its white border) onto the image."""
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    if hasattr(cv2.aruco, 'generateImageMarker'):
        m = cv2.aruco.generateImageMarker(d, marker_id, 200)
    else:
        m = cv2.aruco.drawMarker(d, marker_id, 200)
    m = cv2.copyMakeBorder(m, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
    m = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
    n = m.shape[0]
    src = np.float32([[0, 0], [n, 0], [n, n], [0, n]])
    s = side / 2.0
    dst = np.float32([[cx - s * (1 - tilt), cy - s], [cx + s * (1 - tilt), cy - s],
                      [cx + s, cy + s], [cx - s, cy + s]])
    H = cv2.getPerspectiveTransform(src, dst)
    warped = cv2.warpPerspective(m, H, (img.shape[1], img.shape[0]))
    area = cv2.warpPerspective(np.full((n, n), 255, np.uint8), H,
                               (img.shape[1], img.shape[0]))
    img[area > 0] = warped[area > 0]
    return img


def test_aruco_markers_found_and_not_counted_as_parts():
    from fastener_detector.aruco import ArucoDetector, ArucoParams
    img = make_crowded_scene()
    paste_marker(img, 7, 150, 120, 150)
    paste_marker(img, 23, 560, 1120, 160, tilt=0.25)
    for dictionary in ('DICT_4X4_50', 'auto'):
        ar = ArucoDetector(ArucoParams(dictionary=dictionary,
                                       marker_length_m=0.05))
        for _ in range(8):          # auto tries one family per check
            markers = ar.detect(img)
            if markers:
                break
        assert sorted(m.id for m in markers) == [7, 23], dictionary
        assert all(m.tvec is not None and m.tvec[2] > 0 for m in markers)
    dets = FastenerClassifier(ClassifierParams()).detect(
        img, exclude=ar.marker_mask(img.shape, markers))
    labels = sorted(d.label for d in dets)
    assert labels.count(HEX_BOLT) == 6, labels
    assert labels.count(WASHER) == 3, labels
    assert labels.count(HEX_SCREW) == 0, labels
    # and without masking, the black squares would be mistaken for parts
    plain = FastenerClassifier(ClassifierParams()).detect(img)
    assert len(plain) > len(dets)


def make_touching_screws_scene(h=1280, w=720):
    """White paper, a screw lying against a washer, a nut and a lone
    screw."""
    rng = np.random.default_rng(3)
    img = np.full((h, w, 3), 200, np.float64)
    paper = img.copy()

    def screw(x0, y0, x1, y1, width=14):
        cv2.line(img, (x0, y0), (x1, y1), (120, 120, 120), width)
        for t in np.linspace(0.35, 1.0, 24):            # thread texture
            px, py = int(x0 + (x1 - x0) * t), int(y0 + (y1 - y0) * t)
            cv2.circle(img, (px, py), width // 2, (70, 70, 70), 1)
        cv2.circle(img, (x0, y0), int(width * 0.8), (90, 90, 90), -1)

    def nut(cx, cy, r):
        cv2.fillPoly(img, [hexagon(cx, cy, r, 0)], (95, 95, 95))
        cv2.circle(img, (cx, cy), int(r * 0.45), (40, 40, 40), -1)

    def washer(cx, cy, r):
        cv2.circle(img, (cx, cy), r, (110, 110, 110), -1)
        hole = np.zeros((h, w), np.uint8)
        cv2.circle(hole, (cx, cy), int(r * 0.45), 255, -1)
        img[hole > 0] = paper[hole > 0]

    washer(250, 320, 60)
    screw(120, 470, 290, 400)            # lies against the washer's rim
    nut(560, 640, 32)                    # a nut on its own
    screw(200, 1000, 520, 900)
    img += rng.normal(0, 3, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def test_screws_touching_other_parts():
    dets = FastenerClassifier(ClassifierParams()).detect(
        make_touching_screws_scene())
    labels = sorted(d.label for d in dets)
    assert labels.count(HEX_SCREW) == 2, labels
    assert labels.count(WASHER) == 1, labels
    assert labels.count(HEX_BOLT) == 1, labels
