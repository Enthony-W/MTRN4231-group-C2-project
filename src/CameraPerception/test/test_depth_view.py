"""Depth view for the control panel (depth_view.py): the wrist depth,
coloured by height above the tray, with the chosen part highlighted.

Run:  python3 -m pytest test/test_depth_view.py -q
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.dirname(__file__))
from test_thickness import render  # noqa: E402
from fastener_detector.depth_view import (  # noqa: E402
    HIGHLIGHT, ViewParams, ViewPart, height_map, match_target, placeholder,
    render_depth_view)
from fastener_detector.thickness import measure_height  # noqa: E402

PARTS = [('washer', -40, 0, (18.0, 8.5, 2.0)),
         ('block', 40, 0, (13.0, 13.0, 6.0)),      # nut seen from above
         ('bolt', 0, 40, (40.0, 6.0))]


def _scene():
    frame, boxes = render(PARTS, seed=3)
    labels = ['washer', 'hex_bolt', 'hex_screw']
    parts = []
    for i, label in enumerate(labels):
        m = measure_height(frame, boxes[i])
        parts.append(ViewPart(label, tuple(float(v) for v in boxes[i]),
                              m.height_mm if label != 'hex_screw' else None,
                              m.reason, (PARTS[i][1], PARTS[i][2])))
    return frame, parts


def test_height_map_tray_flat_parts_raised():
    frame, boxes = render(PARTS, seed=3)
    h, note = height_map(frame)
    assert h is not None, note
    x, y, w, bh = boxes[1]
    tray = np.nanmedian(h[20:120, 20:200])
    nut = np.nanpercentile(h[y + bh // 4:y + 3 * bh // 4,
                             x + w // 4:x + 3 * w // 4], 70)
    assert abs(tray) < 1.0
    assert 4.5 < nut < 7.5


def test_match_target_is_just_the_closest_part():
    _, parts = _scene()
    assert match_target(parts, (38.0, 3.0)) == 1
    assert match_target(parts, (-200.0, 10.0)) == 0      # far, still closest
    assert match_target(parts, None) is None
    no_pos = [ViewPart('washer', (0, 0, 5, 5))]
    assert match_target(no_pos, (0.0, 0.0)) is None


def test_render_highlights_chosen_part_and_reports_thickness():
    frame, parts = _scene()
    target = {'active': True, 'label': 'hex_bolt', 'local_mm': [41.0, -2.0],
              'thickness_mm': None}
    vp = ViewParams(width=640)
    img, info = render_depth_view(frame, parts, (1280, 720), target, vp)
    assert img.shape == (360, 640, 3)
    assert info['mode'] == 'height'
    assert info['target_index'] == 1
    assert 4.5 < info['target']['thickness_mm'] < 7.5
    # the highlight colour is drawn around the chosen part's box (scaled /2)
    x, y, w, h = (int(v / 2) for v in parts[1].bbox)
    region = img[max(0, y - 12):y + h + 12, max(0, x - 12):x + w + 12]
    hit = np.all(region == np.array(HIGHLIGHT, np.uint8), axis=-1)
    assert hit.sum() > 50
    # ...and not around the washer
    x, y, w, h = (int(v / 2) for v in parts[0].bbox)
    region = img[y + 2:y + h - 2, x + 2:x + w - 2]
    assert np.all(region == np.array(HIGHLIGHT, np.uint8), axis=-1).sum() < 5


def test_render_without_target_or_out_of_view():
    frame, parts = _scene()
    img, info = render_depth_view(frame, parts, (1280, 720), None)
    assert info['target_index'] is None and info['target'] is None
    nxt = {'active': True, 'kind': 'next', 'label': 'washer',
           'local_mm': [-45, 5]}
    img, info = render_depth_view(frame, parts, (640, 360), nxt,
                                  ViewParams(mode='distance', width=0))
    assert info['target_index'] == 0 and info['mode'] == 'distance'
    assert img.shape[:2] == (720, 1280)
    no_pos = {'active': True, 'label': 'washer'}
    _, info = render_depth_view(frame, parts, (1280, 720), no_pos)
    assert info['target_index'] is None


def test_flat_nothing_falls_back_to_distance():
    frame, _ = render([], seed=1)
    frame.depth[:] = 0                       # no depth at all
    img, info = render_depth_view(frame, [], (1280, 720))
    assert info['mode'] == 'distance'
    assert info['note'] == 'no valid depth pixels'


def test_placeholder():
    img = placeholder('http://localhost:8082/depth: refused',
                      target={'label': 'washer', 'thickness_mm': 2.1})
    assert img.shape == (360, 640, 3)
