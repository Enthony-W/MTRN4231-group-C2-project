"""Synthetic-image tests for the workspace guard (no ROS needed).

Run:  python3 -m pytest test/test_workspace_guard.py -q
"""
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from fastener_detector.aruco import ArucoParams  # noqa: E402
from fastener_detector.workspace_guard import (  # noqa: E402
    GuardParams, WorkspaceGuard, draw_guard, parse_ids)

W, H = 640, 480
SKIN_BGR = (120, 160, 215)          # a typical skin tone
ROBOT_BGR = (175, 165, 150)         # grey/blue UR arm
CARDBOARD_BGR = (95, 150, 200)      # skin-ish brown tray that never moves
MARKER_PX = 60
# marker id -> top-left corner; the zone is roughly x 40..600, y 40..440
MARKERS = {0: (40, 40), 1: (540, 40), 2: (540, 380), 3: (40, 380)}


def _marker(mid):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, 'generateImageMarker'):
        img = cv2.aruco.generateImageMarker(d, mid, MARKER_PX)
    else:
        img = cv2.aruco.drawMarker(d, mid, MARKER_PX)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def scene(markers=MARKERS, cardboard=False, seed=0):
    rng = np.random.default_rng(seed)
    img = np.full((H, W, 3), 105, np.uint8)
    img = np.clip(img.astype(np.int16) + rng.integers(-3, 4, img.shape),
                  0, 255).astype(np.uint8)
    if cardboard:
        cv2.rectangle(img, (250, 180), (390, 300), CARDBOARD_BGR, -1)
    for mid, (x, y) in markers.items():
        pad = 10
        cv2.rectangle(img, (x - pad, y - pad),
                      (x + MARKER_PX + pad, y + MARKER_PX + pad),
                      (255, 255, 255), -1)
        img[y:y + MARKER_PX, x:x + MARKER_PX] = _marker(mid)
    return img


def add_arm(img, x0=W // 2, y0=H, x1=320, y1=230, width=55,
            colour=SKIN_BGR):
    out = img.copy()
    cv2.line(out, (x0, y0), (x1, y1), colour, width)
    cv2.circle(out, (x1, y1), width // 2 + 10, colour, -1)   # hand
    return out


def make_guard(**kw):
    p = GuardParams(**kw)
    return WorkspaceGuard(p, ArucoParams(dictionary='DICT_4X4_50'))


def run(guard, frames, t0=0.0, dt=0.1):
    res, t = None, t0
    for f in frames:
        res = guard.process(f, now=t)
        t += dt
    return res, t


def warm(guard, img, n=20):
    return run(guard, [img] * n)


# ------------------------------------------------------------------ #
def test_clear_area_is_ok():
    g = make_guard()
    res, _ = warm(g, scene())
    assert res.zone is not None
    assert res.markers_used == [0, 1, 2, 3]
    assert not res.stop, res.reason


def test_arm_in_zone_stops_then_clears():
    g = make_guard(trigger_frames=2, clear_seconds=1.0)
    bg = scene()
    _, t = warm(g, bg)
    arm = add_arm(bg)
    res, t = run(g, [arm, arm], t0=t)
    assert res.stop and res.arm_present, res.reason
    # still stopped just after the arm leaves...
    res, t = run(g, [bg] * 3, t0=t)
    assert res.stop and not res.arm_present
    # ...and clear after clear_seconds
    res, t = run(g, [bg] * 12, t0=t)
    assert not res.stop, res.reason


def test_single_frame_blip_does_not_stop():
    g = make_guard(trigger_frames=2)
    bg = scene()
    _, t = warm(g, bg)
    res, t = run(g, [add_arm(bg)], t0=t)
    assert res.arm_present and not res.stop


def test_arm_outside_zone_is_ignored():
    g = make_guard()
    bg = scene()
    _, t = warm(g, bg)
    # arm along the right edge, outside the hull of the markers
    arm = add_arm(bg, x0=630, y0=H, x1=630, y1=150, width=14)
    res, _ = run(g, [arm] * 4, t0=t)
    assert not res.stop, res.reason


def test_robot_arm_colour_is_ignored():
    g = make_guard()
    bg = scene()
    _, t = warm(g, bg)
    robot = add_arm(bg, colour=ROBOT_BGR)
    res, _ = run(g, [robot] * 4, t0=t)
    assert not res.stop, res.reason


def test_static_skin_coloured_tray_is_learned_as_background():
    g = make_guard()
    bg = scene(cardboard=True)
    g.reset(learn_now=True)
    res, t = warm(g, bg)
    assert not res.stop, res.reason
    arm = add_arm(bg, x1=200, y1=300)
    res, _ = run(g, [arm] * 3, t0=t)
    assert res.stop


def test_no_markers_is_fail_safe():
    g = make_guard()
    res, _ = warm(g, scene(markers={}), n=3)
    assert res.stop and res.zone is None
    g2 = make_guard(stop_if_no_zone=False)
    res, _ = warm(g2, scene(markers={}), n=3)
    assert not res.stop


def test_covered_marker_is_remembered():
    g = make_guard()
    _, t = warm(g, scene())
    partial = scene(markers={k: v for k, v in MARKERS.items() if k != 2})
    res, _ = run(g, [partial] * 5, t0=t)
    assert res.zone is not None and res.markers_used == [0, 1, 2, 3]
    assert not res.stop, res.reason


def test_listed_ids_only():
    g = make_guard(zone_marker_ids=[0, 1, 2, 7])
    res, _ = warm(g, scene(), n=3)
    assert res.stop and 'not seen' in res.reason


def test_latch_needs_reset():
    g = make_guard(latch=True)
    bg = scene()
    _, t = warm(g, bg)
    _, t = run(g, [add_arm(bg)] * 3, t0=t)
    res, t = run(g, [bg] * 30, t0=t)
    assert res.stop and 'LATCHED' in res.reason
    g.reset()
    res, _ = run(g, [bg] * 20, t0=t)
    assert not res.stop, res.reason


def test_arm_at_startup_is_not_learned():
    g = make_guard()
    bg = scene()
    arm = add_arm(bg)
    res, t = run(g, [arm] * 20)
    assert res.stop                     # never reports clear with an arm in
    res, t = warm(g, bg)
    res, _ = run(g, [arm] * 3, t0=t + 5)
    assert res.stop and res.arm_present


def test_draw_and_helpers():
    g = make_guard()
    res, _ = warm(g, add_arm(scene()), n=3)
    out = draw_guard(scene(), res)
    assert out.shape == (H, W, 3)
    assert res.to_dict()['stop'] in (True, False)
    assert parse_ids('0, 1 2') == [0, 1, 2]
    assert parse_ids('all') == []


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
