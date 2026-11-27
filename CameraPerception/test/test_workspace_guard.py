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
    kw.setdefault('table_model_file', '')    # never touch ~/.cache in tests
    # the synthetic scenes use markers 0-3, whatever the lab's settings
    # file lists (zone_marker_ids "7 8 9 10" there)
    kw.setdefault('zone_marker_ids', [])
    for side in ('left', 'right', 'top', 'bottom'):    # ...and no extension
        kw.setdefault(f'zone_extend_{side}_mm', 0.0)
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


# ------------------------------------------------------------------ #
# Skin-coloured (wooden) table - colours measured from a lab video of
# webcam 2: wood YCrCb ~(148, 139, 115), a hand ~(111, 147, 126)
WOOD_BGR = (125, 145, 163)
LAB_SKIN_BGR = (107, 98, 138)
TRAY_BGR = (40, 40, 40)            # black tray (the tablet)


def wood_scene(tray_at=(250, 180), seed=0):
    """Markers 0-3 on a striped, slightly noisy wooden table."""
    img = scene(seed=seed)
    rng = np.random.default_rng(seed)
    x0, y0, x1, y1 = 100, 30, 540, 450
    wood = np.empty((y1 - y0, x1 - x0, 3), np.int16)
    wood[:] = WOOD_BGR
    for x in range(0, x1 - x0, 23):                  # planks: light/dark
        wood[:, x:x + 11] += np.int16(rng.integers(-14, 15))
    wood += rng.integers(-4, 5, wood.shape).astype(np.int16)
    img[y0:y1, x0:x1] = np.clip(wood, 0, 255).astype(np.uint8)
    if tray_at is not None:
        tx, ty = tray_at
        cv2.rectangle(img, (tx, ty), (tx + 120, ty + 90), TRAY_BGR, -1)
    for mid, (x, y) in MARKERS.items():              # markers on top
        img[y:y + MARKER_PX, x:x + MARKER_PX] = _marker(mid)
    return img


def test_wooden_table_is_not_an_arm():
    """The lab bench is skin coloured: before table colours the whole
    table was one arm blob and the guard never cleared."""
    g = make_guard()
    res, t = warm(g, wood_scene())
    assert not res.stop, res.reason
    res, _ = run(g, [wood_scene(seed=s) for s in range(1, 6)], t0=t)
    assert not res.stop, res.reason
    assert res.stats['table'] > 0.3          # most of the zone: table colour


def test_hand_on_wooden_table_is_seen():
    g = make_guard()
    bg = wood_scene()
    _, t = warm(g, bg)
    res, _ = run(g, [add_arm(bg, x1=420, y1=330, colour=LAB_SKIN_BGR)] * 3,
                 t0=t)
    assert res.stop and res.arm_present, res.reason


def test_moved_tray_leaves_no_ghost():
    """The wood a moved tray uncovers is table coloured, not an arm."""
    g = make_guard()
    _, t = warm(g, wood_scene(tray_at=(250, 180)))
    res, _ = run(g, [wood_scene(tray_at=(150, 300))] * 10, t0=t)
    assert not res.stop, res.reason


def test_shadow_on_wooden_table_is_ignored():
    g = make_guard()
    bg = wood_scene()
    _, t = warm(g, bg)
    shadow = bg.copy()
    shadow[200:400, 300:480] = (shadow[200:400, 300:480] * 0.65).astype(
        np.uint8)
    res, _ = run(g, [shadow] * 5, t0=t)
    assert not res.stop, res.reason


def test_arm_at_startup_on_wooden_table_uses_saved_colours(tmp_path):
    path = str(tmp_path / 'table.npy')
    bg = wood_scene()
    first = make_guard(table_model_file=path)
    res, _ = warm(first, bg)
    assert not res.stop and os.path.exists(path)
    # next start-up: an arm is in the zone - it must not be learned
    g = make_guard(table_model_file=path)
    assert g.table_from_file
    arm = add_arm(bg, x1=420, y1=330, colour=LAB_SKIN_BGR)
    res, t = run(g, [arm] * 20)
    assert res.stop and res.learning_background
    assert 'skin in zone' in res.reason
    res, t = warm(g, bg)                     # area cleared: learns
    assert not res.stop, res.reason
    res, _ = run(g, [arm] * 3, t0=t)
    assert res.stop and res.arm_present


def test_learning_waits_for_a_still_zone_and_says_stop():
    g = make_guard()
    a, b = wood_scene(tray_at=(250, 180)), wood_scene(tray_at=(300, 250))
    res, t = run(g, [a, b] * 10)             # tray being moved about
    assert res.stop and res.learning_background
    assert 'still' in res.reason
    res, t = run(g, [a] * 3, t0=t)           # learning, not done yet
    assert res.stop and res.learning_background
    res, _ = run(g, [a] * 20, t0=t)
    assert not res.stop, res.reason


def test_debug_overlay_shows_the_stages():
    g = make_guard()
    bg = wood_scene()
    _, t = warm(g, bg)
    arm = add_arm(bg, x1=420, y1=330, colour=LAB_SKIN_BGR)
    res, _ = run(g, [arm] * 3, t0=t)
    assert {'skin', 'table', 'static', 'moving', 'arm'} <= set(res.debug)
    plain = draw_guard(arm.copy(), res)
    dbg = draw_guard(arm.copy(), res, debug=True)
    assert dbg.shape == arm.shape
    sel = res.debug['arm'] > 0                 # arm pixels tinted red
    assert dbg[sel][:, 2].mean() > plain[sel][:, 2].mean()
    assert 'stats' in res.to_dict()


def test_zone_extends_right_by_mm():
    """zone_extend_right_mm pushes the right edge out, using the marker
    squares as the ruler: MARKER_PX px = zone_marker_size_mm."""
    base = make_guard(zone_extend_right_mm=0.0)
    wide = make_guard(zone_extend_right_mm=50.0, zone_marker_size_mm=70.0)
    r0, _ = warm(base, scene(), n=2)
    r1, _ = warm(wide, scene(), n=2)
    grow = r1.zone[:, 0].max() - r0.zone[:, 0].max()
    assert abs(grow - 50.0 * MARKER_PX / 70.0) <= 2      # ~43 px right
    assert r1.zone[:, 0].min() == r0.zone[:, 0].min()    # left unchanged
    assert r1.zone[:, 1].max() == r0.zone[:, 1].max()    # height unchanged
    # an arm just right of the old zone now stops the robot
    _, t = warm(base, scene())
    _, t1 = warm(wide, scene())
    arm = add_arm(scene(), x0=620, y0=H, x1=620, y1=200, width=40)
    assert not run(base, [arm] * 3, t0=t)[0].stop
    assert run(wide, [arm] * 3, t0=t1)[0].stop


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
