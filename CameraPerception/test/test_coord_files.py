"""tray_global_coord.txt / piece_global_coord.txt and moving things."""
import math

from fastener_detector.coord_files import (PIECE_FILE, TRAY_FILE,
                                           CoordRecorder, RecorderParams)
from fastener_detector.coordinates import TrayPose


def read(path):
    out = {}
    for line in open(path):
        if line.startswith('#') or ':' not in line:
            continue
        k, v = line.split(':', 1)
        out[k.strip()] = v.strip()
    return out


def rec(tmp_path, **kw):
    return CoordRecorder(str(tmp_path), RecorderParams(**kw))


def screw(lx, ly, label='hex_screw', ang=10.0):
    return {'label': label, 'local_mm': [lx, ly], 'local_angle_deg': ang}


TRAY = TrayPose(-200.0, -300.0, 20.0, 280.0, 190.0)


def feed(r, tray, piece, n):
    for _ in range(n):
        r.update_tray(tray)
        r.update_piece(piece)


def test_files_written_with_tray_middle_and_piece_global(tmp_path):
    r = rec(tmp_path)
    feed(r, TRAY, screw(100, 50), 5)
    t = read(tmp_path / TRAY_FILE)
    p = read(tmp_path / PIECE_FILE)
    assert t['valid'] == 'true' and t['status'] == 'STABLE'
    assert abs(float(t['centre_x_mm']) - TRAY.cx) < 0.06
    assert abs(float(t['centre_y_mm']) - TRAY.cy) < 0.06
    assert float(t['angle_deg']) == 20.0
    assert abs(float(t['marker0_x_mm']) - TRAY.ox) < 0.06
    gx, gy = TRAY.to_global(100, 50)
    assert p['valid'] == 'true' and p['status'] == 'READY'
    assert p['type'] == 'hex_screw' and p['piece_id'] == '1'
    assert abs(float(p['x_mm']) - gx) < 0.06
    assert abs(float(p['y_mm']) - gy) < 0.06
    assert float(p['angle_deg']) == 30.0           # 10 on tray + 20 tray
    assert 'updated' in p


def test_nothing_valid_until_still(tmp_path):
    r = rec(tmp_path)
    feed(r, TRAY, screw(100, 50), 4)
    assert read(tmp_path / TRAY_FILE)['status'] == 'SETTLING'
    assert read(tmp_path / PIECE_FILE)['status'] == 'NEW_PIECE_SETTLING'
    assert read(tmp_path / PIECE_FILE)['valid'] == 'false'


def test_tray_moved_then_piece_global_recalculated(tmp_path):
    r = rec(tmp_path)
    feed(r, TRAY, screw(100, 50), 5)
    old = read(tmp_path / TRAY_FILE)
    moved = TrayPose(-260.0, -340.0, 35.0, 280.0, 190.0)
    feed(r, moved, screw(100, 50), 1)     # piece still on the tray
    t, p = read(tmp_path / TRAY_FILE), read(tmp_path / PIECE_FILE)
    assert t['valid'] == 'false' and t['status'] == 'MOVING'
    assert t['centre_x_mm'] == old['centre_x_mm']       # old numbers kept
    assert p['valid'] == 'false' and p['status'] == 'WAITING_FOR_TRAY'
    feed(r, moved, screw(100, 50), 4)
    t, p = read(tmp_path / TRAY_FILE), read(tmp_path / PIECE_FILE)
    assert t['valid'] == 'true' and t['revision'] == '2'
    assert abs(float(t['angle_deg']) - 35.0) < 0.01
    gx, gy = moved.to_global(100, 50)
    assert p['valid'] == 'true' and p['tray_revision'] == '2'
    assert p['piece_id'] == '1'                     # same piece
    assert abs(float(p['x_mm']) - gx) < 0.06 and \
        abs(float(p['y_mm']) - gy) < 0.06


def test_tray_still_moving_is_not_saved(tmp_path):
    r = rec(tmp_path)
    feed(r, TRAY, screw(100, 50), 5)
    for i in range(10):            # sliding 4 mm per check
        feed(r, TrayPose(-210.0 - 4 * i, -300.0, 20.0, 280.0, 190.0),
             screw(100, 50), 1)
        assert read(tmp_path / TRAY_FILE)['valid'] == 'false'
    assert read(tmp_path / TRAY_FILE)['revision'] == '1'


def test_small_jitter_is_ignored(tmp_path):
    r = rec(tmp_path)
    feed(r, TRAY, screw(100, 50), 5)
    before = (tmp_path / TRAY_FILE).read_text()
    jit = TrayPose(-201.5, -299.0, 20.6, 280.0, 190.0)
    feed(r, jit, screw(101, 50.8), 3)
    assert (tmp_path / TRAY_FILE).read_text() == before   # not rewritten
    assert read(tmp_path / PIECE_FILE)['valid'] == 'true'


def test_piece_moved_on_tray(tmp_path):
    r = rec(tmp_path)
    feed(r, TRAY, screw(100, 50), 5)
    feed(r, TRAY, screw(110, 55), 1)
    p = read(tmp_path / PIECE_FILE)
    assert p['status'] == 'PIECE_MOVING' and p['valid'] == 'false'
    assert p['tray_x_mm'] == '100.0'                  # old numbers kept
    feed(r, TRAY, screw(110, 55), 4)
    p = read(tmp_path / PIECE_FILE)
    gx, gy = TRAY.to_global(110, 55)
    assert p['valid'] == 'true' and p['piece_id'] == '1'
    assert abs(float(p['x_mm']) - gx) < 0.06


def test_piece_picked_next_piece_gets_new_id(tmp_path):
    r = rec(tmp_path, lost_checks=3)
    feed(r, TRAY, screw(100, 50), 5)
    feed(r, TRAY, None, 2)                            # arm over it
    assert read(tmp_path / PIECE_FILE)['valid'] == 'true'
    feed(r, TRAY, None, 2)                            # gone
    assert read(tmp_path / PIECE_FILE)['status'] == 'NONE'
    feed(r, TRAY, screw(30, 140, label='hex_bolt', ang=None), 5)
    p = read(tmp_path / PIECE_FILE)
    assert p['valid'] == 'true' and p['type'] == 'hex_bolt'
    assert p['piece_id'] == '2' and p['angle_deg'] == '0.0'


def test_different_piece_chosen_restarts(tmp_path):
    r = rec(tmp_path)
    feed(r, TRAY, screw(100, 50), 5)
    feed(r, TRAY, screw(20, 20, label='washer', ang=None), 1)
    p = read(tmp_path / PIECE_FILE)
    assert p['status'] == 'NEW_PIECE_SETTLING' and p['valid'] == 'false'
    feed(r, TRAY, screw(20, 20, label='washer', ang=None), 4)
    p = read(tmp_path / PIECE_FILE)
    assert p['type'] == 'washer' and p['piece_id'] == '2'


def test_tray_lost(tmp_path):
    r = rec(tmp_path, lost_checks=3)
    feed(r, TRAY, screw(100, 50), 5)
    feed(r, None, screw(100, 50), 4)
    t, p = read(tmp_path / TRAY_FILE), read(tmp_path / PIECE_FILE)
    assert t['status'] == 'NOT_SEEN' and t['valid'] == 'false'
    assert 'centre_x_mm' in t                         # last position kept
    assert p['status'] == 'WAITING_FOR_TRAY'
    feed(r, TRAY, screw(100, 50), 1)                  # back where it was
    assert read(tmp_path / TRAY_FILE)['valid'] == 'true'
    assert read(tmp_path / PIECE_FILE)['valid'] == 'true'


def test_no_camera2_gives_local_only(tmp_path):
    r = rec(tmp_path)
    for _ in range(5):
        r.update_piece(screw(100, 50))
    p = read(tmp_path / PIECE_FILE)
    assert p['valid'] == 'false' and 'x_mm' not in p
    assert p['tray_x_mm'] == '100.0'
