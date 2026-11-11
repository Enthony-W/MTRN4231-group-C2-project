"""Saved table calibration: accessories may cover reference markers once the
calibration exists, but the overhead camera must not move."""
import cv2
import numpy as np
import pytest

from fastener_detector.tray_localiser_node import (
    StaleCalibrationError, calibrate_from_photo, calibration_is_new, choose_calibration,
    load_calibration, locate_tray_in_photo, make_detectors, save_calibration)
from test_tray_rack_localiser import make_scene

TABLE_MARKERS = [7, 8, 9, 10]


def size_of(img):
    return img.shape[1], img.shape[0]


def found_markers(img, params):
    return make_detectors(params)[0].detect(img)


def calibrated(img, params):
    return calibrate_from_photo(found_markers(img, params), params, size_of(img))


def cover(img, params, ids):
    """The photo with these table markers covered, as if an accessory sat on them."""
    out = img.copy()
    for m in found_markers(img, params):
        if m.id in ids:
            corners = np.asarray(m.corners, np.float64)
            centre = corners.mean(axis=0)
            cv2.fillConvexPoly(out, np.int32(centre + 1.5 * (corners - centre)), (235, 235, 235))
    return out


def moved_camera(img, pixels):
    return np.roll(img, pixels, axis=1)


def choose(img, params, saved):
    return choose_calibration(found_markers(img, params), params, size_of(img), saved)


def test_all_markers_in_view_use_this_photo():
    img, params, _ = make_scene()
    calibration, source = choose(img, params, saved=None)
    assert source == 'live'
    assert sorted(calibration['centres']) == TABLE_MARKERS


def test_all_markers_in_view_replace_an_old_calibration():
    img, params, _ = make_scene()
    old = calibrated(moved_camera(img, 40), params)
    calibration, source = choose(img, params, old)
    assert source == 'live'
    assert not np.allclose(calibration['to_table'], old['to_table'])


def test_covered_markers_give_the_same_tray_position():
    img, params, _ = make_scene()
    saved = calibrated(img, params)
    all_visible, _ = locate_tray_in_photo(img, params, make_detectors(params))

    covered = cover(img, params, [7, 8, 9])
    calibration, source = choose(covered, params, saved)
    assert source == 'saved'
    tray, _ = locate_tray_in_photo(covered, params, make_detectors(params),
                                   calibration=calibration)
    assert np.allclose(tray['centre'], all_visible['centre'], atol=0.001)
    assert abs(tray['yaw'] - all_visible['yaw']) < 0.002


def test_camera_noise_is_accepted():
    img, params, _ = make_scene()
    saved = calibrated(img, params)
    _, source = choose(cover(moved_camera(img, 1), params, [7, 8, 9]), params, saved)
    assert source == 'saved'


def test_moved_camera_is_refused():
    img, params, _ = make_scene()
    saved = calibrated(img, params)
    with pytest.raises(StaleCalibrationError, match='has moved: marker 10'):
        choose(cover(moved_camera(img, 10), params, [7, 8, 9]), params, saved)


def test_hidden_markers_without_a_calibration_are_refused():
    img, params, _ = make_scene()
    with pytest.raises(ValueError, match='no saved calibration') as error:
        choose(cover(img, params, [7]), params, saved=None)
    assert not isinstance(error.value, StaleCalibrationError)


def test_all_markers_covered_cannot_confirm_the_camera():
    img, params, _ = make_scene()
    saved = calibrated(img, params)
    covered = cover(img, params, TABLE_MARKERS)
    with pytest.raises(ValueError, match='confirm the overhead camera'):
        choose(covered, params, saved)
    _, source = choose(covered, dict(params, calibration_min_visible=0), saved)
    assert source == 'saved'


def test_other_image_size_is_refused():
    img, params, _ = make_scene()
    saved = calibrated(img, params)
    smaller = cv2.resize(cover(img, params, [7, 8, 9]), None, fx=0.75, fy=0.75)
    with pytest.raises(StaleCalibrationError, match='made on 1300x1200'):
        choose(smaller, params, saved)


def test_only_a_real_move_replaces_the_saved_file():
    img, params, _ = make_scene()
    saved = calibrated(img, params)
    assert calibration_is_new(None, saved, 3.0)
    assert not calibration_is_new(saved, calibrated(moved_camera(img, 1), params), 3.0)
    assert calibration_is_new(saved, calibrated(moved_camera(img, 10), params), 3.0)


def test_calibration_survives_a_restart(tmp_path):
    img, params, _ = make_scene()
    path = tmp_path / 'new_folder' / 'calibration.yaml'
    original = calibrated(img, params)
    save_calibration(str(path), original)
    assert [p.name for p in path.parent.iterdir()] == ['calibration.yaml']

    loaded = load_calibration(str(path))
    assert np.allclose(loaded['to_table'], original['to_table'])
    assert loaded['centres'] == original['centres']
    assert loaded['image_size'] == original['image_size']
    _, source = choose(cover(img, params, [7, 8]), params, loaded)
    assert source == 'saved'


def test_no_file_means_no_calibration(tmp_path):
    assert load_calibration(str(tmp_path / 'missing.yaml')) is None


@pytest.mark.parametrize('content', ['not: a calibration', 'to_table: [1, 2]', ': : :', ''])
def test_damaged_file_is_reported(tmp_path, content):
    path = tmp_path / 'calibration.yaml'
    path.write_text(content)
    with pytest.raises(ValueError, match='not a valid calibration'):
        load_calibration(str(path))
