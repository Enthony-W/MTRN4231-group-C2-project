"""fastener_localiser: pixels -> tray_markers frame from tray markers 0-3."""
from fastener_detector.coordinates import TrayMarkers
from fastener_detector.localiser_node import pieces_on_tray

TM = TrayMarkers((0, 1, 2, 3), 270.0, 180.0)
LABELS = {'hex_screw', 'hex_bolt', 'washer'}


def marker(mid, cx, cy, half=10):
    """detections_json 'aruco' entry: corners clockwise from top-left."""
    return {'id': mid, 'corners': [[cx - half, cy - half], [cx + half, cy - half],
                                   [cx + half, cy + half], [cx - half, cy + half]]}


# 2 px per mm, image y down: marker 0 bottom-left at pixel (100, 500),
# tray +x = image right, tray +y = image up
MARKERS = [marker(0, 100, 500), marker(1, 100, 140),
           marker(2, 640, 140), marker(3, 640, 500)]


def det(label, cx, cy, score=0.9):
    return {'label': label, 'score': score, 'bbox': [cx - 5, cy - 5, 10, 10]}


def test_centre_of_tray():
    pieces, ids = pieces_on_tray([det('washer', 370, 320)], MARKERS, TM, 30.0, LABELS)
    assert ids == [0, 1, 2, 3]
    (label, score, x, y), = pieces
    assert label == 'washer' and score == 0.9
    assert abs(x - 135.0) < 1e-6 and abs(y - 90.0) < 1e-6


def test_off_tray_and_unknown_labels_dropped():
    dets = [det('hex_screw', 120, 480),        # on the tray, near marker 0
            det('hex_bolt', 100, 700),         # 100 mm below the tray: table
            det('washer', 44, 320),            # 28 mm left of marker 0: inside margin
            det('nut', 370, 320)]              # not a class we pick
    pieces, _ = pieces_on_tray(dets, MARKERS, TM, 30.0, LABELS)
    assert [p[0] for p in pieces] == ['hex_screw', 'washer']


def test_needs_all_four_markers_without_size():
    pieces, ids = pieces_on_tray([det('washer', 370, 320)], MARKERS[:3], TM, 30.0, LABELS)
    assert pieces is None and ids == [0, 1, 2]
