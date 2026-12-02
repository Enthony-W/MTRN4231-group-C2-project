"""Tray localiser node (overhead camera).

On request, takes a fresh picture with the overhead camera, warps it to a
top-down view of the table and finds the tray centre and yaw in the robot's
base frame, so the task manager can move the TCP above the tray. With
live_period > 0 it also does this on the latest frame every live_period
seconds and publishes each result, so the tray in RViz (via task_manager)
and the tray_markers frame follow the tray if it is moved. Frames where a
marker is hidden (e.g. by the arm) are skipped and the last result kept.

Subscribes:  image_topic   sensor_msgs/Image  overhead camera frames
Service:     /locate_tray  custom_interfaces/srv/LocateTray
Publishes:   ~/tray_pose   geometry_msgs/PoseStamped  each result (service and
                           live); task_manager follows it after LOCATING_TRAY

How it works (locate_tray_in_photo)
  1. Reference markers lie on the table at measured positions in base_frame.
     Their centres in the photo and on the table give a homography: a mapping
     from any pixel on the table plane to x, y in base_frame. It handles the
     camera looking at the table at an angle and needs no camera calibration.
  2. The whole photo is warped with it into a top-down image at a fixed scale
     (px_per_m), +x right and +y up, like looking down on base_frame.
  3. The tray markers are detected again in the top-down image. Distances
     there are true to scale, so the mean of their centres is the tray centre.
     Only square markers of the same size count (pick_tray_markers): the
     tray's black border can read as marker 0, which is a black square with
     one white bar.
  4. That pixel is converted back to metres in base_frame.

Saved calibration (so accessories can cover reference markers)
  The overhead camera is fixed, so the homography from step 1 stays true for
  as long as the camera does not move. Whenever all the reference markers are
  in view it is made from that frame and kept in calibration_file. With some
  hidden the saved one is used, but only if the markers still in view are
  within calibration_max_shift_px of where they were when it was made. If
  they are not, the camera has moved: the tray is not located until all the
  reference markers are shown again, which makes a new calibration.

Tray pose
  Centre of the tray on the table (z = table_z). Orientation is the tray's
  yaw: x along the tray (given by tray_x_axis_pairs), z up.

Tray marker frame (TF base_frame -> tray_marker_frame, default tray_markers)
  The frame the fastener detector (gui_node, camera 1) gives the pieces in:
  origin = centre of tray marker 0, x towards marker 3, y towards marker 1,
  z up. Broadcast on every successful /locate_tray, so the task manager can
  turn the detector's tray-local positions into base-frame pick poses.

Storage bin rack (same photo, same table homography)
  ArUco markers stuck flat on the rack's base plate (rack_ids) at measured
  positions in the bin_rack frame (rack_marker_xy: origin = centre of the
  base-plate underside, +y towards the bin openings): a pair behind the bin
  panel and a pair in front of the bins, so whichever way the rack is turned
  the panel cannot hide them all. With any 2 or more seen,
  a best-fit 2D pose (x, y, yaw) of the bin_rack frame is published on
  rack_topic (latched). scene_visualiser and the manipulator move the rack
  (bin frames, collision mesh) to it. If the rack markers are not seen the
  tray result is still returned and the rack stays where it was
  (cell_layout.yaml at start-up).

Parameters
  reference_ids      ids of the reference markers on the table (4 or more)
  reference_xy       their measured [x, y] in base_frame, flattened, same order
  tray_ids           ids of the 4 tray corner markers
  tray_x_axis_pairs  [from, to, from, to]: the tray x axis is the mean
                     direction of these marker pairs (e.g. both long edges)
  table_z            height of the table surface in base_frame, in m
  tray_marker_frame  TF frame of the detector's tray-local positions ('' = off)
  rack_ids           ids of the rack markers ([] = do not look for the rack)
  rack_marker_xy     their [x, y] in the bin_rack frame, flattened, same order
  rack_dictionary    ArUco dictionary of the rack markers
  rack_topic         where the rack pose (bin_rack frame in base) goes
  reference_dictionary  ArUco dictionary of the reference markers
  tray_dictionary       ArUco dictionary of the tray markers (may differ)
  image_topic        overhead camera images
  frame_timeout      how long to wait for a fresh picture, in s
  debug_image        if set, each top-down result is saved to this path
  live_period        s between live re-locates of the latest frame (0 = only
                     on /locate_tray)
  calibration_file   where the table calibration is kept ('' = never use a
                     saved one: all reference markers must always be visible)
  calibration_max_shift_px  a visible reference marker further than this from
                     its calibrated position (pixels) means the camera moved
  calibration_min_visible   reference markers that must stay visible to make
                     that check (0 = trust the saved calibration unchecked)
  base_frame

Offline test on a photo (prints the result, saves the top-down image):
  ros2 run fastener_detector locate_tray photo.jpg [--params file.yaml]
"""
import argparse
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from custom_interfaces.srv import LocateTray
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from tf2_ros import StaticTransformBroadcaster

from .aruco import ArucoDetector, ArucoParams
from .image_utils import imgmsg_to_bgr

# Defaults, overridden by config/detector_params.yaml (tray_localiser).
# reference_xy: lab ground-truth table marker positions in the UR 'base' frame
DEFAULTS = {
    'reference_ids': [7, 8, 9, 10],
    'reference_xy': [-0.990, 0.060,    # id 7
                     -0.230, 0.060,    # id 8
                     -0.990, -0.520,   # id 9
                     -0.230, -0.520],  # id 10
    'tray_ids': [0, 1, 2, 3],
    'tray_x_axis_pairs': [2, 0, 3, 1],   # 2 -> 0 and 3 -> 1
    'table_z': 0.0,
    'reference_dictionary': 'DICT_4X4_50',          # markers 7-10
    'tray_dictionary': 'DICT_ARUCO_ORIGINAL',      # markers 0-3 (5x5)
    # Rack: 4 markers on the base plate (any 2 seen are enough, so the bin
    # panel can hide one pair): 4, 5 behind the panel (50 mm), 14, 15 on the
    # front strip in front of the bins (25 mm). Centres in the bin_rack frame, m
    # (markers/rack_markers_ids_4-5-14-15.pdf, page 2)
    'rack_ids': [4, 5, 14, 15],
    'rack_marker_xy': [-0.120, -0.083,   # id 4  back, hex_screw end
                       0.120, -0.083,    # id 5  back, washer end
                       -0.120, 0.117,    # id 14 front, hex_screw end
                       0.120, 0.117],    # id 15 front, washer end
    'rack_dictionary': 'DICT_4X4_50',
    # Saved table calibration: lets accessories cover some reference markers
    'calibration_file': '~/.ros/overhead_calibration.yaml',
    'calibration_max_shift_px': 3.0,
    'calibration_min_visible': 1,
}


class StaleCalibrationError(ValueError):
    """The saved table calibration no longer matches the overhead camera."""


def pixel_to_table_homography(markers, reference_ids, reference_xy):
    """Homography from image pixels to x, y on the table in base_frame, or raises.

    Built from the reference markers' centres (pixels) and their measured
    positions (metres); least squares if more than 4 are in view.
    """
    centres = {m.id: m.center for m in markers}
    ref_known = dict(zip(reference_ids, np.reshape(reference_xy, (-1, 2))))
    refs = [i for i in reference_ids if i in centres]
    if len(refs) < 4:
        raise ValueError(f'need 4 reference markers, saw {refs} of {list(reference_ids)}')

    src = np.float32([centres[i] for i in refs])
    dst = np.float32([ref_known[i] for i in refs])
    to_table, _ = cv2.findHomography(src, dst)
    if to_table is None:
        raise ValueError('reference markers are degenerate (e.g. in a line)')
    return to_table


def reference_centres(markers, reference_ids):
    """{id: (u, v)}, the pixel centres of the reference markers in this photo."""
    return {m.id: (float(m.center[0]), float(m.center[1]))
            for m in markers if m.id in reference_ids}


def calibrate_from_photo(markers, params, image_size):
    """Table calibration from a photo showing the reference markers, or raises.

    Holds the pixel -> table homography, plus where each marker was in the
    picture and the image size (width, height), which later photos are
    checked against.
    """
    return {'to_table': pixel_to_table_homography(markers, params['reference_ids'],
                                                  params['reference_xy']),
            'centres': reference_centres(markers, params['reference_ids']),
            'image_size': (int(image_size[0]), int(image_size[1]))}


def marker_shifts(calibration, centres):
    """{id: distance in pixels} between each marker now and at calibration."""
    return {i: math.dist(uv, calibration['centres'][i])
            for i, uv in centres.items() if i in calibration['centres']}


def check_saved_calibration(saved, centres, params, image_size):
    """Raises unless the saved calibration still holds for this photo.

    StaleCalibrationError: the camera image has changed, which will not fix
    itself. Plain ValueError: too few markers in view to tell, e.g. the arm
    is passing over the only uncovered one.
    """
    width, height = int(image_size[0]), int(image_size[1])
    if tuple(saved['image_size']) != (width, height):
        raise StaleCalibrationError(
            f'the saved table calibration was made on {saved["image_size"][0]}x'
            f'{saved["image_size"][1]} images but this one is {width}x{height}: '
            'show all the reference markers once to recalibrate')

    shifts = marker_shifts(saved, centres)
    min_visible = int(params['calibration_min_visible'])
    if len(shifts) < min_visible:
        raise ValueError(f'only {len(shifts)} reference marker(s) in view {sorted(shifts)}, '
                         f'need {min_visible} to confirm the overhead camera has not moved')

    limit = float(params['calibration_max_shift_px'])
    if shifts and max(shifts.values()) > limit:
        worst = max(shifts, key=shifts.get)
        raise StaleCalibrationError(
            f'the overhead camera has moved: marker {worst} is {shifts[worst]:.1f} px from '
            f'where it was calibrated (limit {limit:.1f} px). '
            'Show all the reference markers once to recalibrate')


def choose_calibration(markers, params, image_size, saved):
    """The table calibration to use for this photo: (calibration, source).

    All reference markers in view: a fresh one from this photo ('live').
    Some hidden by accessories: the saved one ('saved'), if the camera has
    not moved since it was made. Raises ValueError if neither can be used.
    """
    centres = reference_centres(markers, params['reference_ids'])
    if len(centres) >= 4:
        return calibrate_from_photo(markers, params, image_size), 'live'
    if saved is None:
        raise ValueError(f'need 4 reference markers, saw {sorted(centres)} of '
                         f'{list(params["reference_ids"])}, and no saved calibration '
                         'exists yet (show all of them once to make one)')
    check_saved_calibration(saved, centres, params, image_size)
    return saved, 'saved'


def calibration_is_new(saved, fresh, max_shift_px):
    """True if a fresh calibration should replace the saved one: there is none
    yet, the image size changed, or a marker really moved (not camera noise,
    so the file is not rewritten on every frame)."""
    if saved is None or tuple(saved['image_size']) != tuple(fresh['image_size']):
        return True
    shifts = marker_shifts(saved, fresh['centres'])
    return len(shifts) < len(fresh['centres']) or max(shifts.values()) > max_shift_px


def save_calibration(path, calibration):
    """Writes the calibration as yaml. Goes through a temporary file, so a
    crash can never leave a half-written calibration behind."""
    path = os.path.expanduser(path)
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    data = {'to_table': np.asarray(calibration['to_table']).tolist(),
            'centres': {int(i): [float(u), float(v)]
                        for i, (u, v) in calibration['centres'].items()},
            'image_size': [int(v) for v in calibration['image_size']],
            'saved_at': time.strftime('%Y-%m-%d %H:%M:%S')}
    temporary = path + '.tmp'
    with open(temporary, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)
    os.replace(temporary, path)


def load_calibration(path):
    """The calibration saved in path, or None if there is no such file.
    Raises ValueError if the file is not a valid calibration."""
    path = os.path.expanduser(path)
    if not os.path.exists(path):
        return None
    try:
        with open(path) as f:
            data = yaml.safe_load(f)
        return {'to_table': np.array(data['to_table'], dtype=float).reshape(3, 3),
                'centres': {int(i): (float(uv[0]), float(uv[1]))
                            for i, uv in data['centres'].items()},
                'image_size': (int(data['image_size'][0]), int(data['image_size'][1]))}
    except (OSError, yaml.YAMLError, KeyError, TypeError, ValueError,
            IndexError, AttributeError) as e:
        raise ValueError(f'{path} is not a valid calibration: {e}')


def tray_from_corners(corners, x_axis_pairs):
    """Centre and yaw of the tray from its corner positions {id: (x, y)} on the table.

    The positions must be metric (true to scale), so a plain mean is the centre.
    """
    centre = np.mean(list(corners.values()), axis=0)
    pairs = np.reshape(x_axis_pairs, (-1, 2))
    direction = sum(np.subtract(corners[b], corners[a]) for a, b in pairs)
    return {'centre': (float(centre[0]), float(centre[1])),
            'yaw': math.atan2(direction[1], direction[0]), 'corners': corners}


def tray_marker_frame(corners, ids=(0, 1, 2, 3)):
    """Pose (x, y, yaw) of the detector's tray frame: origin = marker ids[0]
    (marker 0) centre, x towards ids[3] (marker 3), y towards ids[1]. Also
    returns whether marker 1 really is on the +y side (False = markers are
    stuck in a different order from the detector's: 0 bottom-left, 1 top-left,
    2 top-right, 3 bottom-right, seen from above)."""
    o = np.asarray(corners[ids[0]], float)
    x = np.subtract(corners[ids[3]], o)
    yaw = math.atan2(x[1], x[0])
    to_1 = np.subtract(corners[ids[1]], o)
    y_ok = (x[0] * to_1[1] - x[1] * to_1[0]) > 0.0
    return {'origin': (float(o[0]), float(o[1])), 'yaw': yaw, 'y_ok': bool(y_ok)}


def marker_sides(marker):
    """Lengths of a detected marker's 4 sides, in pixels."""
    c = np.reshape(marker.corners, (4, 2)).astype(float)
    return [float(np.linalg.norm(c[k] - c[(k + 1) % 4])) for k in range(4)]


def pick_tray_markers(markers, ids, max_side_ratio=1.3, max_size_diff=0.3):
    """One marker per tray id, from the markers found in the top-down image.

    In the top-down image every real tray marker is a square, and all are
    the same size. Other things can still decode as a marker: marker 0 of the
    original ArUco set is a black square with one white bar, and the tray's
    black border strip next to the white sheet sometimes reads as it (seen
    as a 57 x 192 mm "marker 0", which moved the tray 57 mm). So a marker
    only counts if it is square (longest side at most max_side_ratio x the
    shortest) and about as big as the others (side within max_size_diff of
    their median). If an id is still found twice, the one closest to that
    size is used. Returns {id: Marker}.
    """
    square = []
    for m in markers:
        if m.id not in ids:
            continue
        sides = marker_sides(m)
        if min(sides) > 0.0 and max(sides) / min(sides) <= max_side_ratio:
            square.append((m, float(np.mean(sides))))
    if not square:
        return {}
    size = float(np.median([s for _, s in square]))
    best = {}
    for m, s in square:
        off = abs(s - size)
        if off > max_size_diff * size:
            continue
        if m.id not in best or off < best[m.id][1]:
            best[m.id] = (m, off)
    return {i: m for i, (m, _) in best.items()}


def fit_rigid_2d(local_xy, table_xy):
    """Best-fit rotation + translation taking points in a local frame to the
    table (2D Kabsch). Returns (x, y, yaw) of the local frame on the table."""
    a = np.asarray(local_xy, float)
    b = np.asarray(table_xy, float)
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    h = (a - ca).T @ (b - cb)
    yaw = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
    r = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    t = cb - r @ ca
    return float(t[0]), float(t[1]), yaw


def locate_rack_in_topdown(topdown, px_to_table, params, rack_detector):
    """bin_rack frame pose {x, y, yaw, seen} from the rack markers in the
    top-down image, or None if fewer than 2 are seen."""
    ids = list(params.get('rack_ids', []))
    if len(ids) < 2:
        return None
    local = dict(zip(ids, np.reshape(params['rack_marker_xy'], (-1, 2))))
    seen = {m.id: m for m in rack_detector.detect(topdown) if m.id in local}
    if len(seen) < 2:
        return None
    table = []
    for i in seen:
        x, y = cv2.perspectiveTransform(np.float32([[seen[i].center]]), px_to_table)[0][0]
        table.append((float(x), float(y)))
    x, y, yaw = fit_rigid_2d([local[i] for i in seen], table)
    return {'x': x, 'y': y, 'yaw': yaw, 'seen': sorted(seen)}


def locate_tray_in_photo(photo, params, detectors, px_per_m=1000.0, margin=0.10,
                         calibration=None):
    """Warps a photo to a top-down view of the table and finds the tray in it.

    detectors is (reference_detector, tray_detector) from make_detectors(), as
    the reference and tray markers can be from different ArUco dictionaries.
    calibration comes from choose_calibration(); None makes one from this
    photo, which then has to show all the reference markers.
    Returns (tray, topdown) where tray has 'centre' (x, y), 'yaw' and 'corners'
    in base_frame, and topdown is the annotated top-down image. Raises
    ValueError if the reference or tray markers are not all found.
    """
    reference_detector, tray_detector = detectors[0], detectors[1]

    # 1. Homography from the reference markers in the photo
    if calibration is None:
        calibration = calibrate_from_photo(reference_detector.detect(photo), params,
                                           (photo.shape[1], photo.shape[0]))
    to_table = calibration['to_table']

    # 2. Warp to a top-down image. table_to_px places the table area covered by
    #    the reference markers (plus margin) on the canvas: x right, y up
    ref_xy = np.reshape(params['reference_xy'], (-1, 2))
    x_min, y_min = ref_xy.min(axis=0) - margin
    x_max, y_max = ref_xy.max(axis=0) + margin
    s = px_per_m
    table_to_px = np.array([[s, 0.0, -x_min * s],
                            [0.0, -s, y_max * s],
                            [0.0, 0.0, 1.0]])
    size = (int(round((x_max - x_min) * s)), int(round((y_max - y_min) * s)))
    topdown = cv2.warpPerspective(photo, table_to_px @ to_table, size)

    # 3. Detect the tray markers again in the top-down image: one per id,
    #    look-alikes that are not marker-shaped are ignored
    seen = pick_tray_markers(tray_detector.detect(topdown), params['tray_ids'])
    missing = [i for i in params['tray_ids'] if i not in seen]
    if missing:
        raise ValueError(f'tray markers not found in the top-down image: {missing}')

    # 4. Top-down pixels -> metres (undo table_to_px), then centre and yaw
    px_to_table = np.linalg.inv(table_to_px)
    corners = {}
    for i in params['tray_ids']:
        x, y = cv2.perspectiveTransform(np.float32([[seen[i].center]]), px_to_table)[0][0]
        corners[i] = (float(x), float(y))
    tray = tray_from_corners(corners, params['tray_x_axis_pairs'])
    ids = list(params['tray_ids'])
    tray['marker_frame'] = tray_marker_frame(corners, ids) if len(ids) == 4 else None
    rack_detector = detectors[2] if len(detectors) > 2 else None
    tray['rack'] = (locate_rack_in_topdown(topdown, px_to_table, params, rack_detector)
                    if rack_detector is not None else None)

    # Draw the reference markers too (found with their own dictionary)
    drawn = dict(seen)
    drawn.update({m.id: m for m in reference_detector.detect(topdown)
                  if m.id in params['reference_ids']})
    _draw_topdown(topdown, table_to_px, (x_min, y_min, x_max, y_max), drawn, tray, params)
    return tray, topdown


def _draw_topdown(img, table_to_px, bounds, seen, tray, params):
    """Draws a 10 cm grid in base_frame, the markers, tray outline and centre."""
    x_min, y_min, x_max, y_max = bounds
    to_px = lambda p: tuple(int(v) for v in table_to_px.dot([p[0], p[1], 1.0])[:2])  # noqa: E731
    for gx in np.arange(math.ceil(x_min * 10) / 10, x_max, 0.1):
        cv2.line(img, to_px((gx, y_min)), to_px((gx, y_max)), (200, 200, 200), 1)
        cv2.putText(img, f'x={gx:.1f}', to_px((gx + 0.005, y_min + 0.01)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    for gy in np.arange(math.ceil(y_min * 10) / 10, y_max, 0.1):
        cv2.line(img, to_px((x_min, gy)), to_px((x_max, gy)), (200, 200, 200), 1)
        cv2.putText(img, f'y={gy:.1f}', to_px((x_min + 0.005, gy + 0.005)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    for m in seen.values():
        colour = (0, 200, 0) if m.id in params['tray_ids'] else (255, 150, 0)
        cv2.polylines(img, [np.int32(m.corners)], True, colour, 2)
        cv2.putText(img, str(m.id), tuple(np.int32(m.center)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
    pairs = np.reshape(params['tray_x_axis_pairs'], (-1, 2))
    outline = [pairs[0][0], pairs[0][1], pairs[1][1], pairs[1][0]]   # e.g. 2, 0, 1, 3
    cv2.polylines(img, [np.int32([seen[i].center for i in outline])], True, (0, 0, 255), 2)
    x, y = tray['centre']
    cv2.drawMarker(img, to_px((x, y)), (0, 0, 255), cv2.MARKER_CROSS, 40, 3)
    cv2.putText(img, f'centre ({x:.3f}, {y:.3f})', to_px((x + 0.015, y + 0.015)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)


def make_detectors(params):
    """ArUco detectors for the reference, tray and rack markers, each fixed
    to its printed dictionary (they may differ, e.g. 4x4 reference markers and
    original 5x5 tray markers)."""
    return (ArucoDetector(ArucoParams(dictionary=params['reference_dictionary'])),
            ArucoDetector(ArucoParams(dictionary=params['tray_dictionary'])),
            ArucoDetector(ArucoParams(dictionary=params.get('rack_dictionary',
                                                            'DICT_4X4_50'))))


class TrayLocaliserNode(Node):
    def __init__(self):
        super().__init__('tray_localiser')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.declare_parameter('base_frame', 'base')
        self.declare_parameter('image_topic', '/overhead_camera/image_raw')
        self.declare_parameter('frame_timeout', 3.0)
        self.declare_parameter('debug_image', '')
        self.declare_parameter('tray_marker_frame', 'tray_markers')
        self.declare_parameter('rack_topic', '/bin_rack_pose')

        # The service and the live timer run on different threads
        self._calibration_lock = threading.Lock()
        self._calibration = self._load_saved_calibration()

        # The service waits for a new frame while the image callback keeps
        # receiving them, so both run in a reentrant group on several threads
        group = ReentrantCallbackGroup()
        self._frame_ready = threading.Condition()
        self._frame = None            # latest Image message
        self._frame_arrived = 0.0     # when it arrived (time.monotonic)

        self.sub = self.create_subscription(
            Image, self.get_parameter('image_topic').value, self._on_image,
            qos_profile_sensor_data, callback_group=group)
        self.srv = self.create_service(
            LocateTray, '/locate_tray', self._on_locate, callback_group=group)
        self.pub_pose = self.create_publisher(PoseStamped, '~/tray_pose', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_rack = self.create_publisher(
            PoseStamped, self.get_parameter('rack_topic').value, latched)
        self.tf_static = StaticTransformBroadcaster(self)

        # Live tracking: re-locate the tray in the latest frame (own group, so
        # a slow run never overlaps the next and never blocks the service)
        live_period = float(self.declare_parameter('live_period', 0.5).value)
        if live_period > 0.0:
            self.live_timer = self.create_timer(
                live_period, self._on_live, callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(
            'Tray localiser ready on /locate_tray' +
            (f', tracking the tray every {live_period:.1f} s' if live_period > 0.0 else ''))

    def _load_saved_calibration(self):
        """The table calibration from calibration_file, if there is a usable one."""
        path = self.get_parameter('calibration_file').value
        if not path:
            return None
        try:
            calibration = load_calibration(path)
        except ValueError as e:
            self.get_logger().warn(f'ignoring saved table calibration: {e}')
            return None
        self.get_logger().info(
            f'Saved table calibration loaded from {path}' if calibration else
            f'No saved table calibration yet ({path}): show all reference markers once')
        return calibration

    def _remember_calibration(self, fresh, params):
        """Keeps a fresh calibration, in memory and in calibration_file, if it
        differs from the saved one."""
        path = params['calibration_file']
        if not path:
            return
        with self._calibration_lock:
            if not calibration_is_new(self._calibration, fresh,
                                      float(params['calibration_max_shift_px'])):
                return
            self._calibration = fresh
            try:
                save_calibration(path, fresh)
            except OSError as e:
                self.get_logger().warn(f'could not save the table calibration to {path}: {e}')
                return
        self.get_logger().info(f'Table calibration saved to {path}')

    def _locate(self, msg, params):
        """Locates the tray in a frame with the right table calibration. Done
        in two steps so a calibration is saved even with no tray in view (the
        table is set up clear). Raises ValueError if the tray is not located."""
        photo = imgmsg_to_bgr(msg)
        detectors = make_detectors(params)
        with self._calibration_lock:
            saved = self._calibration
        calibration, source = choose_calibration(detectors[0].detect(photo), params,
                                                 (photo.shape[1], photo.shape[0]), saved)
        if source == 'live':
            self._remember_calibration(calibration, params)
        tray, topdown = locate_tray_in_photo(photo, params, detectors, calibration=calibration)
        tray['calibration_source'] = source
        return tray, topdown

    def _on_image(self, msg: Image):
        with self._frame_ready:
            self._frame = msg
            self._frame_arrived = time.monotonic()
            self._frame_ready.notify_all()

    def _take_picture(self):
        """Waits for a frame that arrives after this call (so not one taken
        while the arm was still moving), or returns None after frame_timeout."""
        asked = time.monotonic()
        deadline = asked + float(self.get_parameter('frame_timeout').value)
        with self._frame_ready:
            while self._frame is None or self._frame_arrived <= asked:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0 or not self._frame_ready.wait(remaining):
                    return None
            return self._frame

    def _on_locate(self, request, response):
        params = {name: self.get_parameter(name).value for name in DEFAULTS}

        msg = self._take_picture()
        if msg is None:
            response.success = False
            response.message = (f'no image on {self.get_parameter("image_topic").value} '
                                f'within {self.get_parameter("frame_timeout").value} s')
            self.get_logger().error(response.message)
            return response

        try:
            tray, topdown = self._locate(msg, params)
        except ValueError as e:
            response.success = False
            response.message = f'tray not located: {e}'
            self.get_logger().warn(response.message)
            return response

        debug_image = self.get_parameter('debug_image').value
        if debug_image:
            cv2.imwrite(debug_image, topdown)

        pose, rack_note = self._publish_result(tray, msg.header.stamp, params)
        x, y = tray['centre']

        response.success = True
        response.tray_pose = pose
        response.message = (f'tray centre ({x:.3f}, {y:.3f}) m, '
                            f'yaw {math.degrees(tray["yaw"]):.1f} deg; '
                            f'table calibration: {tray["calibration_source"]}; {rack_note}')
        self.get_logger().info(response.message)
        return response


    def _on_live(self):
        """Live tracking: locate the tray in the latest frame (no waiting) and
        publish it. Skipped quietly if there is no recent frame or a marker is
        hidden, e.g. by the arm above the tray."""
        with self._frame_ready:
            msg, arrived = self._frame, self._frame_arrived
        if msg is None or time.monotonic() - arrived > 2.0:
            return
        params = {name: self.get_parameter(name).value for name in DEFAULTS}
        try:
            tray, _ = self._locate(msg, params)
        except StaleCalibrationError as e:
            self.get_logger().warn(f'live: {e}', throttle_duration_sec=10.0)
            return
        except ValueError as e:
            self.get_logger().debug(f'live: tray not located: {e}')
            return
        self._publish_result(tray, msg.header.stamp, params, quiet=True)

    def _publish_result(self, tray, stamp, params, quiet=False):
        """Publishes a located tray: ~/tray_pose, TF base -> tray_markers and
        the rack pose. Returns (tray pose, note about the rack)."""
        x, y = tray['centre']
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.get_parameter('base_frame').value
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.position.z = float(params['table_z'])
        pose.pose.orientation.z = math.sin(tray['yaw'] / 2.0)
        pose.pose.orientation.w = math.cos(tray['yaw'] / 2.0)
        self.pub_pose.publish(pose)

        self._publish_marker_frame(tray, stamp, float(params['table_z']))
        rack_note = self._publish_rack(tray.get('rack'), stamp,
                                       float(params['table_z']), quiet)
        return pose, rack_note

    def _publish_marker_frame(self, tray, stamp, z):
        """TF base -> tray_markers (the detector's tray-local frame)."""
        name = self.get_parameter('tray_marker_frame').value
        mf = tray.get('marker_frame')
        if not name or mf is None:
            return
        if not mf['y_ok']:
            self.get_logger().warn(
                'tray marker 1 is not on the +y side of 0 -> 3: the tray markers are '
                'not stuck as the detector expects (0 bottom-left, 1 top-left, '
                '2 top-right, 3 bottom-right, seen from above)',
                throttle_duration_sec=10.0)
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.get_parameter('base_frame').value
        t.child_frame_id = name
        t.transform.translation.x, t.transform.translation.y = mf['origin']
        t.transform.translation.z = z
        t.transform.rotation.z = math.sin(mf['yaw'] / 2.0)
        t.transform.rotation.w = math.cos(mf['yaw'] / 2.0)
        self.tf_static.sendTransform(t)

    def _publish_rack(self, rack, stamp, z, quiet=False):
        """Latched bin_rack pose in base, if the rack markers were seen."""
        if rack is None:
            if not quiet:
                self.get_logger().warn('rack markers not seen: rack left where it was')
            return 'rack not seen'
        # Live updates: ignore camera noise, only a real move is re-published
        # (each new rack pose rebuilds the rack in MoveIt's planning scene)
        last = getattr(self, '_last_rack', None)
        if quiet and last is not None and \
                math.hypot(rack['x'] - last['x'], rack['y'] - last['y']) < 0.005 and \
                abs(math.remainder(rack['yaw'] - last['yaw'], 2 * math.pi)) < math.radians(1.0):
            return 'rack unchanged'
        self._last_rack = rack
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.get_parameter('base_frame').value
        pose.pose.position.x, pose.pose.position.y = rack['x'], rack['y']
        pose.pose.position.z = z
        pose.pose.orientation.z = math.sin(rack['yaw'] / 2.0)
        pose.pose.orientation.w = math.cos(rack['yaw'] / 2.0)
        self.pub_rack.publish(pose)
        note = (f'rack at ({rack["x"]:.3f}, {rack["y"]:.3f}) m, '
                f'yaw {math.degrees(rack["yaw"]):.1f} deg (markers {rack["seen"]})')
        if not quiet:
            self.get_logger().info(note)
        return note


def main(args=None):
    rclpy.init(args=args)
    node = TrayLocaliserNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# ---------------------------------------------------------------------- #
def _params_from_yaml(path):
    """tray_localiser parameters from a ROS params file, over DEFAULTS."""
    params = dict(DEFAULTS)
    if path:
        with open(path) as f:
            params.update(yaml.safe_load(f).get('tray_localiser', {})
                          .get('ros__parameters', {}))
    return params


def image_main():
    """Runs the same steps as the service on a photo file and saves the top-down image."""
    ap = argparse.ArgumentParser(description=image_main.__doc__)
    ap.add_argument('image')
    ap.add_argument('--params', help='ROS params yaml with a tray_localiser section')
    ap.add_argument('--px-per-m', type=float, default=1000.0,
                    help='scale of the top-down image (default 1000: 1 px = 1 mm)')
    ap.add_argument('--margin', type=float, default=0.10,
                    help='extra table shown around the reference markers, in m')
    ap.add_argument('--out', help='top-down image path (default: <image>_topdown.png)')
    args = ap.parse_args()
    params = _params_from_yaml(args.params)

    photo = cv2.imread(args.image)
    if photo is None:
        raise SystemExit(f'cannot read {args.image}')
    try:
        tray, topdown = locate_tray_in_photo(photo, params, make_detectors(params),
                                             args.px_per_m, args.margin)
    except ValueError as e:
        raise SystemExit(str(e))

    x, y = tray['centre']
    print('tray corners in base frame (m):')
    for i, (cx, cy) in tray['corners'].items():
        print(f'  id {i}: ({cx:+.3f}, {cy:+.3f})')
    print(f'tray centre: ({x:+.3f}, {y:+.3f}, {params["table_z"]:+.3f}) m, '
          f'{math.hypot(x, y):.3f} m from the base')
    print(f'tray yaw:    {math.degrees(tray["yaw"]):+.1f} deg')
    mf = tray.get('marker_frame')
    if mf:
        print(f'tray marker frame (marker 0): ({mf["origin"][0]:+.3f}, {mf["origin"][1]:+.3f}) m, '
              f'yaw {math.degrees(mf["yaw"]):+.1f} deg' +
              ('' if mf['y_ok'] else '  WARNING: markers not in 0 BL, 1 TL, 2 TR, 3 BR order'))
    rack = tray.get('rack')
    print('rack: not seen' if rack is None else
          f'rack (bin_rack frame): ({rack["x"]:+.3f}, {rack["y"]:+.3f}) m, '
          f'yaw {math.degrees(rack["yaw"]):+.1f} deg, markers {rack["seen"]}')
    out = args.out or os.path.splitext(args.image)[0] + '_topdown.png'
    cv2.imwrite(out, topdown)
    print(f'top-down image ({topdown.shape[1]} x {topdown.shape[0]} px):', out)


if __name__ == '__main__':
    main()
