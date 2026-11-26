"""Fastener detector GUI - everything in one process.

The GUI reads the webcam / video file itself, jumps straight to every Nth
frame (default 10), runs detection on it and shows the result. No images are
sent between ROS nodes, which is what made the multi-node setup crawl inside
a virtual machine. Results are still published to ROS for other nodes:

  /fastener_detector/detections_json              std_msgs/String (JSON)
  /fastener_detector/detections                   vision_msgs/Detection2DArray
                                                  (if vision_msgs is installed)
  /fastener_detector/annotated_image/compressed   sensor_msgs/CompressedImage
  /fastener_detector/aruco_markers                std_msgs/String (JSON)

With a second webcam ticked in the GUI, camera 2 publishes the same topics
under /fastener_detector/cam2/... (JSON messages also carry "camera": 1|2).

Camera roles (parameters, also tick boxes in the GUI):
  cam1_detect_parts    true   look for screws / bolts / washers
  cam1_white_rect_only true   ...only inside the white rectangle it finds
  cam2_detect_parts    false  camera 2: ArUco markers only
  cam2_white_rect_only false
  cam1_guard_overlay   false  draw the arm guard's debug overlay
  cam2_guard_overlay   true   ...on camera 2 (webcam 2, the guard's camera)
The white rectangle's corners are in the JSON as "work_area" (pixels).

Coordinates (see coordinates.py; mm, robot base = (0, 0)):
  camera 2 finds reference ArUco markers on the table (ref_markers) ->
           table calibration, and the tablet markers 0-3 -> tray (0, 0)
           (marker 0's centre) and angle; plus the white area's centre
  camera 1 measures every part in tray-local mm, turns it into global mm,
           and picks ONE target: screws, then bolts, then washers.
  /fastener_detector/target_pose   geometry_msgs/PoseStamped  (metres,
                                   global_frame, tool pointing down)
  /fastener_detector/target_json   std_msgs/String  local + global + type
  /fastener_detector/tray_pose     geometry_msgs/PoseStamped  tray centre/yaw

The node is called "fastener_detector", so the classifier settings in
config/detector_params.yaml apply and can be changed live, e.g.
  ros2 param set /fastener_detector thread_ripple_thresh 0.012

Headless (headless:=true, the default in the lab launch): the same detection,
the same topics, but no window - the C2 control panel's Detector tab runs it.
Camera 1 = 'source', camera 2 = 'source2' ('' = off), both at once if set:
  /fastener_detector/command  custom_interfaces/TaskCommand
                              start | stop | source:<camera:... or file>
                              (camera 1); cam2:start | cam2:stop |
                              cam2:source:<...> (camera 2); restart (both,
                              e.g. after a camera was unplugged)
  /fastener_detector/status, /fastener_detector/cam2/status
                              std_msgs/String JSON, 1 Hz, latched: running,
                              source, rates, steady counts, settings
  settings: ros2 param set /fastener_detector <name> <value> (live)
With autostart (default) each camera with a source starts straight away.
"""
import glob
import json
import math
import os
import re
import signal
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Header, String
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster
from rclpy.qos import DurabilityPolicy, QoSProfile
from custom_interfaces.srv import TaskCommand

try:
    from PyQt5 import QtCore, QtGui, QtWidgets
    Signal = QtCore.pyqtSignal
except ImportError:  # pragma: no cover - PySide6 fallback
    from PySide6 import QtCore, QtGui, QtWidgets
    Signal = QtCore.Signal

from .aruco import (DICTIONARIES, ArucoDetector, ArucoParams,
                    aruco_available, draw_markers)
from .classifier import (ALL_CLASSES, CLASS_COLOURS, TARGET_CLASSES,
                         ClassifierParams, CountSmoother, FastenerClassifier,
                         draw_detections)
from .image_utils import to_jpeg_msg
from .video_shrink import needs_shrink, shrink_video, video_size
from .work_area import WorkAreaFinder, WorkAreaParams, draw_work_area
from .workspace_guard import draw_guard, guard_from_settings
from .depth_source import HttpDepthClient, set_stream_filters
from .thickness import HEX_BOLT, WASHER, ThicknessParams, verify_detections
from .depth_view import ViewParams, ViewPart, placeholder, render_depth_view
from .coordinates import pick_quaternion
from .locator import PartLocator, TrayLocator, ref_markers_from
from .coord_files import PIECE_FILE, TRAY_FILE, CoordRecorder, RecorderParams
from .coord_windows import TargetWindow
from .video_source_node import open_capture, parse_stream_cameras, stream_is_up

try:
    from .detector_node import HAVE_VISION_MSGS, DetectorNode, YoloBackend
except ImportError:  # pragma: no cover
    HAVE_VISION_MSGS = False
    DetectorNode = YoloBackend = None
if HAVE_VISION_MSGS:
    from vision_msgs.msg import (Detection2DArray, Detection3D,
                                 Detection3DArray, ObjectHypothesisWithPose)

VIDEO_FILTER = ('Video files (*.mp4 *.avi *.mov *.mkv *.webm *.m4v *.mpg '
                '*.mpeg *.wmv);;All files (*)')
VIEWS = ('Annotated', 'Raw', 'Threshold mask')
NUM_SOURCES = 2      # camera/video 1 + optional second webcam


# ---------------------------------------------------------------------- #
# Camera discovery
# ---------------------------------------------------------------------- #
def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def list_cameras(streams=()):
    """Return [(display name, source string)]: those of streams [(name, url)]
    that are running, then local cameras. Streams come first because in WSL
    they are the only cameras (no /dev/video*)."""
    cams = [(name, f'camera:{url}') for name, url in streams if stream_is_up(url)]
    if sys.platform.startswith('linux'):
        devs = glob.glob('/dev/video*')
        devs.sort(key=lambda p: int(re.sub(r'\D', '', p) or 0))
        for dev in devs:
            node = os.path.basename(dev)
            sysfs = f'/sys/class/video4linux/{node}'
            # UVC cameras expose an extra metadata node with index 1;
            # only index 0 nodes deliver images
            idx = _read(f'{sysfs}/index')
            if idx is not None and idx != '0':
                continue
            name = _read(f'{sysfs}/name') or node
            cams.append((f'{name}  ({dev})', f'camera:{dev}'))
    else:
        for i in range(6):
            cap = cv2.VideoCapture(i)
            if cap.isOpened():
                cams.append((f'Camera {i}', f'camera:{i}'))
            cap.release()
    return cams


def bgr_to_qpixmap(bgr: np.ndarray, size: QtCore.QSize) -> QtGui.QPixmap:
    if bgr.ndim == 2:
        bgr = cv2.cvtColor(bgr, cv2.COLOR_GRAY2BGR)
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    h, w = rgb.shape[:2]
    qimg = QtGui.QImage(rgb.data, w, h, 3 * w,
                        QtGui.QImage.Format_RGB888).copy()
    return QtGui.QPixmap.fromImage(qimg).scaled(
        size, QtCore.Qt.KeepAspectRatio, QtCore.Qt.FastTransformation)


# ---------------------------------------------------------------------- #
# ROS node: parameters in, results out
# ---------------------------------------------------------------------- #
class FastenerRosNode(Node):
    def __init__(self):
        super().__init__('fastener_detector')
        self.declare_parameter('backend', 'classical')
        self.declare_parameter('yolo_model', '')
        self.declare_parameter('yolo_conf', 0.4)
        self.declare_parameter('yolo_device', '')
        self.declare_parameter('detect_every', 10)
        self.declare_parameter('width', 1280)     # try 720p by default
        self.declare_parameter('height', 720)
        # ask the webcam for this frame rate (0 = its default). Fewer frames
        # is less for VirtualBox passthrough to push through
        self.declare_parameter('camera_fps', 15.0)
        # 'name=url; name=url': network cameras offered in the Webcam list
        # while they are running (Windows streams: fastenercam, overheadcam)
        self.declare_parameter('stream_cameras', '')
        self.declare_parameter('max_width', 1280)
        self.declare_parameter('shrink_videos', True)
        self.declare_parameter('smooth_checks', 5)
        # headless: no window, run from the control panel (HeadlessDetector)
        self.declare_parameter('headless', False)
        self.declare_parameter('source', 'camera:http://localhost:8082/video')
        self.declare_parameter('source2', '')     # camera 2, '' = off
        self.declare_parameter('autostart', True)
        # what each camera does (read live by the workers; GUI tick boxes
        # change these too)
        self.roles = {}
        for name, value in (('cam1_detect_parts', True),
                            ('cam1_white_rect_only', True),
                            ('cam2_detect_parts', False),
                            ('cam2_white_rect_only', False),
                            ('cam1_coordinates', True),
                            ('cam2_find_tray', True),
                            # arm guard debug overlay on the picture
                            ('cam1_guard_overlay', False),
                            ('cam2_guard_overlay', True)):
            self.declare_parameter(name, value)
            self.roles[name] = bool(self.get_parameter(name).value)
        # coordinates (all mm)
        for name, value in (
                # ArUco id at the robot base = global (0, 0); axes follow
                # camera 2's picture (up = +x, left = +y). -1 = off, use
                # ref_markers instead
                ('base_marker_id', -1),
                # 'id,x,y[,yaw]; ...' reference marker centres on the table
                ('ref_markers', ''),
                ('ref_marker_size_mm', 0.0),   # printed black square side
                # tablet markers: bottom-left (= (0,0)), top-left,
                # top-right, bottom-right
                ('tray_marker_ids', '0,1,2,3'),
                ('tray_marker_spacing_x_mm', 0.0),   # centres 0 -> 3
                ('tray_marker_spacing_y_mm', 0.0),   # centres 0 -> 1
                ('tray_marker_size_mm', 0.0),        # black square side
                ('global_frame', 'base'),      # manipulator only accepts 'base'
                ('pick_z_mm', 0.0),            # tray surface z (global)
                # TF frame names (tree: global_frame -> tray -> target,
                # tray -> camera 1)
                ('tray_frame', 'tray'),
                ('target_frame', 'pick_target'),
                ('camera1_frame', 'camera1_optical'),
                ('cam1_height_mm', 330.0),     # camera 1 above the tray
                # every piece camera 1 sees, in the tray frame (Detection3DArray).
                # Not /fastener_localiser/detections: fastener_localiser
                # (localiser_node.py) publishes that one for task_manager
                ('localiser_topic', '/fastener_detector/pieces')):
            self.declare_parameter(name, value)
        self.tray_pose = None                  # set by camera 2's worker
        # tray_global_coord.txt / piece_global_coord.txt (coord_files.py)
        rp = RecorderParams()
        for name, value in (('coord_output_dir', '~/ws'),
                            ('tray_move_mm', rp.tray_move_mm),
                            ('tray_move_deg', rp.tray_move_deg),
                            ('piece_move_mm', rp.piece_move_mm),
                            ('settle_checks', rp.settle_checks),
                            ('lost_checks', rp.lost_checks)):
            self.declare_parameter(name, value)
            if hasattr(rp, name):
                setattr(rp, name, type(value)(self.get_parameter(name).value))
        self.recorder = CoordRecorder(str(self.param('coord_output_dir')), rp)
        self.get_logger().info(
            f'writing {TRAY_FILE} and {PIECE_FILE} to '
            f'{self.recorder.out_dir}')
        # how the white rectangle is found
        self.wparams = WorkAreaParams()
        for field, value in vars(WorkAreaParams()).items():
            self.declare_parameter('white_rect_' + field, value)
            setattr(self.wparams, field, type(value)(
                self.get_parameter('white_rect_' + field).value))
        # ArUco markers
        self.aparams = ArucoParams()
        for name, value in (('aruco_enabled', True),
                            ('aruco_dictionary', 'auto'),
                            ('aruco_marker_length_m', 0.0),
                            ('camera_fx', 0.0), ('camera_fy', 0.0),
                            ('camera_cx', 0.0), ('camera_cy', 0.0)):
            self.declare_parameter(name, value)
        self._load_aruco_params()

        # ---- washer or hex bolt? thickness from the wrist RealSense depth
        # (Tony's check, thickness.py; the same as fastener_localiser in
        # nodes mode). Camera 1 only. '' = off, or the Windows stream's URL
        # (webcam_http_server.py --realsense serves /depth)
        self.declare_parameter('depth_source', '')
        self.tparams = ThicknessParams()
        for name, value in vars(ThicknessParams()).items():
            self.declare_parameter(name, value)
            setattr(self.tparams, name,
                    type(value)(self.get_parameter(name).value))
        src = str(self.get_parameter('depth_source').value).strip()
        self.depth_client = HttpDepthClient(src) \
            if src.startswith(('http://', 'https://')) else None
        if src and self.depth_client is None:
            self.get_logger().warn(
                f"depth_source '{src}': only a URL works here (topic: "
                'fastener_localiser, mode:=nodes) - thickness check off')
        self.pub_thick = self.create_publisher(String, '~/thickness', 10)
        # ---- depth view for the control panel's Depth tab (depth_view.py):
        # the wrist depth coloured by height above the tray, every part's
        # box + thickness, and the part the task manager chose to pick
        # (/task_manager/target) highlighted - or, while no pick is under
        # way, the one it would pick next (/task_manager/next_pick: nearest
        # the robot, the task manager's rule, not this detector's own
        # screw -> bolt -> washer target). Only drawn while someone looks
        # (live), plus once per chosen part (latched ~/depth_image/chosen)
        for name, value in (('depth_view_mode', 'height'),   # | distance
                            ('depth_view_max_mm', 12.0),
                            ('depth_view_width', 640),
                            ('pick_target_topic', '/task_manager/target'),
                            ('next_pick_topic', '/task_manager/next_pick')):
            self.declare_parameter(name, value)
        self.last_depth = (None, 'no depth fetched yet', -1e9)
        # depth smoothing on the wrist stream (webcam_http_server.py
        # /filters), kept as set here: the spatial filter smooths away steps
        # smaller than its delta (RealSense default 20 mm flattens washers
        # and nuts). Control panel Depth tab
        for name, value in (('depth_spatial_filter', False),
                            ('depth_smooth_delta_mm', 2),
                            ('depth_spatial_passes', 1),
                            ('depth_temporal_filter', True)):
            self.declare_parameter(name, value)
        self._filters_sent = -1e9
        self.pick_target = None          # last /task_manager/target (dict)
        self.next_pick = None            # last /task_manager/next_pick
        self._chosen_seq = None          # its seq, once snapshotted
        self.pub_depth = self.create_publisher(
            CompressedImage, '~/depth_image/compressed',
            qos_profile_sensor_data)
        latched_img = QoSProfile(depth=1,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_depth_chosen = self.create_publisher(
            CompressedImage, '~/depth_image/chosen/compressed', latched_img)
        self.create_subscription(
            String, str(self.param('pick_target_topic')),
            self._on_pick_target, latched_img)
        self.create_subscription(
            String, str(self.param('next_pick_topic')),
            self._on_next_pick, latched_img)
        if self.depth_client is not None:
            self.get_logger().info(
                f'washer / hex bolt checked by thickness (<= '
                f'{self.tparams.washer_max_mm:g} mm washer, >= '
                f'{self.tparams.bolt_min_mm:g} mm hex bolt), depth from '
                f'{self.depth_client.url}')

        self.cparams = ClassifierParams()
        for name, value in self.cparams.as_dict().items():
            self.declare_parameter(name, value)
            setattr(self.cparams, name,
                    type(value)(self.get_parameter(name).value))
        self.add_on_set_parameters_callback(self._on_params)

        self.pub_target = self.create_publisher(PoseStamped,
                                                '~/target_pose', 10)
        self.pub_target_json = self.create_publisher(String,
                                                     '~/target_json', 10)
        self.pub_tray = self.create_publisher(PoseStamped, '~/tray_pose', 10)
        self.pub_pieces = self.create_publisher(
            Detection3DArray, str(self.param('localiser_topic')), 10) \
            if HAVE_VISION_MSGS else None
        self.tf_out = TransformBroadcaster(self)
        # camera 1 keeps the original topic names; camera 2 uses ~/cam2/...
        self.pubs = []
        for i in range(NUM_SOURCES):
            ns = '~/' if i == 0 else f'~/cam{i + 1}/'
            self.pubs.append({
                'json': self.create_publisher(
                    String, ns + 'detections_json', 10),
                'aruco': self.create_publisher(
                    String, ns + 'aruco_markers', 10),
                'jpg': self.create_publisher(
                    CompressedImage, ns + 'annotated_image/compressed',
                    qos_profile_sensor_data),
                'det': self.create_publisher(
                    Detection2DArray, ns + 'detections', 10)
                if HAVE_VISION_MSGS else None,
                'frame_id': 'camera' if i == 0 else f'camera{i + 1}',
            })

        self.yolo = None
        if self.get_parameter('backend').value == 'yolo' and YoloBackend:
            path = self.get_parameter('yolo_model').value
            try:
                self.yolo = YoloBackend(path,
                                        self.get_parameter('yolo_conf').value,
                                        self.get_parameter('yolo_device').value)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'YOLO model "{path}" failed: {e}; '
                                        'using classical backend')

    _ARUCO_MAP = {'aruco_enabled': 'enabled', 'aruco_dictionary': 'dictionary',
                  'aruco_marker_length_m': 'marker_length_m',
                  'camera_fx': 'fx', 'camera_fy': 'fy',
                  'camera_cx': 'cx', 'camera_cy': 'cy'}

    def _load_aruco_params(self):
        for ros_name, field in self._ARUCO_MAP.items():
            cur = getattr(self.aparams, field)
            setattr(self.aparams, field,
                    type(cur)(self.get_parameter(ros_name).value))

    def _on_params(self, params):
        for p in params:
            if p.name in self.roles:
                self.roles[p.name] = bool(p.value)
            if p.name.startswith('white_rect_') and \
                    hasattr(self.wparams, p.name[len('white_rect_'):]):
                field = p.name[len('white_rect_'):]
                cur = getattr(self.wparams, field)
                try:
                    setattr(self.wparams, field, type(cur)(p.value))
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False, reason=f'bad value for {p.name}')
            if p.name in self._ARUCO_MAP:
                field = self._ARUCO_MAP[p.name]
                cur = getattr(self.aparams, field)
                try:
                    setattr(self.aparams, field, type(cur)(p.value))
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False, reason=f'bad value for {p.name}')
            if hasattr(self.tparams, p.name):
                cur = getattr(self.tparams, p.name)
                try:
                    setattr(self.tparams, p.name, type(cur)(p.value))
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False, reason=f'bad value for {p.name}')
            if hasattr(self.cparams, p.name):
                cur = getattr(self.cparams, p.name)
                try:
                    setattr(self.cparams, p.name, type(cur)(p.value))
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False, reason=f'bad value for {p.name}')
        return SetParametersResult(successful=True)

    def param(self, name):
        return self.get_parameter(name).value

    def check_thickness(self, dets, shape):
        """Washers / hex bolts relabelled by their measured thickness
        (camera 1, the wrist RealSense). Changes the detections' labels in
        place; a check is published on ~/thickness (JSON)."""
        if self.depth_client is None or \
                not any(d.label in (WASHER, HEX_BOLT) for d in dets):
            return dets
        frame = self.depth_client.fetch()
        why = '' if frame is not None else self.depth_client.error
        self.last_depth = (frame, why, time.monotonic())
        self.sync_depth_filters()
        if frame is None:
            self.get_logger().warn(f'thickness check skipped: {why}',
                                   throttle_duration_sec=5.0)
        dicts = [{'label': d.label, 'bbox': list(d.bbox)} for d in dets]
        out, report = verify_detections(dicts, frame,
                                        [int(shape[1]), int(shape[0])],
                                        self.tparams)
        notes = {r['index']: r['note'] for r in report}
        for i, (d, o) in enumerate(zip(dets, out)):
            if o.get('thickness_mm') is not None:
                d.info['thickness_mm'] = float(o['thickness_mm'])
            if i in notes:
                d.info['thickness_note'] = notes[i]
            if o['label'] != d.label:
                self.get_logger().info(
                    f'{d.label} at box {list(d.bbox)} is '
                    f'{o["thickness_mm"]:.1f} mm thick -> {o["label"]}')
                d.label = o['label']
        self.pub_thick.publish(String(data=json.dumps(
            {'stamp': time.time(), 'depth': why or 'ok', 'checks': report})))
        self._log_thickness(why, report, frame, shape)
        return dets

    def wanted_depth_filters(self) -> dict:
        return {'spatial': bool(self.param('depth_spatial_filter')),
                'delta': int(self.param('depth_smooth_delta_mm')),
                'magnitude': int(self.param('depth_spatial_passes')),
                'temporal': bool(self.param('depth_temporal_filter'))}

    def sync_depth_filters(self):
        """Make the stream use the depth_* filter parameters (the stream
        reports its settings with every depth picture; at most every 2 s)."""
        c = self.depth_client
        if c is None or c.filters is None:
            return
        want = self.wanted_depth_filters()
        if all(c.filters.get(k) == v for k, v in want.items()):
            return
        if time.monotonic() - self._filters_sent < 2.0:
            return
        self._filters_sent = time.monotonic()
        now = set_stream_filters(c, want)
        if now is None:
            self.get_logger().warn(
                f'could not set the depth filters on {c.base}/filters',
                throttle_duration_sec=10.0)
        else:
            self.get_logger().info(f'depth filters on the wrist stream: {now}')

    def _log_thickness(self, why, report, frame, shape):
        """Every thickness check, with why each part did or did not get a
        thickness, appended to <workspace>/logs/thickness.txt (else
        ~/.ros/c2_thickness.txt), so a missing thickness can be traced.
        At most every 2 s, plus whenever the result changes."""
        now = time.monotonic()
        key = (why, tuple((r['label'], r['note']) for r in report))
        last = getattr(self, '_thick_log_last', (None, -1e9))
        if key == last[0] and now - last[1] < 2.0:
            return
        if key != last[0] or now - last[1] >= 2.0:
            self._thick_log_last = (key, now)
        f = getattr(self, '_thick_log', None)
        if f is None:
            path = None
            try:
                from ament_index_python.packages import \
                    get_package_share_directory
                ws = os.path.abspath(os.path.join(
                    get_package_share_directory('fastener_detector'),
                    '..', '..', '..', '..'))
                os.makedirs(os.path.join(ws, 'logs'), exist_ok=True)
                path = os.path.join(ws, 'logs', 'thickness.txt')
            except Exception:       # noqa: BLE001
                path = os.path.expanduser('~/.ros/c2_thickness.txt')
            try:
                f = self._thick_log = open(path, 'a', buffering=1)
                f.write(f"\n===== thickness checks {time.strftime('%Y-%m-%d %H:%M:%S')}"
                        f" (depth {self.depth_client.url}) =====\n")
            except OSError:
                self._thick_log = False
                return
        if not f:
            return
        depth = 'NO DEPTH: ' + why if why else (
            f'depth {frame.size[0]}x{frame.size[1]}, scale {frame.depth_scale:g}, '
            f'fx {frame.fx:.0f}, filters {self.depth_client.filters}'
            if frame is not None else 'no frame')
        f.write(f"{time.strftime('%H:%M:%S')}  camera {shape[1]}x{shape[0]}, {depth}\n")
        for r in report:
            f.write(f"    {r['colour_label']:9s} box {r['bbox']}  "
                    f"height {r['height_mm']} mm  -> {r['label']}: {r['note']}\n")

    # ---------------- depth view (control panel Depth tab) ---------------- #
    def _on_pick_target(self, msg):
        try:
            t = json.loads(msg.data)
        except ValueError:
            return
        self.pick_target = t if isinstance(t, dict) else None

    def _on_next_pick(self, msg):
        try:
            t = json.loads(msg.data)
        except ValueError:
            return
        self.next_pick = t if isinstance(t, dict) else None

    def _target_for_view(self):
        """The part the task manager chose (kind 'chosen') or, with no
        pick under way, the one it would pick next (kind 'next'), with its
        tray position in mm (only if it is in this detector's tray frame);
        None if neither."""
        t = self.pick_target
        if t and t.get('active'):
            t = dict(t, kind='chosen')
        elif self.next_pick and self.next_pick.get('active'):
            t = dict(self.next_pick, kind='next')
        else:
            return None
        if str(t.get('frame', '')) == str(self.param('tray_frame')) and \
                t.get('x') is not None and t.get('y') is not None:
            t['local_mm'] = [float(t['x']) * 1000.0, float(t['y']) * 1000.0]
        return t

    def publish_depth_view(self, dets, coords, shape):
        """Camera 1: the depth picture with the parts and the chosen one,
        on ~/depth_image/compressed (while subscribed) and, the first time
        the chosen part is found in it, ~/depth_image/chosen/compressed."""
        target = self._target_for_view()
        seq = target.get('seq') if target else None
        live = self.pub_depth.get_subscription_count() > 0
        want_chosen = target is not None and target['kind'] == 'chosen' \
            and seq != self._chosen_seq and target.get('local_mm') is not None
        if not live and not want_chosen:
            return
        frame, why, t = self.last_depth
        if self.depth_client is None:
            frame, why = None, ('depth_source is off (set it to the wrist '
                                'stream URL started with --realsense)')
        elif (frame is None and time.monotonic() - t > 3.0) or \
                (frame is not None and time.monotonic() - t > 0.5):
            # a failed fetch is retried every 3 s at most (it can take the
            # whole HTTP timeout, which would slow the detection down)
            frame = self.depth_client.fetch()
            why = '' if frame is not None else self.depth_client.error
            self.last_depth = (frame, why, time.monotonic())
            self.sync_depth_filters()
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'wrist_depth'
        if frame is None:
            if live:
                self.pub_depth.publish(to_jpeg_msg(
                    placeholder(why or 'no depth', target=target), header))
            return
        pieces = {}
        for pc in (coords or {}).get('pieces', []) or []:
            if pc.get('bbox'):
                pieces[tuple(pc['bbox'])] = pc
        parts = []
        for d in dets:
            if d.label not in CLASS_COLOURS or d.label == 'other':
                continue
            pc = pieces.get(tuple(int(v) for v in d.bbox))
            parts.append(ViewPart(
                d.label, tuple(d.bbox), d.info.get('thickness_mm'),
                str(d.info.get('thickness_note', '')),
                tuple(pc['local_mm']) if pc else None))
        vp = ViewParams(str(self.param('depth_view_mode')),
                        float(self.param('depth_view_max_mm')),
                        int(self.param('depth_view_width')))
        img, info = render_depth_view(frame, parts, (shape[1], shape[0]),
                                      target, vp, CLASS_COLOURS,
                                      self.tparams)
        msg = to_jpeg_msg(img, header)
        if live:
            self.pub_depth.publish(msg)
        if want_chosen and info['target_index'] is not None:
            self.pub_depth_chosen.publish(msg)
            self._chosen_seq = seq

    def _pose_msg(self, x_mm, y_mm, z_mm, q):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(self.param('global_frame'))
        msg.pose.position.x = x_mm / 1000.0
        msg.pose.position.y = y_mm / 1000.0
        msg.pose.position.z = z_mm / 1000.0
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = q
        return msg

    def _tf(self, parent, child, x_mm, y_mm, z_mm, q):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = str(parent)
        t.child_frame_id = str(child)
        t.transform.translation.x = x_mm / 1000.0
        t.transform.translation.y = y_mm / 1000.0
        t.transform.translation.z = z_mm / 1000.0
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = q
        self.tf_out.sendTransform(t)

    @staticmethod
    def _yaw_q(deg):
        h = math.radians(deg) / 2
        return (0.0, 0.0, math.sin(h), math.cos(h))

    def publish_tray(self, pose):
        """Tray frame = marker 0's centre on the tray surface, x towards
        marker 3, z up. Topic + TF global_frame -> tray_frame."""
        z = float(self.param('pick_z_mm'))
        q = self._yaw_q(pose.angle)
        self.pub_tray.publish(self._pose_msg(pose.ox, pose.oy, z, q))
        self._tf(self.param('global_frame'), self.param('tray_frame'),
                 pose.ox, pose.oy, z, q)

    def publish_target(self, result):
        """One piece at a time (screws -> bolts -> washers)."""
        t = result.get('target')
        saved = self.recorder.piece_info()
        self.pub_target_json.publish(String(data=json.dumps({
            'target': t, 'remaining': result.get('remaining'),
            'tray': result.get('tray'), 'camera1': result.get('camera1'),
            'status': result.get('status'), 'saved_piece': saved})))
        tray_f = self.param('tray_frame')
        self.publish_pieces(result, tray_f)
        if t is not None:
            # TF tray -> target (yaw = the screw's direction, 0 otherwise)
            lx, ly = t['local_mm']
            self._tf(tray_f, self.param('target_frame'), lx, ly, 0.0,
                     self._yaw_q(t.get('local_angle_deg', 0.0)))
        # the robot only gets a target that has settled (same numbers as
        # piece_global_coord.txt): not while the piece or tray is moving
        if saved['valid']:
            gx, gy = saved['global_mm']
            self.pub_target.publish(self._pose_msg(
                gx, gy, float(self.param('pick_z_mm')),
                pick_quaternion(saved['global_angle_deg'])))
        cam = result.get('camera1')
        if cam is not None:
            # where camera 1 is, seen from the tray (optical frame: z
            # looking down into the tray, x = picture right)
            self._tf(tray_f, self.param('camera1_frame'), cam['xy_mm'][0],
                     cam['xy_mm'][1], float(self.param('cam1_height_mm')),
                     pick_quaternion(cam['yaw_deg']))

    def publish_pieces(self, result, tray_f):
        """All pieces camera 1 sees, tray-local metres, as Detection3DArray
        (what task_manager reads: it picks the most confident one and counts
        them to check a pick worked). Only sent while the tray markers are
        seen, so a covered tray never reads as an empty one."""
        if self.pub_pieces is None or 'tray_markers_seen' not in result:
            return
        msg = Detection3DArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = str(tray_f)
        for p in result.get('pieces', []):
            lx, ly = p['local_mm']
            q = self._yaw_q(p.get('local_angle_deg', 0.0))
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = p['label']
            hyp.hypothesis.score = float(p['score'])
            hyp.pose.pose.position.x = lx / 1000.0
            hyp.pose.pose.position.y = ly / 1000.0
            (hyp.pose.pose.orientation.x, hyp.pose.pose.orientation.y,
             hyp.pose.pose.orientation.z, hyp.pose.pose.orientation.w) = q
            det = Detection3D()
            det.header = msg.header
            det.id = p['label']
            det.bbox.center = hyp.pose.pose
            # measured thickness (wrist depth, washers / nuts) as the box
            # height, metres; 0 = not measured. task_manager passes it on
            # with its chosen part (/task_manager/target)
            if p.get('thickness_mm') is not None:
                det.bbox.size.z = float(p['thickness_mm']) / 1000.0
            det.results.append(hyp)
            msg.detections.append(det)
        self.pub_pieces.publish(msg)

    def publish(self, dets, annotated, latency_ms, stamp_sec, smoother=None,
                markers=(), cam=0, extra=None):
        pubs = self.pubs[cam]
        counts = {c: 0 for c in ALL_CLASSES}
        items = []
        for d in dets:
            counts[d.label] = counts.get(d.label, 0) + 1
            items.append({'label': d.label, 'score': round(d.score, 3),
                          'bbox': [int(v) for v in d.bbox],
                          'info': {k: (round(v, 4) if isinstance(v, float)
                                       else v) for k, v in d.info.items()}})
        steady = smoother.update(counts) if smoother is not None else counts
        data = {'stamp': stamp_sec, 'camera': cam + 1,
                'backend': 'yolo' if self.yolo else 'classical',
                'latency_ms': round(latency_ms, 1),
                'counts': counts, 'steady_counts': steady,
                'detections': items,
                'aruco': [m.to_dict() for m in markers]}
        if extra:
            data.update(extra)
        pubs['json'].publish(String(data=json.dumps(data)))
        pubs['aruco'].publish(String(data=json.dumps(
            {'stamp': stamp_sec, 'camera': cam + 1,
             'markers': data['aruco']})))
        header = None
        if pubs['det'] is not None or \
                pubs['jpg'].get_subscription_count() > 0:
            header = Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = pubs['frame_id']
        if pubs['det'] is not None:
            pubs['det'].publish(DetectorNode._to_vision_msgs(dets, header))
        if pubs['jpg'].get_subscription_count() > 0:
            pubs['jpg'].publish(to_jpeg_msg(annotated, header))
        return data


# ---------------------------------------------------------------------- #
# Worker: read -> skip -> detect -> draw, off the GUI thread
# ---------------------------------------------------------------------- #
# a grab() quicker than this returned a frame that was already queued up
STALE_GRAB_S = 0.004
# ...but never skip more than this many in a row (some drivers always
# return instantly)
MAX_STALE_RUN = 8


class _SharedFinder:
    """Hands the tray locator the rectangle the part finder already found
    this check, instead of searching twice."""

    def __init__(self, finder):
        self.finder = finder

    def update(self, frame):
        return self.finder.last


class Worker(QtCore.QObject):
    result = Signal(object, dict)   # image to show, info dict
    finished = Signal(str)          # reason
    shrinking = Signal(int, int)    # frames done, total (0, 0 = finished)

    def __init__(self, ros: FastenerRosNode, cam: int = 0):
        super().__init__()
        self.ros = ros
        self.cam = cam                  # 0 = source 1, 1 = second webcam
        self.classifier = FastenerClassifier(ros.cparams)
        self.work_area = WorkAreaFinder(ros.wparams)
        param = getattr(ros, 'param', None) or \
            (lambda n: ros.get_parameter(n).value)
        self.tray_loc = TrayLocator(param)
        self.part_loc = PartLocator(param, lambda: ros.tray_pose)
        self._loc = {}
        self.aruco = ArucoDetector(ros.aparams)
        self.thread = None
        self.stop_flag = threading.Event()
        self.paused = False
        self.every = int(ros.get_parameter('detect_every').value)
        self.realtime = True
        self.loop = True
        self.view = 'Annotated'
        self.max_width = int(ros.get_parameter('max_width').value)
        self.smoother = CountSmoother(
            int(ros.get_parameter('smooth_checks').value))
        self.shrink = bool(ros.get_parameter('shrink_videos').value)
        # set by the window once it has painted the last frame, so a fast
        # camera can't pile frames up in the Qt queue (which is lag too)
        self._gui_ready = threading.Event()
        self._gui_ready.set()
        self._guard = None              # arm guard preview (overlay)
        self._guard_reset = False

    def start(self, source: str):
        self.stop()
        self.stop_flag.clear()
        self.paused = False
        self._gui_ready.set()
        self.thread = threading.Thread(target=self._run, args=(source,),
                                       daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_flag.set()
        if self.thread is not None and \
                self.thread is not threading.current_thread():
            self.thread.join(timeout=3.0)
        self.thread = None

    def _open(self, source):
        url = source[len('camera:'):] if source.startswith('camera:') else ''
        if url.startswith(('http://', 'https://')) and not stream_is_up(url):
            # quick check: opening a dead URL can block for many seconds
            raise RuntimeError(f'stream not up (yet): {url}')
        cap, is_cam = open_capture(source)
        if is_cam:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            w = self.ros.get_parameter('width').value
            h = self.ros.get_parameter('height').value
            if w > 0 and h > 0:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            fps = float(self.ros.get_parameter('camera_fps').value)
            if fps > 0:
                cap.set(cv2.CAP_PROP_FPS, fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # not every driver obeys
            got = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                   int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
            if w > 0 and h > 0 and got != (w, h):
                self.ros.get_logger().warn(
                    f'camera {self.cam + 1} ({source}) does not support '
                    f'{w}x{h}, using '
                    f'{got[0]}x{got[1]} instead')
            else:
                self.ros.get_logger().info(
                    f'camera {self.cam + 1} ({source}) resolution '
                    f'{got[0]}x{got[1]}')
        return cap, is_cam

    @property
    def detect_parts(self):
        return self.ros.roles.get(f'cam{self.cam + 1}_detect_parts', True)

    @property
    def white_rect_only(self):
        return self.ros.roles.get(f'cam{self.cam + 1}_white_rect_only', False)

    @property
    def find_tray(self):
        return self.ros.roles.get(f'cam{self.cam + 1}_find_tray', False)

    @property
    def guard_overlay(self):
        return self.ros.roles.get(f'cam{self.cam + 1}_guard_overlay', False)

    def reset_guard(self):
        """Relearn the overlay's background (from the worker thread)."""
        self._guard_reset = True

    def _guard_draw(self, frame, shown, markers):
        """Arm guard debug overlay: the workspace_guard node's algorithm and
        settings, run here on this camera's frames, so false positives can
        be seen on the live picture. Only a preview - the robot listens to
        the workspace_guard node, not to this."""
        if not self.guard_overlay or self.view == 'Raw' or shown.ndim != 3:
            self._guard = None          # start fresh when switched back on
            return shown
        try:
            if self._guard is None:
                self._guard = guard_from_settings(save_table=False)
            if self._guard_reset:
                self._guard_reset = False
                self._guard.reset()
            res = self._guard.process(frame, markers=markers or None)
            if shown is frame:
                shown = frame.copy()
            return draw_guard(shown, res, debug=True)
        except Exception as e:          # never let the overlay stop the video
            self.ros.get_logger().error(
                f'camera {self.cam + 1}: guard overlay failed: {e}',
                throttle_duration_sec=5.0)
            return shown

    @property
    def coordinates(self):
        return self.detect_parts and self.white_rect_only and \
            self.ros.roles.get(f'cam{self.cam + 1}_coordinates', False)

    def _extra(self):
        """Extra JSON fields: what was looked for, and where."""
        out = {'parts_enabled': bool(self.detect_parts)}
        out.update(self._loc)
        if self.detect_parts and self.white_rect_only:
            q = self.work_area.last
            out['work_area'] = None if q is None else \
                [[round(float(x), 1), round(float(y), 1)] for x, y in q]
            out['work_area_seen'] = bool(self.work_area.found_now)
        return out

    def _run(self, source):
        self.smoother.reset()
        self.work_area.reset()
        self.tray_loc.reset()
        self.part_loc.reset()
        self._loc = {}
        # ---- shrink a big video file once (cached for later runs) ----
        if self.shrink and not source.startswith('camera:') and \
                needs_shrink(source, self.max_width):
            self.shrinking.emit(0, video_size(source)[2])
            try:
                source = shrink_video(
                    source, self.max_width,
                    progress=lambda d, t: self.shrinking.emit(d, t),
                    cancel=self.stop_flag)
            except InterruptedError:
                self.shrinking.emit(0, 0)
                return
            except (RuntimeError, OSError) as e:
                # not fatal: carry on with the original file
                self.ros.get_logger().warn(f'could not shrink video: {e}')
            self.shrinking.emit(0, 0)
        try:
            cap, is_cam = self._open(source)
        except RuntimeError as e:
            self.finished.emit(str(e))
            return
        try:
            if is_cam:
                reason = self._run_camera(cap)
            else:
                reason = self._run_file(cap)
        finally:
            cap.release()
        if not self.stop_flag.is_set():
            self.finished.emit(reason)

    # ---------------------------------------------------------------- #
    def _shrink_frame(self, frame):
        max_w = int(self.max_width)
        if max_w > 0 and frame.shape[1] > max_w:
            s = max_w / frame.shape[1]
            frame = cv2.resize(frame, None, fx=s, fy=s,
                               interpolation=cv2.INTER_AREA)
        return frame

    def _detect(self, frame):
        """Detection, then coordinates (tray pose / part positions)."""
        t0 = time.perf_counter()
        dets, markers, _ = self._detect_parts(frame)
        if self.cam == 0 and dets:
            try:                         # washer / hex bolt by thickness
                dets = self.ros.check_thickness(dets, frame.shape)
            except Exception as e:      # never let it stop the detection
                self.ros.get_logger().error(f'thickness check failed: {e}',
                                            throttle_duration_sec=5.0)
        loc = {}
        try:
            rec = self.ros.recorder
            rec.set_dir(str(self.ros.param('coord_output_dir')))
            if self.find_tray:
                loc = self.tray_loc.update(frame, markers, self.tray_finder)
                seen = self.tray_loc.pose is not None and \
                    self.tray_loc.status.startswith('ok')
                if seen:
                    self.ros.tray_pose = self.tray_loc.pose
                    self.ros.publish_tray(self.tray_loc.pose)
                # tray_global_coord.txt (handles the tray being moved)
                rec.update_tray(self.tray_loc.pose if seen else None)
            if self.coordinates:
                coords = self.part_loc.update(frame, dets, markers)
                # piece_global_coord.txt (handles the piece being moved)
                rec.update_piece(coords.get('target') if str(
                    coords.get('status', '')).startswith('ok') else None)
                loc = {'coords': coords}
                self.ros.publish_target(coords)
        except Exception as e:      # never let maths stop the video
            self.ros.get_logger().error(
                f'camera {self.cam + 1}: coordinates failed: {e}')
        if self.cam == 0:
            try:                    # control panel Depth tab
                self.ros.publish_depth_view(dets, loc.get('coords'),
                                            frame.shape)
            except Exception as e:  # never let it stop the detection
                self.ros.get_logger().error(f'depth view failed: {e}',
                                            throttle_duration_sec=5.0)
        self._loc = loc
        return dets, markers, (time.perf_counter() - t0) * 1000.0

    @property
    def tray_finder(self):
        # camera 2 may also look for parts inside the rectangle: share the
        # finder then, otherwise use its own
        if self.detect_parts and self.white_rect_only:
            return _SharedFinder(self.work_area)
        if not hasattr(self, '_tray_finder'):
            self._tray_finder = WorkAreaFinder(self.ros.wparams)
        return self._tray_finder

    def _detect_parts(self, frame):
        """ArUco markers first, then fasteners (ignoring the marker
        squares). Returns detections, markers, detect time (ms)."""
        t0 = time.perf_counter()
        markers = self.aruco.detect(frame)
        if not self.detect_parts:           # e.g. camera 2: markers only
            self.classifier.last_mask = None
            return [], markers, (time.perf_counter() - t0) * 1000.0
        exclude = self.aruco.marker_mask(frame.shape, markers) \
            if markers else None
        inside = None
        if self.white_rect_only:
            quad = self.work_area.update(frame)
            if quad is None:                # no white rectangle: no parts
                self.classifier.last_mask = None
                return [], markers, (time.perf_counter() - t0) * 1000.0
            inside = self.work_area.inside_mask(frame.shape, quad)
            # everything outside the rectangle is ignored (painted over
            # with the paper colour, like the ArUco markers)
            outside = cv2.bitwise_not(inside)
            exclude = outside if exclude is None else \
                cv2.bitwise_or(exclude, outside)
        if self.ros.yolo is not None:
            dets = self.ros.yolo.detect(frame)
        else:
            dets = self.classifier.detect(frame, exclude)
        if inside is not None:
            dets = WorkAreaFinder.keep_inside(dets, inside)
        return dets, markers, (time.perf_counter() - t0) * 1000.0

    def _draw(self, frame, dets, markers):
        """Returns (image to show, annotated image)."""
        if self.view == 'Raw':
            return frame, frame
        if self.detect_parts:
            annotated = draw_detections(frame.copy(), dets)
            if self.white_rect_only:
                draw_work_area(annotated, self.work_area.last,
                               self.work_area.found_now)
        else:
            annotated = frame.copy()
        annotated = draw_markers(annotated, markers)
        if self.find_tray:
            self.tray_loc.draw(annotated)
        if self.coordinates:
            self.part_loc.draw(annotated)
        shown = annotated
        if self.view == 'Threshold mask' and \
                self.classifier.last_mask is not None:
            shown = self.classifier.last_mask
        return shown, annotated

    # ---------------------------------------------------------------- #
    def _run_file(self, cap):
        total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        native = cap.get(cv2.CAP_PROP_FPS)
        fps = native if 1 <= native <= 240 else 30.0
        pos = 0          # index of the next frame in the source
        done_count = 0
        rate_t, rate_n, proc_rate = time.monotonic(), 0, 0.0

        while not self.stop_flag.is_set():
            if self.paused:
                time.sleep(0.05)
                continue
            every = max(1, int(self.every))
            t0 = time.perf_counter()

            # ---- jump to the next frame we want ----
            # grab() advances without converting the frame: cheap
            ok = True
            if done_count > 0:
                for _ in range(every - 1):
                    ok = cap.grab()
                    pos += 1
                    if not ok:
                        break
            frame = None
            if ok:
                ok, frame = cap.read()
                pos += 1
            if not ok or frame is None:
                if self.loop and done_count > 0:
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    pos, done_count = 0, 0
                    continue
                return 'end of video'
            t_read = time.perf_counter()
            frame = self._shrink_frame(frame)

            dets, markers, det_ms = self._detect(frame)
            t_det = time.perf_counter()
            shown, annotated = self._draw(frame, dets, markers)
            shown = self._guard_draw(frame, shown, markers)
            t_draw = time.perf_counter()

            data = self.ros.publish(dets, annotated, det_ms, pos / fps,
                                    self.smoother, markers, cam=self.cam,
                                    extra=self._extra())
            done_count += 1
            rate_n += 1
            now = time.monotonic()
            if now - rate_t >= 1.0:
                proc_rate = rate_n / (now - rate_t)
                rate_t, rate_n = now, 0

            info = {'data': data, 'pos': pos, 'total': total,
                    'is_cam': False, 'every': every,
                    'read_ms': (t_read - t0) * 1000.0,
                    'detect_ms': det_ms,
                    'draw_ms': (t_draw - t_det) * 1000.0,
                    'rate': proc_rate,
                    'size': f'{frame.shape[1]}x{frame.shape[0]}'}
            self.result.emit(shown, info)

            # ---- keep a video file at normal speed if asked ----
            if self.realtime:
                wait = every / fps - (time.perf_counter() - t0)
                if wait > 0:
                    self.stop_flag.wait(wait)
        return 'stopped'

    # ---------------------------------------------------------------- #
    def _run_camera(self, cap):
        """Live camera: two jobs running side by side.

        * this thread reads EVERY camera frame and shows it straight away,
          with the most recent detections drawn on top -> smooth picture
        * a helper thread runs the (slow) detection on the newest frame
          whenever it is free -> counts update in the background

        So the picture never waits for detection, and detection never
        works on an old, queued-up frame."""
        lock = threading.Lock()
        job_ready = threading.Event()
        state = {'job': None,            # frame waiting to be checked
                 'busy': False,
                 'dets': [], 'markers': [],
                 'info': None}
        rates = {'checks': 0.0}

        def detector_loop():
            rate_t, rate_n = time.monotonic(), 0
            while not self.stop_flag.is_set():
                if not job_ready.wait(0.1):
                    continue
                with lock:
                    frame = state['job']
                    state['job'] = None
                    job_ready.clear()
                if frame is None:
                    continue
                try:
                    dets, markers, det_ms = self._detect(frame)
                    t1 = time.perf_counter()
                    _, annotated = self._draw(frame, dets, markers)
                    draw_ms = (time.perf_counter() - t1) * 1000.0
                    data = self.ros.publish(dets, annotated, det_ms,
                                            time.time(), self.smoother,
                                            markers, cam=self.cam,
                                            extra=self._extra())
                except Exception as e:      # keep the preview alive
                    self.ros.get_logger().error(
                        f'camera {self.cam + 1}: detection failed: {e}')
                    with lock:
                        state['busy'] = False
                    continue
                rate_n += 1
                now = time.monotonic()
                if now - rate_t >= 1.0:
                    rates['checks'] = rate_n / (now - rate_t)
                    rate_t, rate_n = now, 0
                with lock:
                    state['dets'], state['markers'] = dets, markers
                    state['info'] = {'data': data, 'detect_ms': det_ms,
                                     'draw_ms': draw_ms}
                    state['busy'] = False

        det_thread = threading.Thread(target=detector_loop, daemon=True)
        det_thread.start()

        n = 0                    # camera frames read
        last_check = -10 ** 9    # frame number of the last check started
        fps_t, fps_n, cam_fps = time.monotonic(), 0, 0.0
        fails = 0
        stale_run, dropped = 0, 0
        reason = 'stopped'
        try:
            while not self.stop_flag.is_set():
                # cap.read() would hand back the OLDEST frame waiting in the
                # driver / VirtualBox queue. If we ever fall behind, that
                # queue fills up and stays full = seconds of delay. So:
                # grab() frames without decoding them; one that arrives
                # instantly was already waiting (old) -> drop it; one we had
                # to wait for is the live frame -> decode and use it.
                t0 = time.perf_counter()
                ok = cap.grab()
                grab_s = time.perf_counter() - t0
                if not ok:
                    fails += 1
                    if fails > 30:           # ~ a second or more of nothing
                        reason = 'camera stopped delivering frames'
                        break
                    time.sleep(0.03)
                    continue
                fails = 0
                fps_n += 1
                now = time.monotonic()
                if now - fps_t >= 1.0:
                    cam_fps = fps_n / (now - fps_t)
                    fps_t, fps_n = now, 0
                if self.paused:
                    continue                 # keep draining so it stays live
                if grab_s < STALE_GRAB_S and stale_run < MAX_STALE_RUN:
                    stale_run += 1           # was queued up: skip it
                    dropped += 1
                    continue
                stale_run = 0
                ok, frame = cap.retrieve()
                if not ok or frame is None:
                    continue
                read_ms = (time.perf_counter() - t0) * 1000.0
                n += 1
                # how old the frame is, from the driver's timestamp (V4L2
                # uses the same clock as time.monotonic); None if unknown
                age = None
                ts = cap.get(cv2.CAP_PROP_POS_MSEC)
                if ts and ts > 0:
                    a = time.monotonic() - ts / 1000.0
                    if 0.0 <= a < 30.0:
                        age = a
                frame = self._shrink_frame(frame)
                every = max(1, int(self.every))

                # ---- hand the newest frame to the detector if it's free ----
                with lock:
                    if not state['busy'] and n - last_check >= every:
                        state['job'] = frame.copy()
                        state['busy'] = True
                        last_check = n
                        job_ready.set()
                    dets, markers = state['dets'], state['markers']
                    det_info = state['info']

                # ---- show this frame now, with the latest results ----
                if not self._gui_ready.is_set():
                    continue                 # window still painting: skip
                shown, _ = self._draw(frame, dets, markers)
                shown = self._guard_draw(frame, shown, markers)
                info = {'data': det_info['data'] if det_info else None,
                        'pos': n, 'total': 0, 'is_cam': True,
                        'every': every, 'read_ms': read_ms,
                        'detect_ms': det_info['detect_ms']
                        if det_info else 0.0,
                        'draw_ms': det_info['draw_ms'] if det_info else 0.0,
                        'rate': rates['checks'], 'cam_fps': cam_fps,
                        'age': age, 'dropped': dropped,
                        'size': f'{frame.shape[1]}x{frame.shape[0]}'}
                self._gui_ready.clear()
                self.result.emit(shown, info)
        finally:
            job_ready.set()
            det_thread.join(timeout=3.0)
        return reason


# ---------------------------------------------------------------------- #
# Headless: the same worker, run from the control panel instead of a window
# ---------------------------------------------------------------------- #
class _HeadlessCamera(QtCore.QObject):
    """One camera's worker without a window (camera 1 or 2), with its own
    source, running state and status topic (~/status, ~/cam2/status)."""

    RETRY_S = 5.0     # camera gone / stream not up yet: start again this often

    def __init__(self, ros: FastenerRosNode, cam: int, source: str, status_pub):
        super().__init__()
        self.ros = ros
        self.cam = cam                       # 0 = camera 1, 1 = camera 2
        self.worker = Worker(ros, cam)
        self.worker.result.connect(self._on_result)
        self.worker.finished.connect(self._on_finished)
        self.lock = threading.Lock()
        self.source = source
        self.running = False
        self.wanted = False         # started and not stopped by the operator
        self.reason = 'off' if not source else 'not started'
        self.reason_before_start = ''
        self.info = None
        self.info_time = 0.0
        self.finished_at = 0.0
        self.status_pub = status_pub

    def log(self, text, warn=False):
        msg = f'camera {self.cam + 1}: {text}'
        (self.ros.get_logger().warn if warn else self.ros.get_logger().info)(msg)

    def start(self, source=None):
        source = self.source if source is None else source
        with self.lock:
            retrying = self.wanted and source == self.source
            self.reason_before_start = self.reason
            self.source = source
            self.running = True
            self.wanted = True
            self.reason = 'starting'
            self.info = None
        if not retrying:
            self.log(f'detecting on {source}')
        self.worker.start(source)

    def stop(self):
        self.worker.stop()
        with self.lock:
            was = self.wanted
            self.running = False
            self.wanted = False
            self.reason = 'stopped'
        if was:
            self.log('stopped')

    def _on_result(self, _img, info):
        with self.lock:
            self.info = info
            self.info_time = time.monotonic()

    def _on_finished(self, reason):
        with self.lock:
            self.running = False
            repeat = reason == self.reason_before_start
            self.reason = reason
            self.finished_at = time.monotonic()
        if not repeat:      # say it once, not on every retry
            self.log(f'detection stopped: {reason} '
                     f'(trying again every {self.RETRY_S:.0f} s)', warn=True)

    def tick(self, settings):
        # the stream not up yet at launch, or it dropped out: keep trying
        with self.lock:
            retry = self.wanted and not self.running and \
                time.monotonic() - self.finished_at > self.RETRY_S
        if retry:
            self.start()
        # let the worker hand over one frame's info (it skips the drawing
        # for display otherwise, so this costs nothing between ticks)
        self.worker._gui_ready.set()
        with self.lock:
            info = dict(self.info) if self.info else {}
            age = time.monotonic() - self.info_time if self.info else None
            status = {'mode': 'headless', 'camera': self.cam + 1,
                      'running': self.running, 'source': self.source,
                      'reason': self.reason}
        data = info.get('data') or {}
        if self.running and age is not None and age > 5.0:
            status['reason'] = f'no frames for {age:.0f} s'
        elif self.running and info:
            status['reason'] = 'running'
        status.update({
            'checks_per_s': round(float(info.get('rate', 0.0)), 1),
            'cam_fps': round(float(info.get('cam_fps', 0.0)), 1),
            'detect_ms': round(float(info.get('detect_ms', 0.0)), 1),
            'frame_size': info.get('size', ''),
            'frame_age_s': None if info.get('age') is None
            else round(float(info['age']), 2),
            'dropped': int(info.get('dropped', 0)),
            'counts': data.get('steady_counts', {}),
            'parts_enabled': data.get('parts_enabled'),
            'work_area_seen': data.get('work_area_seen'),
            'markers_seen': len(data.get('aruco', []) or []),
            'settings': settings,
        })
        self.status_pub.publish(String(data=json.dumps(status)))


class HeadlessDetector(QtCore.QObject):
    """Tony's detector without the window: camera 1 (parts, the pieces the
    task manager picks from) and optionally camera 2 at the same time, as
    the GUI's '2nd webcam'. Controlled over ROS:
      ~/command  TaskCommand: start, stop, source:<src> (camera 1);
                 cam2:start, cam2:stop, cam2:source:<src> (camera 2)
      live parameters (detect_every, min_score, cam2_detect_parts, ...)
    Reports ~/status (camera 1) and ~/cam2/status, JSON, 1 Hz, latched."""

    # settings the panel shows and changes (live ROS parameters)
    SETTINGS = ('detect_every', 'min_score', 'smooth_checks', 'max_width',
                'find_pale_washers', 'aruco_enabled',
                'cam1_white_rect_only', 'cam2_detect_parts',
                'cam2_white_rect_only', 'cam2_find_tray')

    def __init__(self, ros: FastenerRosNode):
        super().__init__()
        self.ros = ros
        latched = QoSProfile(depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cams = [
            _HeadlessCamera(ros, 0, str(ros.param('source')),
                            ros.create_publisher(String, '~/status', latched)),
            _HeadlessCamera(ros, 1, str(ros.param('source2')),
                            ros.create_publisher(String, '~/cam2/status',
                                                 latched)),
        ]
        ros.add_on_set_parameters_callback(self._on_params)
        self.cmd_srv = ros.create_service(TaskCommand, '~/command',
                                          self._on_command)
        self.timer = ros.create_timer(1.0, self._tick)
        if bool(ros.param('autostart')):
            for c in self.cams:
                if c.source:
                    c.start()

    def stop_all(self):
        for c in self.cams:
            c.worker.stop()

    def _on_command(self, req, res):
        cmd = req.command.strip()
        cam = self.cams[0]
        if cmd.startswith('cam2:'):
            cam, cmd = self.cams[1], cmd[len('cam2:'):].strip()
        elif cmd.startswith('cam1:'):
            cmd = cmd[len('cam1:'):].strip()
        name = f'camera {cam.cam + 1}'
        res.success = True
        if cmd == 'restart':
            # every camera that should be running: close and open it again
            # (after a camera was unplugged / the streams were restarted)
            again = [c for c in self.cams if c.wanted and c.source]
            for c in again:
                c.start()
            res.message = ('restarted camera ' + ', '.join(
                str(c.cam + 1) for c in again)) if again else \
                'no camera running, nothing to restart'
            self._tick()
            return res
        if cmd == 'start':
            if not cam.source:
                res.success = False
                res.message = f'{name}: no source set (source:<camera:... or file>)'
                return res
            cam.start()
            res.message = f'{name} detecting on {cam.source}'
        elif cmd == 'stop':
            cam.stop()
            res.message = f'{name} stopped'
        elif cmd.startswith('source:'):
            src = cmd[len('source:'):].strip()
            if not src:
                res.success = False
                res.message = f'{name}: empty source'
                return res
            if not src.startswith('camera:'):
                src = os.path.abspath(os.path.expanduser(src))
                if not os.path.isfile(src):
                    res.success = False
                    res.message = f'file not found: {src}'
                    return res
            other = self.cams[1 - cam.cam]
            usb = src.startswith('camera:/dev/') or \
                (src.startswith('camera:') and src[len('camera:'):].isdigit())
            if usb:
                if other.wanted and other.source == src:
                    res.success = False
                    res.message = (f'{src} is already used by camera '
                                   f'{other.cam + 1} (a USB camera opens once)')
                    return res
            cam.start(src)
            res.message = f'{name} detecting on {src}'
        else:
            res.success = False
            res.message = (f"unknown command '{req.command}' (start, stop, "
                           "source:<src>, restart; cam2:... for camera 2)")
        self._tick()
        return res

    def _on_params(self, params):
        # the rest (white rectangle, pale washers, min score, ArUco, camera
        # roles) is read live by FastenerRosNode._on_params
        for p in params:
            try:
                for c in self.cams:
                    if p.name == 'detect_every':
                        c.worker.every = max(1, int(p.value))
                    elif p.name == 'smooth_checks':
                        c.worker.smoother.set_n(max(1, int(p.value)))
                    elif p.name == 'max_width':
                        c.worker.max_width = max(0, int(p.value))
            except (TypeError, ValueError):
                return SetParametersResult(
                    successful=False, reason=f'bad value for {p.name}')
        return SetParametersResult(successful=True)

    def _tick(self):
        settings = {n: self.ros.param(n) for n in self.SETTINGS}
        for c in self.cams:
            c.tick(settings)


# ---------------------------------------------------------------------- #
# Qt window
# ---------------------------------------------------------------------- #
class MainWindow(QtWidgets.QMainWindow):
    """One or two sources at once. Source 1 is a webcam or a video file;
    source 2 (optional) is a second webcam. Each has its own worker,
    picture, counts column and ROS topics."""

    def __init__(self, ros: FastenerRosNode):
        super().__init__()
        self.ros = ros
        base_pt = self.font().pointSizeF()
        if base_pt <= 0:
            base_pt = 10.0
        self._name_pt = round(base_pt * 1.15, 1)    # part names
        self._count_pt = round(base_pt * 1.6, 1)    # big count numbers
        self._small_pt = round(base_pt * 0.85, 1)   # '(this frame N)'
        self._title_pt = round(base_pt * 1.05, 1)   # 'Camera 1: ...'

        self.workers = [Worker(ros, cam=i) for i in range(NUM_SOURCES)]
        self.worker = self.workers[0]               # source 1 (cam or file)
        for i, w in enumerate(self.workers):
            w.result.connect(
                lambda img, info, i=i: self._on_result(i, img, info))
            w.finished.connect(lambda reason, i=i: self._on_finished(i, reason))
        self.worker.shrinking.connect(self._on_shrinking)
        self.setWindowTitle('Fastener Detector')
        self.last_frames = [None] * NUM_SOURCES
        self._last_data = [None] * NUM_SOURCES
        self._details = [[] for _ in range(NUM_SOURCES)]
        self._timing = [''] * NUM_SOURCES
        self._names = [''] * NUM_SOURCES
        self.two_running = False

        # ---- video area: one pane per source ----
        em = self.fontMetrics().height()   # scales with the system font / DPI
        self.videos, self.video_titles, self.video_panes = [], [], []
        self.video_split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        self.video_split.setChildrenCollapsible(False)
        for i in range(NUM_SOURCES):
            title = QtWidgets.QLabel(f'Camera {i + 1}')
            title.setStyleSheet(f'font-weight:bold;font-size:{self._title_pt}pt;')
            vid = QtWidgets.QLabel(
                'No video - choose a source and press Start' if i == 0 else
                'Second webcam - tick "2nd webcam" and press Start')
            vid.setAlignment(QtCore.Qt.AlignCenter)
            vid.setWordWrap(True)
            vid.setMinimumSize(12 * em, 9 * em)
            vid.setSizePolicy(QtWidgets.QSizePolicy.Expanding,
                              QtWidgets.QSizePolicy.Expanding)
            vid.setStyleSheet('background:#202020;color:#aaa;')
            pane = QtWidgets.QWidget()
            pl = QtWidgets.QVBoxLayout(pane)
            pl.setContentsMargins(0, 0, 0, 0)
            pl.addWidget(title)
            pl.addWidget(vid, 1)
            self.video_split.addWidget(pane)
            self.videos.append(vid)
            self.video_titles.append(title)
            self.video_panes.append(pane)
        self.video_split.splitterMoved.connect(lambda *_: self._repaint_all())
        self.video = self.videos[0]

        self.view_combo = QtWidgets.QComboBox()
        self.view_combo.addItems(VIEWS)
        self.view_combo.currentTextChanged.connect(
            lambda v: self._set_all('view', v))
        self.layout_combo = QtWidgets.QComboBox()
        self.layout_combo.addItem('Side by side', QtCore.Qt.Horizontal)
        self.layout_combo.addItem('Stacked', QtCore.Qt.Vertical)
        self.layout_combo.setToolTip('How two cameras are arranged')
        self.layout_combo.currentIndexChanged.connect(self._layout_changed)
        self.progress = QtWidgets.QProgressBar()
        self.progress.setFormat('')
        left = QtWidgets.QVBoxLayout()
        left.addWidget(self.video_split, 1)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel('View:'))
        row.addWidget(self.view_combo)
        row.addWidget(self.layout_combo)
        row.addWidget(self.progress, 1)
        left.addLayout(row)

        # ---- source group ----
        def cam_combo():
            c = QtWidgets.QComboBox()
            c.setSizeAdjustPolicy(
                QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
            c.setMinimumContentsLength(12)
            c.setSizePolicy(QtWidgets.QSizePolicy.Expanding,
                            QtWidgets.QSizePolicy.Fixed)
            return c

        self.rb_cam = QtWidgets.QRadioButton('Webcam')
        self.rb_file = QtWidgets.QRadioButton('Video file')
        self.rb_cam.setChecked(True)
        self.cam_combo = cam_combo()
        self.cam2_cb = QtWidgets.QCheckBox('2nd webcam')
        self.cam2_cb.setToolTip(
            'Run a second webcam at the same time, with its own picture,\n'
            'counts and ROS topics (/fastener_detector/cam2/...).\n'
            'Tip: plug the two cameras into different USB ports/hubs.')
        self.cam2_cb.toggled.connect(self._cam2_toggled)
        self.cam2_combo = cam_combo()
        self.cam_refresh = QtWidgets.QPushButton('Refresh')
        self.cam_refresh.clicked.connect(self.refresh_cameras)
        self.file_edit = QtWidgets.QLineEdit()
        self.file_edit.setMinimumWidth(6 * em)
        self.file_edit.setPlaceholderText('/path/to/video.mp4')
        self.file_btn = QtWidgets.QPushButton('Browse...')
        self.file_btn.clicked.connect(self._browse)
        self.loop_cb = QtWidgets.QCheckBox('Loop')
        self.loop_cb.setChecked(True)
        self.loop_cb.toggled.connect(lambda v: self._set_all('loop', v))
        self.realtime_cb = QtWidgets.QCheckBox('Normal speed')
        self.realtime_cb.setToolTip('Unticked: run through the video as fast '
                                    'as the computer allows')
        self.realtime_cb.setChecked(True)
        self.realtime_cb.toggled.connect(
            lambda v: self._set_all('realtime', v))
        self.every_spin = QtWidgets.QSpinBox()
        self.every_spin.setRange(1, 300)
        self.every_spin.setValue(self.worker.every)
        self.every_spin.setSuffix(' frames')
        self.every_spin.valueChanged.connect(
            lambda v: self._set_all('every', v))
        self.width_combo = QtWidgets.QComboBox()
        for wv in (480, 640, 800, 960, 1280, 1920):
            self.width_combo.addItem(f'{wv} px', wv)
        self.width_combo.addItem('Original size', 0)
        i = self.width_combo.findData(self.worker.max_width)
        if i < 0:
            self.width_combo.addItem(f'{self.worker.max_width} px',
                                     self.worker.max_width)
            i = self.width_combo.count() - 1
        self.width_combo.setCurrentIndex(i)
        self.width_combo.setToolTip(
            'Frames wider than this are made smaller before detection.\n'
            'Smaller = faster, but threads need ~30 px of shank to be seen.')
        self.width_combo.currentIndexChanged.connect(self._width_changed)
        self.conf_spin = QtWidgets.QDoubleSpinBox()
        self.conf_spin.setRange(0.0, 1.0)
        self.conf_spin.setSingleStep(0.05)
        self.conf_spin.setDecimals(2)
        self.conf_spin.setValue(float(ros.cparams.min_score))
        self.conf_spin.setToolTip(
            'Hide detections whose score is below this.\n'
            'Screws/bolts score 0.6-1.0 (0.4 if no thread was seen),\n'
            'washers 0.5-1.0, top-view hex heads 0.5.')
        self.conf_spin.valueChanged.connect(self._conf_changed)
        self.smooth_spin = QtWidgets.QSpinBox()
        self.smooth_spin.setRange(1, 30)
        self.smooth_spin.setValue(self.worker.smoother.n)
        self.smooth_spin.setSuffix(' checks')
        self.smooth_spin.setToolTip(
            'Counts show the most common result over this many checks,\n'
            'so one bad frame does not make them jump. 1 = no smoothing.')
        self.smooth_spin.valueChanged.connect(
            lambda v: [w.smoother.set_n(v) for w in self.workers])
        self.pale_cb = QtWidgets.QCheckBox('Find pale washers')
        self.pale_cb.setToolTip(
            'Extra search for washers that are nearly the same colour as\n'
            'the paper. Untick to make each check about a third faster.')
        self.pale_cb.setChecked(bool(ros.cparams.find_pale_washers))
        self.pale_cb.toggled.connect(
            lambda v: setattr(self.ros.cparams, 'find_pale_washers', bool(v)))
        self.rect_cb = QtWidgets.QCheckBox(
            'Cam 1: only inside white rectangle')
        self.rect_cb.setToolTip(
            'Camera 1 finds the white rectangle (sheet of paper) and only\n'
            'looks for screws, bolts and washers inside it (green outline).\n'
            'No rectangle in view = no parts counted.')
        self.rect_cb.setChecked(ros.roles['cam1_white_rect_only'])
        self.rect_cb.toggled.connect(
            lambda v: self._set_role('cam1_white_rect_only', v))
        self.cam2_parts_cb = QtWidgets.QCheckBox(
            'Cam 2: look for screws/bolts/washers')
        self.cam2_parts_cb.setToolTip(
            'Unticked: camera 2 only looks for ArUco markers.')
        self.cam2_parts_cb.setChecked(ros.roles['cam2_detect_parts'])
        self.cam2_parts_cb.toggled.connect(
            lambda v: self._set_role('cam2_detect_parts', v))
        self.guard_lbl = QtWidgets.QLabel('Arm guard overlay:')
        self.guard_lbl.setToolTip(
            'Draw the workspace guard\'s arm detection on the picture, to\n'
            'debug false stops (same algorithm and settings file as the\n'
            'workspace_guard node, run here as a preview):\n'
            '  blue   skin coloured but a table colour - ignored\n'
            '  yellow skin coloured, not table, but not moving\n'
            '  red    arm pixels (passed every test)\n'
            '  orange outline = arm blob that stops the robot\n'
            '  grey outline = arm pixels in a blob too small to count')
        self.guard_cam1_cb = QtWidgets.QCheckBox('Cam 1')
        self.guard_cam1_cb.setChecked(ros.roles['cam1_guard_overlay'])
        self.guard_cam1_cb.setToolTip('e.g. to replay a recorded video '
                                      'of webcam 2 as source 1')
        self.guard_cam1_cb.toggled.connect(
            lambda v: self._set_role('cam1_guard_overlay', v))
        self.guard_cam2_cb = QtWidgets.QCheckBox('Cam 2')
        self.guard_cam2_cb.setChecked(ros.roles['cam2_guard_overlay'])
        self.guard_cam2_cb.toggled.connect(
            lambda v: self._set_role('cam2_guard_overlay', v))
        self.guard_reset_btn = QtWidgets.QPushButton('Relearn')
        self.guard_reset_btn.setToolTip(
            'Relearn the overlay\'s background (keep the area clear).\n'
            'Only the preview: the node has its own '
            '/workspace_guard/reset service.')
        self.guard_reset_btn.clicked.connect(
            lambda: [w.reset_guard() for w in self.workers])
        self.shrink_cb = QtWidgets.QCheckBox('Shrink video first')
        self.shrink_cb.setToolTip(
            'Make a small copy of big video files once (cached in\n'
            '~/.cache/fastener_detector) so they read much faster.')
        self.shrink_cb.setChecked(self.worker.shrink)
        self.shrink_cb.toggled.connect(
            lambda v: setattr(self.worker, 'shrink', v))
        self.btn_start = QtWidgets.QPushButton('Start')
        self.btn_pause = QtWidgets.QPushButton('Pause')
        self.btn_stop = QtWidgets.QPushButton('Stop')
        self.btn_start.clicked.connect(self._start)
        self.btn_pause.clicked.connect(self._pause)
        self.btn_stop.clicked.connect(self._stop)
        self.btn_start.setStyleSheet('font-weight:bold;')
        # ---- the two coordinate windows (one target at a time) ----
        self.local_win = TargetWindow('local')
        self.global_win = TargetWindow('global')
        self.btn_coords = QtWidgets.QPushButton('Coordinate windows')
        self.btn_coords.setToolTip(
            'Show the next piece to pick in tray (camera 1) and global\n'
            '(robot) coordinates. Screws first, then bolts, then washers.')
        self.btn_coords.clicked.connect(self._show_coord_windows)
        for rb in (self.rb_cam, self.rb_file):
            rb.toggled.connect(self._mode_changed)

        g = QtWidgets.QGridLayout()
        g.addWidget(self.rb_cam, 0, 0)
        g.addWidget(self.cam_combo, 0, 1)
        g.addWidget(self.cam_refresh, 0, 2)
        g.addWidget(self.cam2_cb, 1, 0)
        g.addWidget(self.cam2_combo, 1, 1)
        g.addWidget(self.rb_file, 2, 0)
        g.addWidget(self.file_edit, 2, 1)
        g.addWidget(self.file_btn, 2, 2)
        opts = QtWidgets.QHBoxLayout()
        opts.addWidget(self.loop_cb)
        opts.addWidget(self.realtime_cb)
        opts.addStretch(1)
        g.addLayout(opts, 3, 1, 1, 2)
        g.addWidget(self.shrink_cb, 4, 1, 1, 2)
        g.addWidget(QtWidgets.QLabel('Check every'), 5, 0)
        g.addWidget(self.every_spin, 5, 1)
        g.addWidget(QtWidgets.QLabel('Max width'), 6, 0)
        g.addWidget(self.width_combo, 6, 1)
        g.addWidget(QtWidgets.QLabel('Min confidence'), 7, 0)
        g.addWidget(self.conf_spin, 7, 1)
        g.addWidget(QtWidgets.QLabel('Steady counts'), 8, 0)
        g.addWidget(self.smooth_spin, 8, 1)
        g.addWidget(self.pale_cb, 9, 1, 1, 2)
        g.addWidget(self.rect_cb, 10, 0, 1, 3)
        g.addWidget(self.cam2_parts_cb, 11, 0, 1, 3)
        guard_row = QtWidgets.QHBoxLayout()
        guard_row.addWidget(self.guard_lbl)
        for w in (self.guard_cam1_cb, self.guard_cam2_cb):
            guard_row.addWidget(w)
        guard_row.addStretch(1)
        guard_row.addWidget(self.guard_reset_btn)
        g.addLayout(guard_row, 12, 0, 1, 3)
        btns = QtWidgets.QHBoxLayout()
        for b in (self.btn_start, self.btn_pause, self.btn_stop):
            btns.addWidget(b)
        g.addLayout(btns, 13, 0, 1, 3)
        g.addWidget(self.btn_coords, 14, 0, 1, 3)
        g.setColumnStretch(1, 1)
        src_box = QtWidgets.QGroupBox('Source')
        src_box.setLayout(g)

        # ---- counts group: one column per camera ----
        counts = QtWidgets.QGridLayout()
        self.count_hdrs = []
        for i in range(NUM_SOURCES):
            h = QtWidgets.QLabel(f'Cam {i + 1}')
            h.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            h.setStyleSheet('color:#888;font-weight:bold;')
            counts.addWidget(h, 0, i + 1)
            self.count_hdrs.append(h)

        def num_label():
            n = QtWidgets.QLabel('0')
            n.setStyleSheet(f'font-size:{self._count_pt}pt;font-weight:bold;')
            n.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            return n

        self.count_labels = {}     # class -> [label per camera]
        rows = [(cls, CLASS_COLOURS[cls]) for cls in TARGET_CLASSES]
        rows.append(('aruco', (255, 0, 255)))
        for r_i, (cls, (b, gr, r)) in enumerate(rows, start=1):
            text = 'ArUco markers' if cls == 'aruco' else \
                cls.replace('_', ' ').title()
            name = QtWidgets.QLabel(text)
            name.setStyleSheet(f'color:rgb({r},{gr},{b});font-weight:bold;'
                               f'font-size:{self._name_pt}pt;')
            counts.addWidget(name, r_i, 0)
            labels = []
            for i in range(NUM_SOURCES):
                n = num_label()
                counts.addWidget(n, r_i, i + 1)
                labels.append(n)
            self.count_labels[cls] = labels
        self.aruco_counts = self.count_labels.pop('aruco')
        counts.setColumnStretch(0, 1)
        cnt_box = QtWidgets.QGroupBox('Parts counted (steady)')
        cnt_box.setLayout(counts)

        # ---- ArUco group ----
        ap = self.ros.aparams
        self.aruco_cb = QtWidgets.QCheckBox('Detect ArUco markers')
        self.aruco_cb.setChecked(ap.enabled and aruco_available())
        self.aruco_cb.setEnabled(aruco_available())
        if not aruco_available():
            self.aruco_cb.setToolTip('This OpenCV has no cv2.aruco module')
        self.aruco_cb.toggled.connect(
            lambda v: setattr(self.ros.aparams, 'enabled', bool(v)))
        self.dict_combo = QtWidgets.QComboBox()
        self.dict_combo.addItem('Auto (try common ones)', 'auto')
        for dname in DICTIONARIES:
            if aruco_available() and hasattr(cv2.aruco, dname):
                self.dict_combo.addItem(dname.replace('DICT_', ''), dname)
        i = self.dict_combo.findData(ap.dictionary)
        self.dict_combo.setCurrentIndex(max(0, i))
        self.dict_combo.setToolTip(
            'The marker family you printed (e.g. 4X4_50).\n'
            'Auto tries 4x4, 5x5, 6x6, 7x7, original and AprilTag 36h11.')
        self.dict_combo.currentIndexChanged.connect(
            lambda _: setattr(self.ros.aparams, 'dictionary',
                              self.dict_combo.currentData()))
        self.marker_mm = QtWidgets.QDoubleSpinBox()
        self.marker_mm.setRange(0.0, 2000.0)
        self.marker_mm.setDecimals(1)
        self.marker_mm.setSuffix(' mm')
        self.marker_mm.setSpecialValueText('off')
        self.marker_mm.setValue(ap.marker_length_m * 1000.0)
        self.marker_mm.setToolTip(
            'Printed side length of the black square. When set, each\n'
            "marker's distance and 3D pose are worked out. Without a camera\n"
            'calibration (camera_fx etc. in the config) they are approximate.')
        self.marker_mm.valueChanged.connect(
            lambda v: setattr(self.ros.aparams, 'marker_length_m', v / 1000.0))
        ag = QtWidgets.QGridLayout()
        ag.addWidget(self.aruco_cb, 0, 0, 1, 2)
        ag.addWidget(QtWidgets.QLabel('Dictionary'), 1, 0)
        ag.addWidget(self.dict_combo, 1, 1)
        ag.addWidget(QtWidgets.QLabel('Marker size'), 2, 0)
        ag.addWidget(self.marker_mm, 2, 1)
        ag.setColumnStretch(1, 1)
        aruco_box = QtWidgets.QGroupBox('ArUco markers')
        aruco_box.setLayout(ag)

        # ---- target group: the ONE piece to pick next ----
        def val_label(mono=True, big=False):
            lbl = QtWidgets.QLabel('–')
            style = 'font-family:monospace;' if mono else ''
            if big:
                style += (f'font-size:{self._count_pt}pt;'
                          'font-weight:bold;')
            lbl.setStyleSheet(style)
            lbl.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
            return lbl
        self.tgt_kind = val_label(mono=False, big=True)
        self.tgt_local = val_label()
        self.tgt_global = val_label(big=True)
        self.tgt_remaining = val_label(mono=False)
        self.tgt_markers = val_label()
        self.tgt_saved = val_label(mono=False)
        self.tgt_saved.setWordWrap(True)
        self.tgt_status = QtWidgets.QLabel('')
        self.tgt_status.setWordWrap(True)
        self.tgt_status.setStyleSheet(f'color:#c80;'
                                      f'font-size:{self._small_pt}pt;')
        tg = QtWidgets.QGridLayout()
        for r, (name, w) in enumerate((
                ('Next', self.tgt_kind),
                ('Tray (local)', self.tgt_local),
                ('Global', self.tgt_global),
                ('Left', self.tgt_remaining),
                ('Tray markers\n(camera 2)', self.tgt_markers),
                ('Saved to\nfiles', self.tgt_saved))):
            n = QtWidgets.QLabel(name)
            n.setStyleSheet('color:#888;')
            n.setAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignTop)
            tg.addWidget(n, r, 0)
            tg.addWidget(w, r, 1)
        tg.addWidget(self.tgt_status, 6, 0, 1, 2)
        tg.setColumnStretch(1, 1)
        tgt_box = QtWidgets.QGroupBox(
            'Target  (screw -> bolt -> washer, mm)')
        tgt_box.setToolTip(
            'Camera 1 picks ONE piece: screws first, then bolts (nuts), '
            'then washers,\nnearest the robot first. Tray (local) = mm '
            'from the centre of marker 0.\nGlobal = robot mm (base marker '
            '= (0,0)), from camera 2.')
        tgt_box.setLayout(tg)
        self._tgt_coords = None      # last camera 1 'coords'
        self._tgt_cam2 = None        # last camera 2 tray data

        self.det_list = QtWidgets.QListWidget()
        list_box = QtWidgets.QGroupBox('Details')
        lb = QtWidgets.QVBoxLayout()
        lb.addWidget(self.det_list)
        list_box.setLayout(lb)

        self.timing_lbl = QtWidgets.QLabel('')
        self.timing_lbl.setStyleSheet('font-family:monospace;')
        self.timing_lbl.setWordWrap(True)
        self.state_lbl = QtWidgets.QLabel('Idle')
        self.state_lbl.setWordWrap(True)

        right = QtWidgets.QVBoxLayout()
        right.addWidget(src_box)
        right.addWidget(tgt_box)
        right.addWidget(aruco_box)
        right.addWidget(cnt_box)
        list_box.setMinimumHeight(8 * em)
        right.addWidget(list_box, 1)
        right.addWidget(self.timing_lbl)
        right.addWidget(self.state_lbl)
        inner = QtWidgets.QWidget()
        inner.setLayout(right)
        # scrolls if the window is shorter than the panel
        right_w = QtWidgets.QScrollArea()
        right_w.setWidget(inner)
        right_w.setWidgetResizable(True)
        right_w.setFrameShape(QtWidgets.QFrame.NoFrame)
        right_w.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAsNeeded)
        # wide enough for every control at the current font / DPI scale
        panel_w = inner.sizeHint().width() + \
            right_w.verticalScrollBar().sizeHint().width() + 4
        right_w.setMinimumWidth(min(panel_w, 30 * em))

        left_w = QtWidgets.QWidget()
        left_w.setLayout(left)
        left.setContentsMargins(6, 6, 0, 6)
        # drag the divider to give the panel or the video more room
        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        split.addWidget(left_w)
        split.addWidget(right_w)
        split.setStretchFactor(0, 1)
        split.setStretchFactor(1, 0)
        split.setChildrenCollapsible(False)
        split.splitterMoved.connect(lambda *_: self._repaint_all())
        self.setCentralWidget(split)

        # start at ~85% of the screen, never bigger than it
        scr = QtWidgets.QApplication.primaryScreen()
        avail = scr.availableGeometry() if scr is not None else \
            QtCore.QRect(0, 0, 1280, 800)
        win_w = min(int(avail.width() * 0.85),
                    max(panel_w + 40 * em, int(avail.width() * 0.6)))
        win_h = int(avail.height() * 0.85)
        self.resize(win_w, win_h)
        split.setSizes([max(win_w - panel_w, 16 * em), panel_w])

        self.refresh_cameras()
        self._mode_changed()
        self._update_two_cam_ui()
        self._show_parts_state()

    # ---------------- helpers ----------------
    def _show_coord_windows(self):
        for w in (self.local_win, self.global_win):
            w.show()
            w.raise_()
        g = self.geometry()
        self.local_win.move(g.right() + 10, g.top())
        self.global_win.move(g.right() + 10,
                             g.top() + self.local_win.frameGeometry().height()
                             + 10)

    def _set_role(self, name, value):
        self.ros.roles[name] = bool(value)
        self._show_parts_state()

    def _show_parts_state(self):
        """'-' in the count column of a camera that isn't looking for
        parts."""
        for i in range(NUM_SOURCES):
            on = self.ros.roles.get(f'cam{i + 1}_detect_parts', True)
            for labels in self.count_labels.values():
                if not on:
                    labels[i].setText('–')
                elif labels[i].text() == '–':
                    labels[i].setText('0')

    def _set_all(self, name, value):
        for w in self.workers:
            setattr(w, name, value)

    def _running(self, i):
        t = self.workers[i].thread
        return t is not None and t.is_alive()

    def _show_two(self):
        """Second pane / column visible? (ticked, or still running)"""
        return self.two_running or \
            (self.cam2_cb.isChecked() and self.rb_cam.isChecked())

    def _update_two_cam_ui(self):
        two = self._show_two()
        self.video_panes[1].setVisible(two)
        self.video_titles[0].setVisible(two or bool(self._names[0]))
        self.layout_combo.setVisible(two)
        for h in self.count_hdrs:
            h.setVisible(two)
        for labels in list(self.count_labels.values()) + [self.aruco_counts]:
            labels[1].setVisible(two)
        self._refresh_details()
        self._refresh_timing()
        QtCore.QTimer.singleShot(0, self._repaint_all)

    def _layout_changed(self, _):
        self.video_split.setOrientation(self.layout_combo.currentData())
        QtCore.QTimer.singleShot(0, self._repaint_all)

    def _repaint_all(self):
        for i, frame in enumerate(self.last_frames):
            if frame is not None and self.videos[i].isVisible():
                self.videos[i].setPixmap(
                    bgr_to_qpixmap(frame, self.videos[i].size()))

    # ---------------- source controls ----------------
    def refresh_cameras(self):
        keep = [self.cam_combo.currentData(), self.cam2_combo.currentData()]
        if keep[0] == keep[1]:
            # both boxes on one camera means only one was found last time,
            # so nothing was really chosen: let the default order apply
            keep = [None, None]
        try:
            streams = parse_stream_cameras(str(self.ros.param('stream_cameras')))
        except ValueError as e:
            self.ros.get_logger().warn(f'stream_cameras: {e}')
            streams = []
        cams = list_cameras(streams)
        for k, combo in enumerate((self.cam_combo, self.cam2_combo)):
            combo.blockSignals(True)
            combo.clear()
            for name, src in cams:
                combo.addItem(name, src)
            if not cams:
                combo.addItem('No cameras found', '')
            i = combo.findData(keep[k]) if keep[k] else -1
            if i < 0:
                # default: first camera for 1, the next one for 2
                i = min(k, max(0, combo.count() - 1))
            combo.setCurrentIndex(i)
            combo.blockSignals(False)
        self.statusBar().showMessage(f'{len(cams)} camera(s) found', 3000)

    def _mode_changed(self):
        cam = self.rb_cam.isChecked()
        self.cam_combo.setEnabled(cam)
        self.cam_refresh.setEnabled(cam)
        self.cam2_cb.setEnabled(cam)
        self.cam2_combo.setEnabled(cam and self.cam2_cb.isChecked())
        self.cam2_parts_cb.setEnabled(cam and self.cam2_cb.isChecked())
        self.file_edit.setEnabled(not cam)
        self.file_btn.setEnabled(not cam)
        self.loop_cb.setEnabled(not cam)
        self.realtime_cb.setEnabled(not cam)
        self.shrink_cb.setEnabled(not cam)
        self._update_two_cam_ui()

    def _cam2_toggled(self, on):
        self.cam2_combo.setEnabled(on and self.rb_cam.isChecked())
        self.cam2_parts_cb.setEnabled(on and self.rb_cam.isChecked())
        if on and self.cam2_combo.currentData() == \
                self.cam_combo.currentData() and self.cam2_combo.count() > 1:
            self.cam2_combo.setCurrentIndex(
                1 if self.cam_combo.currentIndex() == 0 else 0)
        self._update_two_cam_ui()

    def _browse(self):
        start = os.path.dirname(self.file_edit.text()) or \
            os.path.expanduser('~')
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, 'Choose a video', start, VIDEO_FILTER)
        if path:
            self.file_edit.setText(path)
            self.rb_file.setChecked(True)

    def _start(self):
        sources = []
        if self.rb_cam.isChecked():
            source = self.cam_combo.currentData() or ''
            if not source:
                self.statusBar().showMessage('No camera selected', 4000)
                return
            sources.append((source, self.cam_combo.currentText()))
            if self.cam2_cb.isChecked():
                s2 = self.cam2_combo.currentData() or ''
                if not s2:
                    self.statusBar().showMessage('No 2nd camera selected',
                                                 4000)
                    return
                if os.path.realpath(s2.split(':', 1)[1]) == \
                        os.path.realpath(source.split(':', 1)[1]):
                    self.statusBar().showMessage(
                        'Pick two different cameras', 5000)
                    return
                sources.append((s2, self.cam2_combo.currentText()))
        else:
            source = os.path.abspath(os.path.expanduser(
                self.file_edit.text().strip()))
            if not os.path.isfile(source):
                self.statusBar().showMessage(f'File not found: {source}',
                                             5000)
                return
            sources.append((source, os.path.basename(source)))

        for w in self.workers:
            w.stop()
        self.last_frames = [None] * NUM_SOURCES
        self._last_data = [None] * NUM_SOURCES
        self._details = [[] for _ in range(NUM_SOURCES)]
        self._tgt_coords = self._tgt_cam2 = None
        self._update_target_box()
        self._timing = [''] * NUM_SOURCES
        self._names = [''] * NUM_SOURCES
        for labels in list(self.count_labels.values()) + [self.aruco_counts]:
            for lbl in labels:
                lbl.setText('0')
        self._show_parts_state()
        self.two_running = len(sources) > 1
        for i, (src, name) in enumerate(sources):
            self._names[i] = name
            self.video_titles[i].setText(f'Camera {i + 1}: {name}'
                                         if src.startswith('camera:')
                                         else f'Video: {name}')
            self.videos[i].clear()
            self.videos[i].setText('Starting...')
        self.btn_pause.setText('Pause')
        self.state_lbl.setText('Running: ' + ', '.join(s for s, _ in sources))
        self._update_two_cam_ui()
        for i, (src, _) in enumerate(sources):
            self.workers[i].start(src)
        if self.ros.roles.get('cam1_coordinates') and \
                not self.local_win.isVisible():
            self._show_coord_windows()

    def _pause(self):
        paused = not self.worker.paused
        self._set_all('paused', paused)
        self.btn_pause.setText('Resume' if paused else 'Pause')

    def _stop(self):
        for w in self.workers:
            w.stop()
        self.two_running = False
        self.btn_pause.setText('Pause')
        self.state_lbl.setText('Stopped')
        self._update_two_cam_ui()

    def _conf_changed(self, value):
        # takes effect from the next check
        self.ros.cparams.min_score = float(value)
        if self.ros.yolo is not None:
            self.ros.yolo.conf = float(value)

    def _width_changed(self, _):
        self._set_all('max_width', int(self.width_combo.currentData()))
        if self._running(0) and self.rb_file.isChecked() and \
                self.shrink_cb.isChecked():
            self.statusBar().showMessage(
                'Press Start again to re-shrink the video at the new width',
                6000)

    def _on_shrinking(self, done, total):
        if total <= 0 and done == 0:
            self.progress.setFormat('')
            self.state_lbl.setText('Running')
            return
        self.state_lbl.setText(
            f'Shrinking video to {self.worker.max_width} px wide (one-off, '
            'cached for next time)...')
        self.progress.setRange(0, max(1, total))
        self.progress.setValue(min(done, total))
        self.progress.setFormat('shrinking %p%' if total else 'shrinking...')

    def _on_finished(self, i, reason):
        who = f'Camera {i + 1}: ' if self.two_running else ''
        self.state_lbl.setText(who + reason.capitalize())
        self.statusBar().showMessage(who + reason, 6000)
        if self.last_frames[i] is None:
            self.videos[i].setText(reason)

    # ---------------- worker -> UI ----------------
    def _update_target_box(self):
        """Right-hand panel: the ONE target in tray-local and global mm,
        and camera 2's measured tray marker centres."""
        c = self._tgt_coords or {}
        t = c.get('target')
        if t:
            b, g, r = CLASS_COLOURS.get(t['label'], (255, 255, 255))
            self.tgt_kind.setText(t['label'].replace('_', ' ').title())
            self.tgt_kind.setStyleSheet(
                f'color:rgb({r},{g},{b});font-size:{self._count_pt}pt;'
                'font-weight:bold;')
            lx, ly = t['local_mm']
            txt = f'x {lx:8.1f}   y {ly:8.1f}'
            if 'local_angle_deg' in t:
                txt += f'   {t["local_angle_deg"]:.0f}°'
            self.tgt_local.setText(txt)
            if 'global_mm' in t:
                gx, gy = t['global_mm']
                txt = f'x {gx:.1f}\ny {gy:.1f}'
                if 'global_angle_deg' in t:
                    txt += f'\n{t["global_angle_deg"]:.0f}°'
                self.tgt_global.setText(txt)
            else:
                self.tgt_global.setText('– (needs camera 2)')
        else:
            self.tgt_kind.setStyleSheet(
                f'font-size:{self._count_pt}pt;font-weight:bold;')
            self.tgt_kind.setText('none' if c.get('remaining') is not None
                                  else '–')
            self.tgt_local.setText('–')
            self.tgt_global.setText('–')
        rem = c.get('remaining')
        self.tgt_remaining.setText(
            '–' if rem is None else ', '.join(
                f'{rem.get(k, 0)} {name}{"" if rem.get(k, 0) == 1 else "s"}'
                for k, name in (('hex_screw', 'screw'), ('hex_bolt', 'bolt'),
                                ('washer', 'washer'))))
        # tray marker centres: camera 2 directly, else via camera 1's copy
        d2 = self._tgt_cam2 or {}
        cen = d2.get('tray_marker_centres_mm')
        if not cen:
            cen = ((d2.get('tray') or c.get('tray') or {})
                   .get('marker_centres_mm') or {})
        lines = [f'{k}: x {v[0]:8.1f}  y {v[1]:8.1f}'
                 for k, v in sorted(cen.items(), key=lambda kv: int(kv[0]))]
        sp = d2.get('tray_spacing_mm')
        if sp and all(sp):
            lines.append(f'spacing {sp[0]:.1f} x {sp[1]:.1f}')
        ms = d2.get('measured_spacing_mm')
        if ms and all(ms):
            lines.append(f'cam 2 sees {ms[0]:.1f} x {ms[1]:.1f}')
        self.tgt_markers.setText('\n'.join(lines) if lines else '–')
        rec = getattr(getattr(self, 'ros', None), 'recorder', None)
        if rec is not None:
            ti, pi = rec.tray_info(), rec.piece_info()
            ok = '<span style="color:#2a2">✔</span>'
            wait = '<span style="color:#c80">…</span>'
            self.tgt_saved.setText(
                f'{ok if ti["valid"] else wait} tray: {ti["status"]} '
                f'(rev {ti["revision"]})<br>'
                f'{ok if pi["valid"] else wait} piece: {pi["status"]}'
                + (f' #{pi["piece_id"]}' if 'piece_id' in pi else '')
                + f'<br><span style="color:#888">{rec.out_dir}</span>'
                + (f'<br><span style="color:#c00">{rec.error}</span>'
                   if rec.error else ''))
        notes = []
        if c.get('status') and c['status'] != 'ok':
            notes.append('Cam 1: ' + c['status'])
        if d2.get('tray_status') and d2['tray_status'] != 'ok':
            notes.append('Cam 2: ' + d2['tray_status'])
        if 'WARNING' in str(d2.get('calibration', '')):
            notes.append('Cam 2: ' + d2['calibration'].split(' - ', 1)[-1])
        self.tgt_status.setText('\n'.join(notes))

    def _on_result(self, i, img, info):
        try:
            self._show_result(i, img, info)
        finally:
            # ready for the next frame (live camera only sends one at a time)
            self.workers[i]._gui_ready.set()

    def _show_result(self, i, img, info):
        self.last_frames[i] = img
        if self.videos[i].isVisible():
            self.videos[i].setPixmap(bgr_to_qpixmap(img, self.videos[i].size()))
        self._show_timing(i, info)

        data = info['data']
        # a live camera sends every frame; the counts and list only need
        # redrawing when a new check has finished
        if data is None or data is self._last_data[i]:
            return
        self._last_data[i] = data
        if 'coords' in data:
            self.local_win.update_coords(data['coords'])
            self.global_win.update_coords(data['coords'])
            self._tgt_coords = data['coords']
            self._update_target_box()
        if 'tray_status' in data:
            self._tgt_cam2 = data
            self._update_target_box()
            try:
                refs, axes_id = ref_markers_from(self.ros.param)
            except ValueError:
                refs, axes_id = {}, None
            self.global_win.set_camera_view(axes_id is not None)
            self.global_win.update_tray(data.get('tray'),
                                        data.get('calibration', ''),
                                        data['tray_status'], refs)
        steady = data.get('steady_counts', data['counts'])
        parts_on = data.get('parts_enabled', True)
        for cls, labels in self.count_labels.items():
            now = data['counts'].get(cls, 0)
            txt = str(steady.get(cls, 0)) if parts_on else '–'
            if parts_on and now != steady.get(cls, 0):
                txt += f'  <span style="font-size:{self._small_pt}pt;' \
                       f'color:#888">(now {now})</span>'
            labels[i].setText(txt)
        markers = data.get('aruco', [])
        self.aruco_counts[i].setText(str(len(markers)))
        lines = []
        if parts_on and 'work_area' in data:
            lines.append('White rectangle: ' + (
                'not found - not looking for parts'
                if data['work_area'] is None else
                'found' if data.get('work_area_seen') else
                'holding last position'))
        for m in markers:
            txt = f'ArUco {m["id"]:<6} at ({m["center"][0]:.0f}, ' \
                  f'{m["center"][1]:.0f})  {round(m["angle_deg"]) + 0:d}°'
            if 'distance_m' in m:
                txt += f'  {m["distance_m"] * 100:.1f} cm'
                if m.get('approximate_pose'):
                    txt += ' (approx.)'
            lines.append(txt)
        for d in data['detections']:
            di = d.get('info', {})
            extra = ''
            if di.get('pale'):
                extra = '  pale (found by its rim)'
            elif di.get('hole'):
                extra = '  paper seen through hole'
            elif 'center_diff' in di:
                extra = f'  middle {di["center_diff"]:.0f}'
            elif 'thread_frac' in di:
                extra = f'  thread {di["thread_frac"]:.0%}'
            elif d['label'] == 'hex_screw' and 'aspect' in di:
                extra = f'  length/width {di["aspect"]:.1f}'
            elif 'roundness' in di and d['label'] == 'washer':
                extra = f'  round {di["roundness"]:.2f}'
            if 'head' in di:
                extra += f'  head ({di["head"][0]:.0f}, {di["head"][1]:.0f})'
            if 'reason' in di:
                extra += f'  ({di["reason"]})'
            lines.append(f'{d["label"]:<13} {d["score"]:.2f}{extra}')
        self._details[i] = lines
        self._refresh_details()

    def _refresh_details(self):
        self.det_list.clear()
        two = self._show_two()
        for i, lines in enumerate(self._details):
            if i > 0 and not two:
                break
            if two:
                hdr = QtWidgets.QListWidgetItem(f'— Camera {i + 1} —')
                f = hdr.font()
                f.setBold(True)
                hdr.setFont(f)
                hdr.setFlags(QtCore.Qt.NoItemFlags)
                self.det_list.addItem(hdr)
            for line in lines:
                self.det_list.addItem(line)

    def _show_timing(self, i, info):
        if info['is_cam']:
            txt = (f'{info["size"]}, camera {info.get("cam_fps", 0):4.1f} fps\n'
                   + (f'frame age {info["age"] * 1000:4.0f} ms   '
                      if info.get('age') is not None else '')
                   + f'old frames skipped {info.get("dropped", 0)}\n'
                   f'check every {info["every"]} frames (when free)\n'
                   f'detect {info["detect_ms"]:5.0f} ms   '
                   f'{info["rate"]:4.1f} checks/s')
        else:
            txt = (f'{info["size"]}, every {info["every"]} frames\n'
                   f'read  {info["read_ms"]:6.0f} ms   detect '
                   f'{info["detect_ms"]:4.0f} ms\ndraw  {info["draw_ms"]:6.0f}'
                   f' ms   {info["rate"]:4.1f} checks/s')
        self._timing[i] = txt
        self._refresh_timing()
        if i != 0:
            return
        if info['total'] > 0:
            self.progress.setRange(0, info['total'])
            self.progress.setValue(min(info['pos'], info['total']))
            self.progress.setFormat('frame %v / %m')
        else:
            self.progress.setRange(0, 1)
            self.progress.setValue(0)
            self.progress.setFormat('live')

    def _refresh_timing(self):
        if self._show_two():
            parts = [f'Cam {i + 1}: {t}' for i, t in enumerate(self._timing)
                     if t]
            self.timing_lbl.setText('\n'.join(parts))
        else:
            self.timing_lbl.setText(self._timing[0])

    def resizeEvent(self, e):  # noqa: N802 - Qt naming
        super().resizeEvent(e)
        self._repaint_all()

    def closeEvent(self, e):  # noqa: N802 - Qt naming
        for w in self.workers:
            w.stop()
        self.local_win.close()
        self.global_win.close()
        super().closeEvent(e)


def main_headless(node):
    """No window: a QCoreApplication (no display needed) runs the worker's
    signals; the control panel's Detector tab drives it."""
    app = QtCore.QCoreApplication(sys.argv)
    det = HeadlessDetector(node)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    tick = QtCore.QTimer()
    tick.start(200)
    tick.timeout.connect(lambda: None)
    code = app.exec_() if hasattr(app, 'exec_') else app.exec()
    det.stop_all()
    executor.shutdown()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(code)


def main(args=None):
    rclpy.init(args=args)
    node = FastenerRosNode()
    if bool(node.param('headless')):
        main_headless(node)
        return
    # scale the GUI on high-DPI / fractionally scaled screens
    if hasattr(QtCore.Qt, 'AA_EnableHighDpiScaling'):
        QtWidgets.QApplication.setAttribute(
            QtCore.Qt.AA_EnableHighDpiScaling, True)
    if hasattr(QtCore.Qt, 'AA_UseHighDpiPixmaps'):
        QtWidgets.QApplication.setAttribute(
            QtCore.Qt.AA_UseHighDpiPixmaps, True)
    if hasattr(QtGui.QGuiApplication,
               'setHighDpiScaleFactorRoundingPolicy'):
        QtGui.QGuiApplication.setHighDpiScaleFactorRoundingPolicy(
            QtCore.Qt.HighDpiScaleFactorRoundingPolicy.PassThrough)
    app = QtWidgets.QApplication(sys.argv)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    win = MainWindow(node)
    win.show()

    # let Ctrl+C in the terminal close the window
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    tick = QtCore.QTimer()
    tick.start(200)
    tick.timeout.connect(lambda: None)

    code = app.exec_() if hasattr(app, 'exec_') else app.exec()
    for w in win.workers:
        w.stop()
    executor.shutdown()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
