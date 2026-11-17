"""Fastener detector GUI - everything in one process.

The GUI reads the webcam / video file itself, jumps straight to every Nth
frame (default 10), runs detection on it and shows the result. No images are
sent between ROS nodes, which is what made the multi-node setup crawl inside
a virtual machine. Results are still published to ROS for other nodes:

  /fastener_detector/detections_json              std_msgs/String (JSON)
  /fastener_detector/detections                   vision_msgs/Detection2DArray
                                                  (if vision_msgs is installed)
  /fastener_detector/annotated_image/compressed   sensor_msgs/CompressedImage

All defaults come from config/camera_perception.yaml (camera:, aruco:,
fastener_detector:, classifier:, gui: sections). The node is called
"fastener_detector", so the settings can also be changed live, e.g.
  ros2 param set /fastener_detector thread_ripple_thresh 0.012
"""
import glob
import json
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
from . import settings
from .image_utils import to_jpeg_msg
from .video_shrink import needs_shrink, shrink_video, video_size
from .video_source_node import open_capture

try:
    from .detector_node import HAVE_VISION_MSGS, DetectorNode, YoloBackend
except ImportError:  # pragma: no cover
    HAVE_VISION_MSGS = False
    DetectorNode = YoloBackend = None
if HAVE_VISION_MSGS:
    from vision_msgs.msg import Detection2DArray

VIDEO_FILTER = ('Video files (*.mp4 *.avi *.mov *.mkv *.webm *.m4v *.mpg '
                '*.mpeg *.wmv);;All files (*)')
VIEWS = ('Annotated', 'Raw', 'Threshold mask')


# ---------------------------------------------------------------------- #
# Camera discovery
# ---------------------------------------------------------------------- #
def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def list_cameras():
    """Return [(display name, source string)]."""
    cams = []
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
        # every default comes from config/camera_perception.yaml
        cfg = settings.node_params('fastener_detector')
        for name in ('backend', 'yolo_model', 'yolo_conf', 'yolo_device',
                     'detect_every', 'width', 'height', 'camera_fps',
                     'max_width', 'fallback_fps', 'frame_id', 'shrink_videos',
                     'smooth_checks', 'source', 'jpeg_quality'):
            self.declare_parameter(name, cfg[name])
        # ArUco markers
        self.aparams = ArucoParams()
        for name in settings.ARUCO_ROS_NAMES:
            self.declare_parameter(name, cfg[name])
        self._load_aruco_params()
        self.get_logger().info(settings.summary())

        self.cparams = ClassifierParams()
        for name, value in self.cparams.as_dict().items():
            self.declare_parameter(name, value)
            setattr(self.cparams, name,
                    type(value)(self.get_parameter(name).value))
        self.add_on_set_parameters_callback(self._on_params)

        self.pub_json = self.create_publisher(String, '~/detections_json', 10)
        self.pub_aruco = self.create_publisher(String, '~/aruco_markers', 10)
        self.pub_jpg = self.create_publisher(
            CompressedImage, '~/annotated_image/compressed',
            qos_profile_sensor_data)
        self.pub_det = self.create_publisher(
            Detection2DArray, '~/detections', 10) if HAVE_VISION_MSGS else None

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

    _ARUCO_MAP = settings.ARUCO_ROS_NAMES

    def _load_aruco_params(self):
        for ros_name, field in self._ARUCO_MAP.items():
            cur = getattr(self.aparams, field)
            setattr(self.aparams, field,
                    type(cur)(self.get_parameter(ros_name).value))

    def _on_params(self, params):
        for p in params:
            if p.name in self._ARUCO_MAP:
                field = self._ARUCO_MAP[p.name]
                cur = getattr(self.aparams, field)
                try:
                    setattr(self.aparams, field, type(cur)(p.value))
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

    def publish(self, dets, annotated, latency_ms, stamp_sec, smoother=None,
                markers=()):
        counts = {c: 0 for c in ALL_CLASSES}
        items = []
        for d in dets:
            counts[d.label] = counts.get(d.label, 0) + 1
            items.append({'label': d.label, 'score': round(d.score, 3),
                          'bbox': [int(v) for v in d.bbox],
                          'info': {k: (round(v, 4) if isinstance(v, float)
                                       else v) for k, v in d.info.items()}})
        steady = smoother.update(counts) if smoother is not None else counts
        data = {'stamp': stamp_sec,
                'backend': 'yolo' if self.yolo else 'classical',
                'latency_ms': round(latency_ms, 1),
                'counts': counts, 'steady_counts': steady,
                'detections': items,
                'aruco': [m.to_dict() for m in markers]}
        self.pub_json.publish(String(data=json.dumps(data)))
        self.pub_aruco.publish(String(data=json.dumps(
            {'stamp': stamp_sec, 'markers': data['aruco']})))
        header = None
        if self.pub_det is not None or \
                self.pub_jpg.get_subscription_count() > 0:
            header = Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = str(self.get_parameter('frame_id').value)
        if self.pub_det is not None:
            self.pub_det.publish(DetectorNode._to_vision_msgs(dets, header))
        if self.pub_jpg.get_subscription_count() > 0:
            self.pub_jpg.publish(to_jpeg_msg(
                annotated, header,
                int(self.get_parameter('jpeg_quality').value)))
        return data


# ---------------------------------------------------------------------- #
# Worker: read -> skip -> detect -> draw, off the GUI thread
# ---------------------------------------------------------------------- #
# a grab() quicker than this returned a frame that was already queued up
STALE_GRAB_S = float(settings.get('gui', 'stale_grab_s'))
# ...but never skip more than this many in a row (some drivers always
# return instantly)
MAX_STALE_RUN = int(settings.get('gui', 'max_stale_run'))


class Worker(QtCore.QObject):
    result = Signal(object, dict)   # image to show, info dict
    finished = Signal(str)          # reason
    shrinking = Signal(int, int)    # frames done, total (0, 0 = finished)

    def __init__(self, ros: FastenerRosNode):
        super().__init__()
        self.ros = ros
        self.classifier = FastenerClassifier(ros.cparams)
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
        return cap, is_cam

    def _run(self, source):
        self.smoother.reset()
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
        """ArUco markers first, then fasteners (ignoring the marker
        squares). Returns detections, markers, detect time (ms)."""
        t0 = time.perf_counter()
        markers = self.aruco.detect(frame)
        exclude = self.aruco.marker_mask(frame.shape, markers) \
            if markers else None
        if self.ros.yolo is not None:
            dets = self.ros.yolo.detect(frame)
        else:
            dets = self.classifier.detect(frame, exclude)
        return dets, markers, (time.perf_counter() - t0) * 1000.0

    def _draw(self, frame, dets, markers):
        """Returns (image to show, annotated image)."""
        if self.view == 'Raw':
            return frame, frame
        annotated = draw_markers(draw_detections(frame.copy(), dets),
                                 markers)
        shown = annotated
        if self.view == 'Threshold mask' and \
                self.classifier.last_mask is not None:
            shown = self.classifier.last_mask
        return shown, annotated

    # ---------------------------------------------------------------- #
    def _run_file(self, cap):
        total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        native = cap.get(cv2.CAP_PROP_FPS)
        fps = native if 1 <= native <= 240 else \
            max(1.0, float(self.ros.get_parameter('fallback_fps').value))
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
            t_draw = time.perf_counter()

            data = self.ros.publish(dets, annotated, det_ms, pos / fps,
                                    self.smoother, markers)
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
                                            markers)
                except Exception as e:      # keep the preview alive
                    self.ros.get_logger().error(f'detection failed: {e}')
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
# Qt window
# ---------------------------------------------------------------------- #
class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, ros: FastenerRosNode):
        super().__init__()
        self.ros = ros
        self.worker = Worker(ros)
        self.worker.result.connect(self._on_result)
        self.worker.finished.connect(self._on_finished)
        self.worker.shrinking.connect(self._on_shrinking)
        self.setWindowTitle('Fastener Detector')
        self.resize(1200, 720)
        self.last_frame = None
        self._last_data = None

        # ---- video area ----
        self.video = QtWidgets.QLabel('No video - choose a source and press '
                                      'Start')
        self.video.setAlignment(QtCore.Qt.AlignCenter)
        self.video.setMinimumSize(480, 360)
        self.video.setSizePolicy(QtWidgets.QSizePolicy.Expanding,
                                 QtWidgets.QSizePolicy.Expanding)
        self.video.setStyleSheet('background:#202020;color:#aaa;')
        self.view_combo = QtWidgets.QComboBox()
        self.view_combo.addItems(VIEWS)
        self.view_combo.currentTextChanged.connect(
            lambda v: setattr(self.worker, 'view', v))
        self.progress = QtWidgets.QProgressBar()
        self.progress.setFormat('')
        left = QtWidgets.QVBoxLayout()
        left.addWidget(self.video, 1)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel('View:'))
        row.addWidget(self.view_combo)
        row.addWidget(self.progress, 1)
        left.addLayout(row)

        # ---- source group ----
        self.rb_cam = QtWidgets.QRadioButton('Webcam')
        self.rb_file = QtWidgets.QRadioButton('Video file')
        self.rb_cam.setChecked(True)
        self.cam_combo = QtWidgets.QComboBox()
        self.cam_refresh = QtWidgets.QPushButton('Refresh')
        self.cam_refresh.clicked.connect(self.refresh_cameras)
        self.file_edit = QtWidgets.QLineEdit()
        self.file_edit.setPlaceholderText('/path/to/video.mp4')
        self.file_btn = QtWidgets.QPushButton('Browse...')
        self.file_btn.clicked.connect(self._browse)
        self.loop_cb = QtWidgets.QCheckBox('Loop')
        self.loop_cb.setChecked(True)
        self.loop_cb.toggled.connect(lambda v: setattr(self.worker, 'loop', v))
        self.realtime_cb = QtWidgets.QCheckBox('Normal speed')
        self.realtime_cb.setToolTip('Unticked: run through the video as fast '
                                    'as the computer allows')
        self.realtime_cb.setChecked(True)
        self.realtime_cb.toggled.connect(
            lambda v: setattr(self.worker, 'realtime', v))
        self.every_spin = QtWidgets.QSpinBox()
        self.every_spin.setRange(1, 300)
        self.every_spin.setValue(self.worker.every)
        self.every_spin.setSuffix(' frames')
        self.every_spin.valueChanged.connect(
            lambda v: setattr(self.worker, 'every', v))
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
        self.smooth_spin.valueChanged.connect(self.worker.smoother.set_n)
        self.pale_cb = QtWidgets.QCheckBox('Find pale washers')
        self.pale_cb.setToolTip(
            'Extra search for washers that are nearly the same colour as\n'
            'the paper. Untick to make each check about a third faster.')
        self.pale_cb.setChecked(bool(ros.cparams.find_pale_washers))
        self.pale_cb.toggled.connect(
            lambda v: setattr(self.ros.cparams, 'find_pale_washers', bool(v)))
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
        for rb in (self.rb_cam, self.rb_file):
            rb.toggled.connect(self._mode_changed)

        g = QtWidgets.QGridLayout()
        g.addWidget(self.rb_cam, 0, 0)
        g.addWidget(self.cam_combo, 0, 1)
        g.addWidget(self.cam_refresh, 0, 2)
        g.addWidget(self.rb_file, 1, 0)
        g.addWidget(self.file_edit, 1, 1)
        g.addWidget(self.file_btn, 1, 2)
        opts = QtWidgets.QHBoxLayout()
        opts.addWidget(self.loop_cb)
        opts.addWidget(self.realtime_cb)
        opts.addStretch(1)
        g.addLayout(opts, 2, 1, 1, 2)
        g.addWidget(self.shrink_cb, 3, 1, 1, 2)
        g.addWidget(QtWidgets.QLabel('Check every'), 4, 0)
        g.addWidget(self.every_spin, 4, 1)
        g.addWidget(QtWidgets.QLabel('Max width'), 5, 0)
        g.addWidget(self.width_combo, 5, 1)
        g.addWidget(QtWidgets.QLabel('Min confidence'), 6, 0)
        g.addWidget(self.conf_spin, 6, 1)
        g.addWidget(QtWidgets.QLabel('Steady counts'), 7, 0)
        g.addWidget(self.smooth_spin, 7, 1)
        g.addWidget(self.pale_cb, 8, 1, 1, 2)
        btns = QtWidgets.QHBoxLayout()
        for b in (self.btn_start, self.btn_pause, self.btn_stop):
            btns.addWidget(b)
        g.addLayout(btns, 9, 0, 1, 3)
        g.setColumnStretch(1, 1)
        src_box = QtWidgets.QGroupBox('Source')
        src_box.setLayout(g)

        # ---- counts group ----
        counts = QtWidgets.QGridLayout()
        self.count_labels = {}
        for i, cls in enumerate(TARGET_CLASSES):
            b, gr, r = CLASS_COLOURS[cls]
            name = QtWidgets.QLabel(cls.replace('_', ' ').title())
            name.setStyleSheet(f'color:rgb({r},{gr},{b});font-weight:bold;'
                               'font-size:15px;')
            num = QtWidgets.QLabel('0')
            num.setStyleSheet('font-size:22px;font-weight:bold;')
            num.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
            counts.addWidget(name, i, 0)
            counts.addWidget(num, i, 1)
            self.count_labels[cls] = num
        name = QtWidgets.QLabel('ArUco markers')
        name.setStyleSheet('color:rgb(255,0,255);font-weight:bold;'
                           'font-size:15px;')
        self.aruco_count = QtWidgets.QLabel('0')
        self.aruco_count.setStyleSheet('font-size:22px;font-weight:bold;')
        self.aruco_count.setAlignment(QtCore.Qt.AlignRight |
                                      QtCore.Qt.AlignVCenter)
        counts.addWidget(name, len(TARGET_CLASSES), 0)
        counts.addWidget(self.aruco_count, len(TARGET_CLASSES), 1)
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

        self.det_list = QtWidgets.QListWidget()
        list_box = QtWidgets.QGroupBox('Details')
        lb = QtWidgets.QVBoxLayout()
        lb.addWidget(self.det_list)
        list_box.setLayout(lb)

        self.timing_lbl = QtWidgets.QLabel('')
        self.timing_lbl.setStyleSheet('font-family:monospace;')
        self.state_lbl = QtWidgets.QLabel('Idle')
        self.state_lbl.setWordWrap(True)

        right = QtWidgets.QVBoxLayout()
        right.addWidget(src_box)
        right.addWidget(aruco_box)
        right.addWidget(cnt_box)
        list_box.setMinimumHeight(140)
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
        right_w.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        right_w.setFixedWidth(420)

        central = QtWidgets.QWidget()
        lay = QtWidgets.QHBoxLayout(central)
        lay.addLayout(left, 1)
        lay.addWidget(right_w)
        self.setCentralWidget(central)

        self.refresh_cameras()
        self._apply_config_source()
        self._mode_changed()

    # ---------------- source controls ----------------
    @staticmethod
    def _cam_key(src: str) -> str:
        """'camera:0' and 'camera:/dev/video0' -> '0'."""
        dev = src[len('camera:'):] if src.startswith('camera:') else src
        m = re.fullmatch(r'(?:/dev/video)?(\d+)', dev)
        return m.group(1) if m else dev

    def _apply_config_source(self):
        """Pre-select fastener_detector.source from the settings file."""
        src = str(self.ros.get_parameter('source').value).strip()
        if not src:
            return
        if src.startswith('camera:'):
            want = self._cam_key(src)
            for i in range(self.cam_combo.count()):
                if self._cam_key(self.cam_combo.itemData(i) or '') == want:
                    self.cam_combo.setCurrentIndex(i)
                    break
            else:       # not discovered, but let the user try it anyway
                self.cam_combo.addItem(f'{src} (from settings)', src)
                self.cam_combo.setCurrentIndex(self.cam_combo.count() - 1)
            self.rb_cam.setChecked(True)
        else:
            self.file_edit.setText(src)
            self.rb_file.setChecked(True)

    def refresh_cameras(self):
        self.cam_combo.clear()
        cams = list_cameras()
        for name, src in cams:
            self.cam_combo.addItem(name, src)
        if not cams:
            self.cam_combo.addItem('No cameras found', '')
        self.statusBar().showMessage(f'{len(cams)} camera(s) found', 3000)

    def _mode_changed(self):
        cam = self.rb_cam.isChecked()
        self.cam_combo.setEnabled(cam)
        self.cam_refresh.setEnabled(cam)
        self.file_edit.setEnabled(not cam)
        self.file_btn.setEnabled(not cam)
        self.loop_cb.setEnabled(not cam)
        self.realtime_cb.setEnabled(not cam)
        self.shrink_cb.setEnabled(not cam)

    def _browse(self):
        start = os.path.dirname(self.file_edit.text()) or \
            os.path.expanduser('~')
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, 'Choose a video', start, VIDEO_FILTER)
        if path:
            self.file_edit.setText(path)
            self.rb_file.setChecked(True)

    def _start(self):
        if self.rb_cam.isChecked():
            source = self.cam_combo.currentData() or ''
            if not source:
                self.statusBar().showMessage('No camera selected', 4000)
                return
        else:
            source = os.path.abspath(os.path.expanduser(
                self.file_edit.text().strip()))
            if not os.path.isfile(source):
                self.statusBar().showMessage(f'File not found: {source}',
                                             5000)
                return
        self.btn_pause.setText('Pause')
        self.state_lbl.setText(f'Running: {source}')
        self.worker.start(source)

    def _pause(self):
        self.worker.paused = not self.worker.paused
        self.btn_pause.setText('Resume' if self.worker.paused else 'Pause')

    def _stop(self):
        self.worker.stop()
        self.btn_pause.setText('Pause')
        self.state_lbl.setText('Stopped')

    def _conf_changed(self, value):
        # takes effect from the next check
        self.ros.cparams.min_score = float(value)
        if self.ros.yolo is not None:
            self.ros.yolo.conf = float(value)

    def _width_changed(self, _):
        self.worker.max_width = int(self.width_combo.currentData())
        if self.worker.thread is not None and \
                self.worker.thread.is_alive() and self.rb_file.isChecked() and \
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

    def _on_finished(self, reason):
        self.state_lbl.setText(reason.capitalize())
        self.statusBar().showMessage(reason, 6000)

    # ---------------- worker -> UI ----------------
    def _on_result(self, img, info):
        try:
            self._show_result(img, info)
        finally:
            # ready for the next frame (live camera only sends one at a time)
            self.worker._gui_ready.set()

    def _show_result(self, img, info):
        self.last_frame = img
        self.video.setPixmap(bgr_to_qpixmap(img, self.video.size()))
        self._show_timing(info)

        data = info['data']
        # a live camera sends every frame; the counts and list only need
        # redrawing when a new check has finished
        if data is None or data is self._last_data:
            return
        self._last_data = data
        steady = data.get('steady_counts', data['counts'])
        for cls, lbl in self.count_labels.items():
            now = data['counts'].get(cls, 0)
            txt = str(steady.get(cls, 0))
            if now != steady.get(cls, 0):
                txt += f'  <span style="font-size:12px;color:#888">' \
                       f'(this frame {now})</span>'
            lbl.setText(txt)
        markers = data.get('aruco', [])
        self.aruco_count.setText(str(len(markers)))
        self.det_list.clear()
        for m in markers:
            txt = f'ArUco {m["id"]:<6} at ({m["center"][0]:.0f}, ' \
                  f'{m["center"][1]:.0f})  {round(m["angle_deg"]) + 0:d}°'
            if 'distance_m' in m:
                txt += f'  {m["distance_m"] * 100:.1f} cm'
                if m.get('approximate_pose'):
                    txt += ' (approx.)'
            self.det_list.addItem(txt)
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
            self.det_list.addItem(f'{d["label"]:<13} {d["score"]:.2f}{extra}')

    def _show_timing(self, info):
        if info['is_cam']:
            self.timing_lbl.setText(
                f'{info["size"]}, camera {info.get("cam_fps", 0):4.1f} fps\n'
                + (f'frame age {info["age"] * 1000:4.0f} ms   '
                   if info.get('age') is not None else '')
                + f'old frames skipped {info.get("dropped", 0)}\n'
                f'check every {info["every"]} frames (when free)\n'
                f'detect {info["detect_ms"]:5.0f} ms   '
                f'{info["rate"]:4.1f} checks/s')
        else:
            self.timing_lbl.setText(
                f'{info["size"]}, every {info["every"]} frames\n'
                f'read  {info["read_ms"]:6.0f} ms   detect '
                f'{info["detect_ms"]:4.0f} ms\ndraw  {info["draw_ms"]:6.0f}'
                f' ms   {info["rate"]:4.1f} checks/s')
        if info['total'] > 0:
            self.progress.setRange(0, info['total'])
            self.progress.setValue(min(info['pos'], info['total']))
            self.progress.setFormat('frame %v / %m')
        else:
            self.progress.setRange(0, 1)
            self.progress.setValue(0)
            self.progress.setFormat('live')

    def resizeEvent(self, e):  # noqa: N802 - Qt naming
        super().resizeEvent(e)
        if self.last_frame is not None:
            self.video.setPixmap(bgr_to_qpixmap(self.last_frame,
                                                self.video.size()))

    def closeEvent(self, e):  # noqa: N802 - Qt naming
        self.worker.stop()
        super().closeEvent(e)


def main(args=None):
    rclpy.init(args=args)
    app = QtWidgets.QApplication(sys.argv)
    node = FastenerRosNode()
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
    win.worker.stop()
    executor.shutdown()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
