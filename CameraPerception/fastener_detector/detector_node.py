"""Fastener detector node.

Subscribes:  image (sensor_msgs/Image)  -> remapped to /camera/image_raw
Publishes:   ~/detections       vision_msgs/Detection2DArray (if installed)
             ~/detections_json  std_msgs/String  (always; used by the GUI)
             ~/annotated_image  sensor_msgs/Image
             ~/annotated_image/compressed  sensor_msgs/CompressedImage (JPEG)
             ~/debug_mask       sensor_msgs/Image (if publish_debug_mask)
             ~/aruco_markers    std_msgs/String JSON: id, corners, centre,
                                angle, and distance/pose if
                                aruco_marker_length_m is set

detect_every (default 10): only look for parts on every Nth frame. The
annotated video still runs at full rate, showing the most recent results;
detections / detections_json are published only when a check runs.

Backends
  classical  - geometry/thread analysis in classifier.py (default, no
               training needed)
  yolo       - an Ultralytics YOLO model you trained on your own parts.
               Class names in the model should be hex_screw, hex_bolt,
               washer (synonyms like "bolt", "screw" are mapped).

Every field of ClassifierParams is a ROS parameter and can be tuned live:
  ros2 param set /fastener_detector thread_ripple_thresh 0.012
or with rqt_reconfigure.
"""
import json
import time
from typing import List, Optional

import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from .aruco import ArucoDetector, ArucoParams, draw_markers
from .classifier import (ALL_CLASSES, ClassifierParams, CountSmoother,
                         Detection, FastenerClassifier, HEX_BOLT, HEX_SCREW,
                         WASHER, draw_detections)
from .image_utils import cv2_to_imgmsg, imgmsg_to_bgr, to_jpeg_msg
from .work_area import WorkAreaFinder, WorkAreaParams, draw_work_area

try:
    from vision_msgs.msg import (Detection2D, Detection2DArray,
                                 ObjectHypothesisWithPose)
    HAVE_VISION_MSGS = True
except ImportError:  # optional dependency
    HAVE_VISION_MSGS = False

YOLO_NAME_MAP = {
    'hex_screw': HEX_SCREW, 'hexscrew': HEX_SCREW, 'screw': HEX_SCREW,
    'cap_screw': HEX_SCREW, 'hex_cap_screw': HEX_SCREW,
    'hex_bolt': HEX_BOLT, 'hexbolt': HEX_BOLT, 'bolt': HEX_BOLT,
    'washer': WASHER, 'flat_washer': WASHER,
}


def rotated_box_px(d) -> Optional[List[List[float]]]:
    """4 corners (px) of a screw's tight rotated box, or None for other
    parts. Uses the classifier's rotated_box, else the contour's."""
    if d.label != 'hex_screw':
        return None
    box = d.rotated_box
    if box is None and d.contour is not None and len(d.contour) >= 3:
        box = cv2.boxPoints(cv2.minAreaRect(d.contour))
    if box is None:
        return None
    return [[round(float(x), 1), round(float(y), 1)]
            for x, y in np.asarray(box, np.float64).reshape(-1, 2)]


class YoloBackend:
    def __init__(self, model_path: str, conf: float, device: str):
        from ultralytics import YOLO  # imported lazily: optional dependency
        self.model = YOLO(model_path)
        self.conf = conf
        self.device = device or None

    def detect(self, bgr: np.ndarray) -> List[Detection]:
        res = self.model.predict(bgr, conf=self.conf, device=self.device,
                                 verbose=False)[0]
        out = []
        for xyxy, cls, conf in zip(res.boxes.xyxy.cpu().numpy(),
                                   res.boxes.cls.cpu().numpy(),
                                   res.boxes.conf.cpu().numpy()):
            raw = str(res.names[int(cls)]).lower().replace(' ', '_') \
                .replace('-', '_')
            label = YOLO_NAME_MAP.get(raw, raw)
            x1, y1, x2, y2 = [int(round(v)) for v in xyxy]
            cnt = np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]],
                           np.int32).reshape(-1, 1, 2)
            out.append(Detection(label, float(conf),
                                 (x1, y1, x2 - x1, y2 - y1), cnt))
        return out


class DetectorNode(Node):
    def __init__(self):
        super().__init__('fastener_detector')
        self.declare_parameter('backend', 'classical')
        self.declare_parameter('yolo_model', '')
        self.declare_parameter('yolo_conf', 0.4)
        self.declare_parameter('yolo_device', '')
        self.declare_parameter('publish_debug_mask', False)
        self.declare_parameter('detect_every', 10)
        self.declare_parameter('smooth_checks', 5)
        # only look for parts inside the white rectangle (sheet of paper)
        self.declare_parameter('cam1_white_rect_only', True)
        self.wparams = WorkAreaParams()
        for field, value in vars(WorkAreaParams()).items():
            self.declare_parameter('white_rect_' + field, value)
            setattr(self.wparams, field, type(value)(
                self.get_parameter('white_rect_' + field).value))
        self.work_area = WorkAreaFinder(self.wparams)
        self.aparams = ArucoParams()
        for name, field in self._ARUCO_MAP.items():
            self.declare_parameter(name, getattr(self.aparams, field))
            cur = getattr(self.aparams, field)
            setattr(self.aparams, field,
                    type(cur)(self.get_parameter(name).value))
        self.aruco = ArucoDetector(self.aparams)
        self._last_markers = []
        self.smoother = CountSmoother(
            int(self.get_parameter('smooth_checks').value))
        self._frame_no = 0
        self._last_shape = None
        self._last_dets = []
        self._last_ms = 0.0

        self.cparams = ClassifierParams()
        for name, value in self.cparams.as_dict().items():
            self.declare_parameter(name, value)
            setattr(self.cparams, name,
                    type(value)(self.get_parameter(name).value))
        self.classifier = FastenerClassifier(self.cparams)
        self.yolo = None
        self._reload_timer = None
        self._load_backend()

        self.add_on_set_parameters_callback(self._on_params)

        self.sub = self.create_subscription(Image, 'image', self._on_image,
                                            qos_profile_sensor_data)
        self.pub_annot = self.create_publisher(Image, '~/annotated_image',
                                               qos_profile_sensor_data)
        self.pub_mask = self.create_publisher(Image, '~/debug_mask',
                                              qos_profile_sensor_data)
        # JPEG versions: ~30x smaller, used by the GUI
        self.pub_annot_jpg = self.create_publisher(
            CompressedImage, '~/annotated_image/compressed',
            qos_profile_sensor_data)
        self.pub_mask_jpg = self.create_publisher(
            CompressedImage, '~/debug_mask/compressed',
            qos_profile_sensor_data)
        self.pub_json = self.create_publisher(String, '~/detections_json', 10)
        self.pub_aruco = self.create_publisher(String, '~/aruco_markers', 10)
        self.pub_det = self.create_publisher(
            Detection2DArray, '~/detections', 10) if HAVE_VISION_MSGS else None
        if not HAVE_VISION_MSGS:
            self.get_logger().warn(
                'vision_msgs not installed: only ~/detections_json will be '
                'published (sudo apt install ros-$ROS_DISTRO-vision-msgs)')
        self.get_logger().info(
            f'fastener_detector ready (backend={self.backend_name})')

    # -------------------------------------------------------------- #
    @property
    def backend_name(self) -> str:
        return 'yolo' if self.yolo is not None else 'classical'

    def _load_backend(self):
        backend = self.get_parameter('backend').value
        self.yolo = None
        if backend != 'yolo':
            return
        path = self.get_parameter('yolo_model').value
        try:
            self.yolo = YoloBackend(path, self.get_parameter('yolo_conf').value,
                                    self.get_parameter('yolo_device').value)
            self.get_logger().info(f'loaded YOLO model {path}')
        except Exception as e:  # noqa: BLE001 - report and fall back
            self.get_logger().error(
                f'could not load YOLO model "{path}" ({e}); '
                'falling back to classical backend')

    _ARUCO_MAP = {'aruco_enabled': 'enabled', 'aruco_dictionary': 'dictionary',
                  'aruco_marker_length_m': 'marker_length_m',
                  'camera_fx': 'fx', 'camera_fy': 'fy',
                  'camera_cx': 'cx', 'camera_cy': 'cy'}

    def _on_params(self, params):
        reload = False
        for p in params:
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
            elif hasattr(self.cparams, p.name):
                current = getattr(self.cparams, p.name)
                try:
                    setattr(self.cparams, p.name, type(current)(p.value))
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False, reason=f'bad value for {p.name}')
            elif p.name in ('backend', 'yolo_model', 'yolo_device'):
                reload = True
            elif p.name == 'smooth_checks':
                self.smoother.set_n(int(p.value))
            elif p.name == 'yolo_conf' and self.yolo is not None:
                self.yolo.conf = float(p.value)
        if reload and self._reload_timer is None:
            # new values are only stored after this callback returns, so
            # reload the backend from a one-shot timer
            self._reload_timer = self.create_timer(0.05, self._deferred_reload)
        return SetParametersResult(successful=True)

    def _deferred_reload(self):
        self.destroy_timer(self._reload_timer)
        self._reload_timer = None
        self._load_backend()

    # -------------------------------------------------------------- #
    def _on_image(self, msg: Image):
        t0 = time.perf_counter()
        try:
            frame = imgmsg_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        # run detection only on every Nth frame; in between, keep showing
        # the video with the last results drawn on it
        every = max(1, int(self.get_parameter('detect_every').value))
        if frame.shape != self._last_shape:      # new source: check now
            self._frame_no = 0
            self._last_shape = frame.shape
            self.smoother.reset()
            self.work_area.reset()
        run = self._frame_no % every == 0
        rect_only = bool(self.get_parameter('cam1_white_rect_only').value)
        self._frame_no += 1
        if run:
            markers = self.aruco.detect(frame)
            exclude = self.aruco.marker_mask(frame.shape, markers) \
                if markers else None
            inside = None
            quad = self.work_area.update(frame) if rect_only else None
            if rect_only and quad is None:
                dets = []                    # no white rectangle: no parts
            else:
                if quad is not None:
                    inside = self.work_area.inside_mask(frame.shape, quad)
                    outside = cv2.bitwise_not(inside)
                    exclude = outside if exclude is None else \
                        cv2.bitwise_or(exclude, outside)
                if self.yolo is not None:
                    dets = self.yolo.detect(frame)
                else:
                    dets = self.classifier.detect(frame, exclude)
                if inside is not None:
                    dets = WorkAreaFinder.keep_inside(dets, inside)
            self._last_dets = dets
            self._last_markers = markers
            self._last_ms = (time.perf_counter() - t0) * 1000.0
        dets, ms = self._last_dets, self._last_ms

        annotated = draw_detections(frame, dets)
        if rect_only:
            draw_work_area(annotated, self.work_area.last,
                           self.work_area.found_now)
        annotated = draw_markers(annotated, self._last_markers)
        left = (every - self._frame_no % every) % every
        note = f'{self.backend_name} {ms:.0f} ms'
        if every > 1:
            note += f' | checking every {every} frames, next in {left}'
        cv2.putText(annotated, note,
                    (10, annotated.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (255, 255, 255), 1, cv2.LINE_AA)
        # only build outputs somebody is listening to
        if self.pub_annot.get_subscription_count() > 0:
            self.pub_annot.publish(cv2_to_imgmsg(annotated, msg.header.stamp,
                                                 msg.header.frame_id))
        if self.pub_annot_jpg.get_subscription_count() > 0:
            self.pub_annot_jpg.publish(to_jpeg_msg(annotated, msg.header))
        if not run:
            return        # results unchanged: nothing new to publish
        mask = self.classifier.last_mask
        if self.get_parameter('publish_debug_mask').value and \
                mask is not None and self.yolo is None:
            if self.pub_mask.get_subscription_count() > 0:
                self.pub_mask.publish(cv2_to_imgmsg(mask, msg.header.stamp,
                                                    msg.header.frame_id))
            if self.pub_mask_jpg.get_subscription_count() > 0:
                self.pub_mask_jpg.publish(to_jpeg_msg(mask, msg.header))

        counts = {c: 0 for c in ALL_CLASSES}
        items = []
        for d in dets:
            counts[d.label] = counts.get(d.label, 0) + 1
            item = {'label': d.label, 'score': round(d.score, 3),
                    'bbox': [int(v) for v in d.bbox],
                    'info': {k: (round(v, 4) if isinstance(v, float)
                                 else v) for k, v in d.info.items()}}
            box = rotated_box_px(d)
            if box is not None:
                # screws: the tight rotated box, so the localiser can tell
                # which way the screw lies (its long side)
                item['rotated_box'] = box
            items.append(item)
        self.pub_json.publish(String(data=json.dumps({
            'stamp': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            'backend': self.backend_name, 'latency_ms': round(ms, 1),
            # size of the picture the boxes are in (the depth check scales
            # them to the depth image)
            'image_size': [int(frame.shape[1]), int(frame.shape[0])],
            'counts': counts,
            'steady_counts': self.smoother.update(counts),
            'detections': items,
            'aruco': [m.to_dict() for m in self._last_markers],
            'work_area': None if self.work_area.last is None or not rect_only
            else [[round(float(x), 1), round(float(y), 1)]
                  for x, y in self.work_area.last]})))
        self.pub_aruco.publish(String(data=json.dumps({
            'stamp': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            'markers': [m.to_dict() for m in self._last_markers]})))

        if self.pub_det is not None:
            self.pub_det.publish(self._to_vision_msgs(dets, msg.header))

    @staticmethod
    def _to_vision_msgs(dets: List[Detection], header):
        arr = Detection2DArray()
        arr.header = header
        for d in dets:
            m = Detection2D()
            m.header = header
            cx, cy = d.center
            if hasattr(m.bbox.center, 'position'):   # Humble and newer
                m.bbox.center.position.x = float(cx)
                m.bbox.center.position.y = float(cy)
            else:                                    # Foxy / Galactic
                m.bbox.center.x = float(cx)
                m.bbox.center.y = float(cy)
            m.bbox.size_x = float(d.bbox[2])
            m.bbox.size_y = float(d.bbox[3])
            hyp = ObjectHypothesisWithPose()
            if hasattr(hyp, 'hypothesis'):
                hyp.hypothesis.class_id = d.label
                hyp.hypothesis.score = float(d.score)
            else:
                hyp.id = d.label
                hyp.score = float(d.score)
            m.results.append(hyp)
            if hasattr(m, 'id'):
                m.id = d.label
            arr.detections.append(m)
        return arr


def main(args=None):
    rclpy.init(args=args)
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
