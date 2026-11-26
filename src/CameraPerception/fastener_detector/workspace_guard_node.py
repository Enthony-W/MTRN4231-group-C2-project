"""Workspace guard node: stops the robot arm when webcam 2 sees a person's
arm inside the area marked out by the global ArUco markers.

  ros2 run fastener_detector workspace_guard --ros-args -p source:=camera:2
  ros2 launch fastener_detector workspace_guard.launch.py

The detection itself is in workspace_guard.py (zone from the markers, skin
colour + background change for the arm, debounce, fail-safe).

Settings: config/camera_perception.yaml (workspace_guard: section).

Camera
  source       'camera:2' (default) / 'camera:/dev/video2' / a video file.
               The node opens the camera itself.
  image_topic  if set (e.g. /overhead_camera/image_raw), subscribe to that
               topic instead of opening `source` - use this when another node
               already owns webcam 2 (a V4L2 camera can only be opened once).

Publishes
  /workspace_guard/stop   std_msgs/Bool, True = arm must not move.
                          Sent every 1/publish_rate s (a heartbeat) and at
                          once on every change. Reliable + transient local,
                          so a late subscriber gets the current value.
                          The manipulator treats a missing heartbeat as STOP.
  ~/status                std_msgs/String JSON (reason, blobs, zone, markers)
  ~/annotated_image/compressed  JPEG with the zone and arm drawn on; with
                          debug_overlay every stage of the arm test is
                          tinted (blue = table colour, ignored; yellow =
                          skin colour but not moving; red = arm pixels;
                          orange outline = arm blob; grey = too small)

Services
  ~/reset            std_srvs/Trigger: clear a latched stop and relearn the
                     background (keep the area clear while it relearns)
  ~/reset_learn_now  same, but take the next frame as the background at once

Fail-safe: STOP while the zone markers have not been seen
(stop_if_no_zone), while the camera gives no frames for stale_timeout_s, or
if the guard crashes. It is a vision aid, not a certified safety device:
keep the robot's own protective stop / e-stop in use.
"""
import json
import threading
import time
from dataclasses import fields

import cv2
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger

from . import settings
from .aruco import ArucoParams, draw_markers
from .image_utils import imgmsg_to_bgr, to_jpeg_msg
from .video_source_node import open_capture
from .workspace_guard import GuardParams, WorkspaceGuard, draw_guard, parse_ids

STOP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)

# ROS name -> ArucoParams field (the guard only uses the dictionary)
_ARUCO_MAP = {'aruco_dictionary': 'dictionary'}


class WorkspaceGuardNode(Node):
    def __init__(self):
        super().__init__('workspace_guard')
        dp = self.declare_parameter
        # every default comes from config/camera_perception.yaml
        # (camera:, aruco: and workspace_guard: sections)
        cfg = settings.node_params('workspace_guard')
        for name in ('source', 'image_topic', 'width', 'height',
                     'camera_fps', 'max_width', 'fallback_fps', 'frame_id',
                     'stop_topic', 'publish_rate', 'stale_timeout_s',
                     'status_period_s', 'publish_annotated', 'jpeg_quality',
                     'show_window', 'camera_retry_s', 'aruco_dictionary',
                     'debug_overlay'):
            dp(name, cfg[name])

        self.gparams = GuardParams()
        for f in fields(GuardParams):
            v = getattr(self.gparams, f.name)
            if f.name == 'zone_marker_ids':
                dp(f.name, cfg[f.name])   # "0 1 2 3"; '' = every marker
                self.gparams.zone_marker_ids = parse_ids(
                    self.get_parameter(f.name).value)
            else:
                dp(f.name, cfg[f.name])
                setattr(self.gparams, f.name,
                        type(v)(self.get_parameter(f.name).value))
        self.aparams = ArucoParams(
            dictionary=str(self.get_parameter('aruco_dictionary').value))
        self.guard = WorkspaceGuard(self.gparams, self.aparams)
        self.lock = threading.Lock()      # guards self.guard
        self._log_table_file()

        self.stop_pub = self.create_publisher(
            Bool, str(self.get_parameter('stop_topic').value), STOP_QOS)
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.img_pub = self.create_publisher(
            CompressedImage, '~/annotated_image/compressed',
            qos_profile_sensor_data)
        self.create_service(Trigger, '~/reset', self._on_reset)
        self.create_service(Trigger, '~/reset_learn_now',
                            lambda rq, rs: self._on_reset(rq, rs, True))

        self._stop = True                 # fail safe until the first frame
        self._reason = 'starting - no frame yet'
        self._last_frame_t = None
        self._last_published = None
        self._last_status = {}
        self._frames = 0
        self._running = True
        self._pub_lock = threading.Lock()

        self.add_on_set_parameters_callback(self._on_params)
        rate = max(1.0, float(self.get_parameter('publish_rate').value))
        self.create_timer(1.0 / rate, self._heartbeat)
        self.create_timer(
            max(0.05, float(self.get_parameter('status_period_s').value)),
            self._publish_status)

        topic = str(self.get_parameter('image_topic').value)
        if topic:
            self.create_subscription(Image, topic, self._on_image,
                                     qos_profile_sensor_data)
            self.get_logger().info(f'workspace guard watching topic {topic}')
        else:
            self._thread = threading.Thread(target=self._camera_loop,
                                            daemon=True)
            self._thread.start()
        self.get_logger().info(settings.summary())
        self._publish_stop()

    # -------------------------------------------------------------- #
    def _on_params(self, params):
        with self.lock:
            for p in params:
                if p.name == 'zone_marker_ids':
                    try:
                        self.gparams.zone_marker_ids = parse_ids(p.value)
                    except ValueError:
                        return SetParametersResult(
                            successful=False,
                            reason='zone_marker_ids: e.g. "0 1 2 3" or ""')
                    self.guard.reset(forget_markers=True)
                elif hasattr(self.gparams, p.name):
                    cur = getattr(self.gparams, p.name)
                    setattr(self.gparams, p.name, type(cur)(p.value))
                elif p.name in _ARUCO_MAP:
                    setattr(self.aparams, _ARUCO_MAP[p.name], str(p.value))
                    self.guard.aruco = type(self.guard.aruco)(self.aparams)
                    self.guard.reset(forget_markers=True)
        return SetParametersResult(successful=True)

    def _log_table_file(self):
        path = self.gparams.table_model_file
        if not (self.gparams.use_table_colours and path):
            return
        if self.guard.table_from_file:
            self.get_logger().info(
                f'table colours loaded from {path}: an arm in the zone '
                'while learning the background is spotted even on a '
                'skin-coloured (wooden) table')
        else:
            self.get_logger().warn(
                f'no saved table colours ({path}): if the table is skin '
                'coloured, keep the zone clear while the background is '
                'learned - they are saved for next time')

    def _on_reset(self, _req, resp, learn_now=False):
        with self.lock:
            self.guard.reset(learn_now=learn_now)
        resp.success = True
        resp.message = ('background taken from the next frame'
                        if learn_now else
                        'relearning background - keep the area clear')
        self.get_logger().warn('reset: ' + resp.message)
        return resp

    # -------------------------------------------------------------- #
    def _camera_loop(self):
        cap, source = None, None
        while self._running and rclpy.ok():
            want = str(self.get_parameter('source').value)
            if cap is None or want != source:
                if cap is not None:
                    cap.release()
                cap, source = None, want
                try:
                    cap, is_cam = open_capture(want)
                    if is_cam:
                        cap.set(cv2.CAP_PROP_FOURCC,
                                cv2.VideoWriter_fourcc(*'MJPG'))
                        w = int(self.get_parameter('width').value)
                        h = int(self.get_parameter('height').value)
                        if w > 0 and h > 0:
                            cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
                        fps = float(self.get_parameter('camera_fps').value)
                        if fps > 0:
                            cap.set(cv2.CAP_PROP_FPS, fps)
                        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                    self.get_logger().info(f'workspace guard opened {want}')
                except RuntimeError as e:
                    self._set_state(True, f'camera error: {e}')
                    self.get_logger().error(str(e), throttle_duration_sec=5.0)
                    cap = None
                    time.sleep(max(0.1, float(
                        self.get_parameter('camera_retry_s').value)))
                    continue
            ok, frame = cap.read()
            if not ok:
                if not want.startswith('camera:'):      # video file: loop
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                self._set_state(True, 'camera read failed')
                cap.release()
                cap = None
                time.sleep(0.5)
                continue
            self._process(frame)
            if not want.startswith('camera:'):
                time.sleep(1.0 / max(1.0, float(
                    self.get_parameter('fallback_fps').value)))
        if cap is not None:
            cap.release()

    def _on_image(self, msg: Image):
        try:
            frame = imgmsg_to_bgr(msg)
        except ValueError as e:
            self._set_state(True, f'bad image: {e}')
            return
        self._process(frame)

    def _process(self, frame):
        max_w = int(self.get_parameter('max_width').value)
        if max_w > 0 and frame.shape[1] > max_w:
            s = max_w / frame.shape[1]
            frame = cv2.resize(frame, None, fx=s, fy=s,
                               interpolation=cv2.INTER_AREA)
        try:
            with self.lock:
                markers = self.guard.aruco.detect(frame)
                res = self.guard.process(frame, markers=markers)
        except Exception as e:                           # noqa: BLE001
            self._set_state(True, f'guard error: {e}')
            self.get_logger().error(f'guard error: {e}',
                                    throttle_duration_sec=2.0)
            return
        self._frames += 1
        self._last_frame_t = time.monotonic()
        saved = self.guard.saved_table_to
        if saved:
            self.guard.saved_table_to = None
            self.get_logger().info(f'table colours saved to {saved}')
        self._last_status = res.to_dict()
        self._set_state(res.stop, res.reason)

        show = bool(self.get_parameter('show_window').value)
        if bool(self.get_parameter('publish_annotated').value) or show:
            out = draw_guard(
                draw_markers(frame.copy(), markers), res,
                debug=bool(self.get_parameter('debug_overlay').value))
            if self.img_pub.get_subscription_count() > 0:
                hdr = Header(stamp=self.get_clock().now().to_msg(),
                             frame_id=str(
                                 self.get_parameter('frame_id').value))
                self.img_pub.publish(to_jpeg_msg(
                    out, hdr, int(self.get_parameter('jpeg_quality').value)))
            if show:
                cv2.imshow('workspace guard', out)
                key = cv2.waitKey(1) & 0xFF
                if key == ord('r'):
                    with self.lock:
                        self.guard.reset()

    # -------------------------------------------------------------- #
    def _set_state(self, stop: bool, reason: str):
        self._stop, self._reason = stop, reason
        self._publish_stop()            # at once, not at the next heartbeat

    def _effective_stop(self):
        if self._last_frame_t is None:
            return True, self._reason
        age = time.monotonic() - self._last_frame_t
        limit = float(self.get_parameter('stale_timeout_s').value)
        if limit > 0 and age > limit:
            return True, f'camera stale ({age:.1f}s since last frame)'
        return self._stop, self._reason

    def _publish_stop(self):
        with self._pub_lock:
            stop, reason = self._effective_stop()
            if stop != self._last_published:
                log = self.get_logger().warn if stop \
                    else self.get_logger().info
                # One call per severity: rclpy raises "Logger severity cannot
                # be changed between calls" if one line logs at two levels
                if stop:
                    self.get_logger().warn('STOP: ' + reason)
                else:
                    self.get_logger().info('CLEAR: ' + reason)
                # Loud, easy-to-spot announcement for testing the stop
                if stop and reason.startswith('ARM IN ZONE'):
                    log('#### HUMAN ARM DETECTED - STOP SIGNAL SENT on '
                        f'{self.get_parameter("stop_topic").value} ####')
                elif not stop and self._last_published:
                    log('#### WORKSPACE CLEAR - RESUME SIGNAL SENT ####')
            self._last_published = stop
            self.stop_pub.publish(Bool(data=bool(stop)))

    def _heartbeat(self):
        self._publish_stop()

    def _publish_status(self):
        stop, reason = self._effective_stop()
        st = dict(self._last_status)
        st.update({'stop': stop, 'reason': reason, 'frames': self._frames})
        self.status_pub.publish(String(data=json.dumps(st)))

    def destroy_node(self):
        self._running = False
        # last word: stop (the manipulator would time out to STOP anyway)
        try:
            self.stop_pub.publish(Bool(data=True))
        except Exception:                                # noqa: BLE001
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WorkspaceGuardNode()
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


if __name__ == '__main__':
    main()
