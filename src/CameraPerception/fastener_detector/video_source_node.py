"""Publishes frames from a webcam or a video file.

Parameters - defaults in config/camera_perception.yaml (camera:,
video_source: and fastener_detector.source); all can be changed at runtime:
  source      ''                 -> idle, nothing published
              'camera:0'         -> webcam index 0
              'camera:/dev/video2' -> webcam by device path
              '/path/to/clip.mp4'  -> video file
  loop        restart a video file when it ends            (default True)
  paused      hold the current frame                       (default False)
  fps         publish rate; 0 = file's native rate / fallback_fps for cameras
  width/height requested camera resolution, 0 = driver default
  camera_fps  frame rate asked of a webcam, 0 = its default
  max_width   frames wider than this are scaled down before publishing
              (0 = never). Keeps ROS image traffic small.
  frame_id    header frame id

Topics:
  ~/image_raw  -> remapped to /camera/image_raw in the launch file
  ~/status     std_msgs/String JSON: {state, source, frame, frames, fps, error}
"""
import json
import os
import re
import time
from collections import deque

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from . import settings
from .image_utils import cv2_to_imgmsg


def open_capture(source: str):
    """Return (cv2.VideoCapture, is_camera) or raise RuntimeError."""
    if source.startswith('camera:'):
        dev = source[len('camera:'):]
        is_camera = True
        if dev.isdigit():
            cap = cv2.VideoCapture(int(dev), cv2.CAP_V4L2) \
                if os.name == 'posix' else cv2.VideoCapture(int(dev))
            if not cap.isOpened():          # non-V4L2 platforms
                cap = cv2.VideoCapture(int(dev))
        else:
            # OpenCV's V4L2 backend opens by index, so /dev/video2 -> 2
            m = re.fullmatch(r'/dev/video(\d+)', dev)
            cap = cv2.VideoCapture(int(m.group(1)), cv2.CAP_V4L2) if m \
                else cv2.VideoCapture(dev)
    else:
        is_camera = False
        if not os.path.isfile(source):
            raise RuntimeError(f'video file not found: {source}')
        cap = cv2.VideoCapture(source)
    if not cap.isOpened():
        raise RuntimeError(f'could not open source: {source}')
    return cap, is_camera


class VideoSourceNode(Node):
    def __init__(self):
        super().__init__('video_source')
        # every default comes from config/camera_perception.yaml
        cfg = settings.node_params('video_source')
        for name in ('source', 'loop', 'fps', 'width', 'height', 'frame_id',
                     'max_width', 'fallback_fps', 'camera_fps'):
            self.declare_parameter(name, cfg[name])
        self.declare_parameter('paused', False)
        self._pub_times = deque()

        self.pub = self.create_publisher(Image, '~/image_raw',
                                         qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '~/status', 10)

        self.cap = None
        self.is_camera = False
        self.reopen_needed = True
        self.error = ''
        self.frame_idx = 0
        self.frame_count = 0
        self.last_frame = None
        self.timer = None
        self.period = 1.0 / self._fallback_fps()

        self.add_on_set_parameters_callback(self._on_params)
        self._set_timer(self.period)
        self.create_timer(0.5, self._publish_status)
        self.get_logger().info(f'video_source ready ({settings.summary()})')

    def _fallback_fps(self) -> float:
        return max(1.0, float(self.get_parameter('fallback_fps').value))

    # -------------------------------------------------------------- #
    def _on_params(self, params):
        for p in params:
            if p.name in ('source', 'width', 'height', 'fps', 'camera_fps'):
                # reopen from the timer, never block inside this callback
                self.reopen_needed = True
            if p.name == 'source' and p.value and \
                    not str(p.value).startswith('camera:') and \
                    not os.path.isfile(str(p.value)):
                return SetParametersResult(
                    successful=False,
                    reason=f'file not found: {p.value}')
        return SetParametersResult(successful=True)

    def _set_timer(self, period):
        if self.timer is not None and abs(period - self.period) < 1e-6:
            return
        if self.timer is not None:
            self.destroy_timer(self.timer)
        self.period = period
        self.timer = self.create_timer(period, self._tick)

    def _close(self):
        if self.cap is not None:
            self.cap.release()
        self.cap = None
        self.last_frame = None

    def _reopen(self):
        self.reopen_needed = False
        self._close()
        self.error = ''
        self.frame_idx = 0
        self.frame_count = 0
        source = self.get_parameter('source').value
        if not source:
            self._set_timer(0.1)
            return
        try:
            self.cap, self.is_camera = open_capture(source)
        except RuntimeError as e:
            self.error = str(e)
            self.get_logger().error(self.error)
            return
        w = self.get_parameter('width').value
        h = self.get_parameter('height').value
        if self.is_camera:
            # MJPG is far faster than raw YUYV over USB, and especially
            # through VirtualBox webcam passthrough
            self.cap.set(cv2.CAP_PROP_FOURCC,
                         cv2.VideoWriter_fourcc(*'MJPG'))
            if w > 0 and h > 0:
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            cam_fps = float(self.get_parameter('camera_fps').value)
            if cam_fps > 0:
                self.cap.set(cv2.CAP_PROP_FPS, cam_fps)
            # always hand out the newest frame, never a queued old one
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.get_logger().info(
                'camera delivering %dx%d' % (
                    self.cap.get(cv2.CAP_PROP_FRAME_WIDTH),
                    self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        self.frame_count = 0 if self.is_camera else \
            int(self.cap.get(cv2.CAP_PROP_FRAME_COUNT))
        fps = float(self.get_parameter('fps').value)
        if fps <= 0:
            native = self.cap.get(cv2.CAP_PROP_FPS)
            cam_fps = float(self.get_parameter('camera_fps').value)
            if not self.is_camera and 1 <= native <= 240:
                fps = native
            elif self.is_camera and cam_fps > 0:
                fps = cam_fps
            else:
                fps = self._fallback_fps()
        self._set_timer(1.0 / fps)
        self.get_logger().info(f'opened {source} @ {fps:.1f} fps')

    # -------------------------------------------------------------- #
    def _tick(self):
        if self.reopen_needed:
            self._reopen()
        if self.cap is None:
            return
        frame = None
        if self.get_parameter('paused').value and self.last_frame is not None:
            frame = self.last_frame
        else:
            ok, frame = self.cap.read()
            if not ok:
                if not self.is_camera and self.get_parameter('loop').value:
                    self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    self.frame_idx = 0
                    ok, frame = self.cap.read()
                if not ok:
                    if self.is_camera:
                        self.error = 'camera read failed'
                    else:
                        self.error = ''
                        self.get_logger().info('end of video')
                    self._close()
                    return
            self.frame_idx += 1
            max_w = int(self.get_parameter('max_width').value)
            if max_w > 0 and frame.shape[1] > max_w:
                # big frames (e.g. 1080p phone video) are slow to pass
                # between ROS nodes; shrink them once here
                scale = max_w / frame.shape[1]
                frame = cv2.resize(frame, None, fx=scale, fy=scale,
                                   interpolation=cv2.INTER_AREA)
            self.last_frame = frame
        self._pub_times.append(time.monotonic())
        self.pub.publish(cv2_to_imgmsg(
            frame, self.get_clock().now().to_msg(),
            self.get_parameter('frame_id').value))

    def _measured_fps(self) -> float:
        now = time.monotonic()
        while self._pub_times and now - self._pub_times[0] > 2.0:
            self._pub_times.popleft()
        if len(self._pub_times) < 2:
            return 0.0
        span = self._pub_times[-1] - self._pub_times[0]
        return round((len(self._pub_times) - 1) / span, 1) if span > 0 else 0.0

    def _publish_status(self):
        source = self.get_parameter('source').value
        if self.error:
            state = 'error'
        elif self.cap is None:
            state = 'idle' if not source else 'finished'
        elif self.get_parameter('paused').value:
            state = 'paused'
        else:
            state = 'running'
        self.status_pub.publish(String(data=json.dumps({
            'state': state, 'source': source, 'frame': self.frame_idx,
            'frames': self.frame_count, 'fps': self._measured_fps(),
            'target_fps': round(1.0 / self.period, 2),
            'error': self.error})))

    def destroy_node(self):
        self._close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VideoSourceNode()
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
