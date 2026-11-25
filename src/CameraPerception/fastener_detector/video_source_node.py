"""Publishes frames from a webcam or a video file.

Parameters (all can be changed at runtime, e.g. by the GUI):
  source      ''                 -> idle, nothing published
              'camera:0'         -> webcam index 0
              'camera:/dev/video2' -> webcam by device path
              '/path/to/clip.mp4'  -> video file
  loop        restart a video file when it ends            (default True)
  paused      hold the current frame                       (default False)
  fps         publish rate; 0 = file's native rate / 30 for cameras
  width/height requested camera resolution, 0 = driver default
  max_width   frames wider than this are scaled down before publishing
              (0 = never). Keeps ROS image traffic small.
  frame_id    header frame id

Topics:
  ~/image_raw  -> remapped to /camera/image_raw in the launch file
  ~/status     std_msgs/String JSON: {state, source, frame, frames, fps, error}
Services:
  ~/reopen     std_srvs/Trigger: close and open the camera / stream again
A camera or stream that is missing or stops is retried every few seconds.
"""
import json
import os
import re
import socket
import threading
import time
from collections import deque
from urllib.parse import urlsplit

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .image_utils import cv2_to_imgmsg


def parse_stream_cameras(text: str):
    """Turn 'name=url; name=url' into [(name, url)], keeping the order.

    Only the first '=' splits an entry, so a url may contain its own.
    Raises ValueError naming the entry if one has no name or no url.
    """
    streams = []
    for entry in text.split(';'):
        if not entry.strip():
            continue
        name, _, url = (part.strip() for part in entry.partition('='))
        if not name or not url:
            raise ValueError(f'"{entry.strip()}": want name=url')
        streams.append((name, url))
    return streams


def stream_is_up(url: str, timeout: float = 0.3) -> bool:
    """True if something is listening at the url's host and port.

    Only opens a connection and closes it again, so it is quick and does not
    take a video client slot on the server.
    """
    try:
        parts = urlsplit(url)
        port = parts.port or (443 if parts.scheme == 'https' else 80)
        with socket.create_connection((parts.hostname, port), timeout=timeout):
            return True
    except (OSError, ValueError, TypeError):
        return False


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


class LatestFrameReader:
    """Reads a live camera / stream as fast as it delivers, in a thread, and
    keeps only the newest frame.

    Reading one frame per publish tick from a ~30 fps stream lets unread
    frames pile up in OpenCV's / the network's buffer (CAP_PROP_BUFFERSIZE
    is ignored for http streams), so every picture is older than the last.
    Draining continuously keeps the published picture live.
    """

    def __init__(self, cap):
        self.cap = cap
        self.lock = threading.Lock()
        self.frame = None
        self.seq = 0
        self.failed = False
        self._stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        fails = 0
        while not self._stop.is_set():
            ok, frame = self.cap.read()
            if not ok or frame is None:
                fails += 1
                if fails > 30:              # ~ a second or more of nothing
                    self.failed = True
                    return
                time.sleep(0.03)
                continue
            fails = 0
            with self.lock:
                self.frame = frame
                self.seq += 1

    def latest(self):
        """(frame, seq) of the newest frame (frame None before the first)."""
        with self.lock:
            return self.frame, self.seq

    def stop(self):
        self._stop.set()
        self.thread.join(timeout=2.0)


RETRY_S = 3.0     # seconds between attempts to open a missing camera / stream


class VideoSourceNode(Node):
    def __init__(self):
        super().__init__('video_source')
        self.declare_parameter('source', '')
        self.declare_parameter('loop', True)
        self.declare_parameter('paused', False)
        self.declare_parameter('fps', 0.0)
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 720)
        self.declare_parameter('frame_id', 'camera')
        self.declare_parameter('max_width', 1280)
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
        self.reader = None          # LatestFrameReader for live cameras / streams
        self.last_seq = 0
        self.timer = None
        self.period = 1.0 / 30.0
        # a camera / stream that is not there (yet), or that stopped: try
        # again every RETRY_S (the Windows streams start with the launch)
        self.retry_at = 0.0
        self.logged_error = ''

        self.add_on_set_parameters_callback(self._on_params)
        # ~/reopen: close and open the camera / stream again (after it was
        # unplugged; control panel Detector tab -> Restart cameras)
        self.create_service(Trigger, '~/reopen', self._on_reopen)
        self._set_timer(1.0 / 30.0)
        self.create_timer(0.5, self._publish_status)
        self.get_logger().info('video_source ready')

    # -------------------------------------------------------------- #
    def _on_params(self, params):
        for p in params:
            if p.name in ('source', 'width', 'height', 'fps'):
                # reopen from the timer, never block inside this callback
                self.reopen_needed = True
            if p.name == 'source' and p.value and \
                    not str(p.value).startswith('camera:') and \
                    not os.path.isfile(str(p.value)):
                return SetParametersResult(
                    successful=False,
                    reason=f'file not found: {p.value}')
        return SetParametersResult(successful=True)

    def _on_reopen(self, _req, res):
        # from the timer, never block in this callback
        self.reopen_needed = True
        self.logged_error = ''          # report a failure again
        res.success = True
        res.message = f"reopening {self.get_parameter('source').value}"
        return res

    def _set_timer(self, period):
        if self.timer is not None and abs(period - self.period) < 1e-6:
            return
        if self.timer is not None:
            self.destroy_timer(self.timer)
        self.period = period
        self.timer = self.create_timer(period, self._tick)

    def _close(self):
        if self.reader is not None:
            self.reader.stop()
            self.reader = None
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
        url = source[len('camera:'):] if source.startswith('camera:') else ''
        try:
            if url.startswith(('http://', 'https://')) and not stream_is_up(url):
                # quick check: opening a dead URL can block for many seconds
                raise RuntimeError(f'stream not up (yet): {url}')
            self.cap, self.is_camera = open_capture(source)
        except RuntimeError as e:
            self.error = str(e)
            self.retry_at = time.monotonic() + RETRY_S
            self._set_timer(0.5)
            if self.error != self.logged_error:     # once, not every retry
                self.get_logger().error(
                    f'{self.error} (trying again every {RETRY_S:.0f} s)')
                self.logged_error = self.error
            return
        self.logged_error = ''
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
            # always hand out the newest frame, never a queued old one
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.get_logger().info(
                'camera delivering %dx%d' % (
                    self.cap.get(cv2.CAP_PROP_FRAME_WIDTH),
                    self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        self.frame_count = 0 if self.is_camera else \
            int(self.cap.get(cv2.CAP_PROP_FRAME_COUNT))
        if self.is_camera:
            self.reader = LatestFrameReader(self.cap)
            self.last_seq = 0
        fps = float(self.get_parameter('fps').value)
        if fps <= 0:
            native = self.cap.get(cv2.CAP_PROP_FPS)
            fps = native if (not self.is_camera and 1 <= native <= 240) \
                else 30.0
        self._set_timer(1.0 / fps)
        self.get_logger().info(f'opened {source} @ {fps:.1f} fps')

    # -------------------------------------------------------------- #
    def _tick(self):
        source = str(self.get_parameter('source').value)
        if self.reopen_needed or (
                self.cap is None and self.error and source.startswith('camera:')
                and time.monotonic() >= self.retry_at):
            self._reopen()
        if self.cap is None:
            return
        frame = None
        if self.get_parameter('paused').value and self.last_frame is not None:
            frame = self.last_frame
        elif self.reader is not None:
            # live camera / stream: the newest frame the reader thread has
            if self.reader.failed:
                self.error = 'camera read failed'
                self.get_logger().error('camera read failed (trying again)')
                self._close()
                self.retry_at = time.monotonic() + RETRY_S
                return
            frame, seq = self.reader.latest()
            if frame is None or seq == self.last_seq:
                return                      # nothing new since the last tick
            self.last_seq = seq
            frame = self._shrink(frame)
            self.frame_idx += 1
            self.last_frame = frame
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
            frame = self._shrink(frame)
            self.last_frame = frame
        self._pub_times.append(time.monotonic())
        self.pub.publish(cv2_to_imgmsg(
            frame, self.get_clock().now().to_msg(),
            self.get_parameter('frame_id').value))

    def _shrink(self, frame):
        max_w = int(self.get_parameter('max_width').value)
        if max_w > 0 and frame.shape[1] > max_w:
            # big frames (e.g. 1080p phone video) are slow to pass
            # between ROS nodes; shrink them once here
            scale = max_w / frame.shape[1]
            frame = cv2.resize(frame, None, fx=scale, fy=scale,
                               interpolation=cv2.INTER_AREA)
        return frame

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
