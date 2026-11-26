"""Where the wrist RealSense D435's depth comes from (no ROS imports here).

Two ways, both giving a thickness.DepthFrame aligned to the colour picture:

* HTTP (the lab: the camera is on the Windows host): tools/
  webcam_http_server.py --realsense serves the colour stream on /video as
  before, and the latest depth aligned to it on /depth (16-bit PNG, raw
  units) with the depth scale and colour intrinsics in X-* headers.
* ROS topic (realsense2_camera driver with align_depth.enable:=true):
  aligned_depth_to_color/image_raw (16UC1, mm) + its camera_info.
  depth_from_imgmsg() turns that message into a DepthFrame.
"""
from __future__ import annotations

import json
import time
import urllib.request
from typing import Optional

import cv2
import numpy as np

from .thickness import DepthFrame


class HttpDepthClient:
    """Fetches /depth from webcam_http_server.py --realsense, on demand,
    reusing the last one for `reuse_s` seconds."""

    def __init__(self, base_url: str, timeout_s: float = 1.0,
                 reuse_s: float = 0.2):
        base = base_url.rstrip('/')
        for tail in ('/video', '/snapshot', '/depth'):
            if base.endswith(tail):
                base = base[:-len(tail)]
        self.url = base + '/depth'
        self.timeout_s = timeout_s
        self.reuse_s = reuse_s
        self._last: Optional[DepthFrame] = None
        self._last_t = -1e9
        self.error = ''
        # the stream's depth smoothing, from its X-Filters header (None =
        # an older server without /filters)
        self.filters: Optional[dict] = None
        self.base = base

    def fetch(self) -> Optional[DepthFrame]:
        now = time.monotonic()
        if self._last is not None and now - self._last_t < self.reuse_s:
            return self._last
        try:
            with urllib.request.urlopen(self.url,
                                        timeout=self.timeout_s) as r:
                body = r.read()
                hdr = r.headers
        except OSError as e:
            self.error = f'{self.url}: {e}'
            return None
        depth = cv2.imdecode(np.frombuffer(body, np.uint8),
                             cv2.IMREAD_UNCHANGED)
        if depth is None or depth.dtype != np.uint16 or depth.ndim != 2:
            self.error = f'{self.url}: not a 16-bit depth PNG'
            return None

        def f(name, default=0.0):
            try:
                return float(hdr.get(name, default))
            except (TypeError, ValueError):
                return default
        try:
            self.filters = json.loads(hdr.get('X-Filters')) \
                if hdr.get('X-Filters') else None
        except ValueError:
            self.filters = None
        self._last = DepthFrame(depth, f('X-Depth-Scale', 0.001),
                                f('X-Fx'), f('X-Fy'), f('X-Cx'), f('X-Cy'),
                                time.time())
        self._last_t = now
        self.error = ''
        return self._last


def set_stream_filters(client: 'HttpDepthClient', wanted: dict,
                       timeout_s: float = 1.0) -> Optional[dict]:
    """Ask the stream to use these depth filters (spatial, delta, magnitude,
    temporal; webcam_http_server.py /filters). Returns what it now uses, or
    None if it could not be reached / does not know /filters."""
    from urllib.parse import urlencode
    q = urlencode({k: (int(v) if isinstance(v, bool) else v)
                   for k, v in wanted.items()})
    try:
        with urllib.request.urlopen(f'{client.base}/filters?{q}',
                                    timeout=timeout_s) as r:
            now = json.loads(r.read().decode())
    except (OSError, ValueError):
        return None
    client.filters = now
    client._last = None                # the next depth comes with them
    return now


def depth_from_imgmsg(msg, info=None, depth_scale: float = 0.001,
                      stamp: float = 0.0) -> DepthFrame:
    """sensor_msgs/Image (16UC1 or 32FC1) [+ CameraInfo] -> DepthFrame.
    16UC1 is raw units (realsense2_camera: mm, depth_scale 0.001); 32FC1
    is metres."""
    h, w = int(msg.height), int(msg.width)
    enc = str(msg.encoding).lower()
    if enc in ('16uc1', 'mono16'):
        dt, scale = np.dtype(np.uint16), depth_scale
    elif enc == '32fc1':
        dt, scale = np.dtype(np.float32), 1.0
    else:
        raise ValueError(f'depth encoding {msg.encoding} (want 16UC1/32FC1)')
    if getattr(msg, 'is_bigendian', False):
        dt = dt.newbyteorder('>')
    row = int(msg.step) // dt.itemsize
    depth = np.frombuffer(bytes(msg.data), dt).reshape(h, row)[:, :w]
    depth = np.nan_to_num(depth.astype(dt.newbyteorder('=')))
    fx = fy = cx = cy = 0.0
    if info is not None and len(info.k) >= 6 and info.k[0] > 0:
        fx, cx, fy, cy = (float(info.k[0]), float(info.k[2]),
                          float(info.k[4]), float(info.k[5]))
        # camera_info may be for another size than this image
        if int(info.width) and int(info.width) != w:
            s = w / float(info.width)
            fx, cx, fy, cy = fx * s, cx * s, fy * s, cy * s
    return DepthFrame(depth, scale, fx, fy, cx, cy, stamp)
