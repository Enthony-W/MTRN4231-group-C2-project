"""Streams a webcam over HTTP as MJPEG, like the DroidCam app does.

For WSL: webcams often deliver no frames over usbipd passthrough, but Windows
reads them fine. Run this with Windows Python (not in WSL), then use the
stream in WSL exactly like DroidCam:

  Windows:  pip install opencv-python pygrabber
            python webcam_http_server.py --camera LifeCam
  WSL:      ros2 launch fastener_detector overhead_camera.launch.py \
                source:=camera:http://localhost:8081/video

--camera takes part of the camera's name, or its number. Use the name: Windows
renumbers cameras when any camera is plugged in or out.

  http://localhost:8081/video     live MJPEG stream (also opens in a browser)
  http://localhost:8081/snapshot  one JPEG of the latest frame

Close other apps using the camera first, and detach it from WSL
(usbipd detach --busid <id>) so Windows can open it.

Intel RealSense (the wrist D435): add --realsense to also serve its depth,
for the washer / hex bolt thickness check (fastener_localiser):

  Windows:  pip install opencv-python pyrealsense2
            python webcam_http_server.py --realsense --port 8082

  http://localhost:8082/video       colour stream, as before
  http://localhost:8082/depth       latest depth, aligned to the colour
                                    picture: 16-bit PNG, raw units; headers
                                    X-Depth-Scale (m per unit) and X-Fx,
                                    X-Fy, X-Cx, X-Cy (colour intrinsics)
  http://localhost:8082/intrinsics  the same numbers as JSON
  http://localhost:8082/filters     depth smoothing now (JSON); change it with
                                    /filters?spatial=0&delta=2&magnitude=1&temporal=1
                                    (the fastener detector does this from its
                                    depth_* parameters - control panel Depth tab)

Colour and depth come from the same frameset, the depth is aligned to the
colour camera (rs.align) and smoothed: a temporal filter (averages over
frames; the parts don't move while the arm waits above the tray) and,
optionally, a spatial filter. The spatial filter smooths away every depth
step smaller than its smooth delta - the RealSense default, 20 mm, flattens
washers and nuts into the tray - so it starts OFF here (--spatial on, and
--smooth-delta in mm, to use it; or change it live on /filters). Depth runs at
848x480, where the D435 sees from ~0.2 m (at 1280x720 only from ~0.28 m).
"""
import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np


REOPEN_S = 2.0      # no frames for this long (camera unplugged): open it again


class Camera:
    """Reads frames in the background and keeps the latest one as a JPEG.

    If the camera stops delivering (unplugged, Windows lost it) it is closed
    and opened again by name every REOPEN_S until it is back, so plugging it
    back in brings the stream back without restarting this server."""

    def __init__(self, wanted, width, height, quality):
        self.wanted = wanted            # name part or number, as --camera
        self.width, self.height = width, height
        self.cap = None
        self.index = None
        self._open()                    # stops the server if it can't at start
        self.quality = quality
        self.jpeg = None
        self.lock = threading.Condition()
        threading.Thread(target=self._loop, daemon=True).start()

    def _open(self):
        # by name again: Windows renumbers cameras when one is plugged in/out
        index = camera_index(self.wanted)
        cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)   # DirectShow: fast on Windows
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        if not cap.isOpened():
            raise SystemExit(f'cannot open camera {index} (in use by another app?)')
        self.cap, self.index = cap, index

    def _reopen(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        try:
            self._open()
            print(f'camera "{self.wanted}" back (Windows camera {self.index})', flush=True)
        except SystemExit as e:
            print(f'camera "{self.wanted}" not back yet: {e}', flush=True)

    def _loop(self):
        lost_since = None
        while True:
            ok, frame = self.cap.read() if self.cap is not None else (False, None)
            if not ok:
                now = time.monotonic()
                if lost_since is None:
                    lost_since = now
                    print(f'camera "{self.wanted}" stopped delivering frames', flush=True)
                elif now - lost_since > REOPEN_S:
                    self._reopen()
                    lost_since = time.monotonic()
                time.sleep(0.05)
                continue
            lost_since = None
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if ok:
                with self.lock:
                    self.jpeg = buf.tobytes()
                    self.lock.notify_all()

    def next_jpeg(self, timeout=2.0):
        """The next new frame, or None if none came within timeout (an old
        frame is never sent again, so viewers see the camera stop)."""
        with self.lock:
            return self.jpeg if self.lock.wait(timeout) else None


class RealSenseCamera:
    """Colour (as JPEG, like Camera) + depth aligned to it, from an Intel
    RealSense through pyrealsense2."""

    def __init__(self, width, height, quality, depth_width=848,
                 depth_height=480, fps=30, serial='', spatial=False,
                 smooth_delta=2, magnitude=1, temporal=True):
        try:
            import pyrealsense2 as rs
        except ImportError:
            raise SystemExit('--realsense needs pyrealsense2: '
                             'pip install pyrealsense2')
        self.rs = rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        if serial:
            cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        cfg.enable_stream(rs.stream.depth, depth_width, depth_height,
                          rs.format.z16, fps)
        self.cfg = cfg
        try:
            profile = self.pipe.start(cfg)
        except RuntimeError as e:
            raise SystemExit(f'cannot start the RealSense: {e} (in use by '
                             'another app, or that size/fps not supported?)')
        self.depth_scale = profile.get_device().first_depth_sensor() \
            .get_depth_scale()
        ci = profile.get_stream(rs.stream.color).as_video_stream_profile() \
            .get_intrinsics()
        self.intrinsics = {'width': ci.width, 'height': ci.height,
                           'fx': ci.fx, 'fy': ci.fy, 'cx': ci.ppx,
                           'cy': ci.ppy, 'depth_scale': self.depth_scale}
        self.align = rs.align(rs.stream.color)
        self.spatial = rs.spatial_filter()
        self.temporal = rs.temporal_filter()
        self.filters = {}
        self.set_filters(spatial=spatial, delta=smooth_delta,
                         magnitude=magnitude, temporal=temporal)
        self.quality = quality
        self.size = (ci.width, ci.height)
        self.jpeg = None
        self.depth = None              # uint16, aligned to the colour picture
        self.stamp = 0.0
        self.lock = threading.Condition()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            try:
                frames = self.align.process(self.pipe.wait_for_frames(2000))
            except RuntimeError:
                self._restart()              # no frames for 2 s (unplugged?)
                continue
            c, d = frames.get_color_frame(), frames.get_depth_frame()
            if not c or not d:
                continue
            f = self.filters
            if f['spatial']:
                d = self.spatial.process(d)
            if f['temporal']:
                d = self.temporal.process(d)
            color = np.asanyarray(c.get_data())
            depth = np.asanyarray(d.get_data()).copy()
            ok, buf = cv2.imencode('.jpg', color,
                                   [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if ok:
                with self.lock:
                    self.jpeg, self.depth = buf.tobytes(), depth
                    self.stamp = time.time()
                    self.lock.notify_all()

    def set_filters(self, **kw):
        """spatial (bool), delta (mm: steps smaller than this are smoothed),
        magnitude (spatial passes 1-5), temporal (bool). Returns the
        settings now in use."""
        rs = self.rs
        f = dict(self.filters)
        for key in ('spatial', 'temporal'):
            if key in kw:
                f[key] = str(kw[key]).lower() in ('1', 'true', 'on', 'yes')
        if 'delta' in kw:
            f['delta'] = max(1, min(50, int(float(kw['delta']))))
        if 'magnitude' in kw:
            f['magnitude'] = max(1, min(5, int(float(kw['magnitude']))))
        f.setdefault('delta', 20)
        f.setdefault('magnitude', 2)
        # delta is in depth units: mm on the D435 (depth scale 0.001)
        units = f['delta'] * 0.001 / max(self.depth_scale, 1e-6)
        self.spatial.set_option(rs.option.filter_smooth_delta,
                                float(max(1, min(50, round(units)))))
        self.spatial.set_option(rs.option.filter_magnitude,
                                float(f['magnitude']))
        if f != self.filters:
            print('depth filters: ' + json.dumps(f), flush=True)
        self.filters = f
        return f

    def _restart(self):
        """Stop and start the pipeline again (the camera was unplugged and
        plugged back in); tried every ~2 s until it works."""
        print('RealSense stopped delivering frames: restarting it', flush=True)
        try:
            self.pipe.stop()
        except RuntimeError:
            pass
        try:
            self.pipe.start(self.cfg)
            print('RealSense back', flush=True)
        except RuntimeError as e:
            print(f'RealSense not back yet: {e}', flush=True)
            time.sleep(REOPEN_S)

    def next_jpeg(self, timeout=2.0):
        """The next new frame, or None (an old frame is never sent again)."""
        with self.lock:
            return self.jpeg if self.lock.wait(timeout) else None

    def depth_png(self):
        with self.lock:
            depth = self.depth
        if depth is None:
            return None
        ok, buf = cv2.imencode('.png', depth, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        return buf.tobytes() if ok else None


def make_handler(camera):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path.startswith('/depth') and \
                    isinstance(camera, RealSenseCamera):
                png = camera.depth_png()
                if png is None:
                    self.send_error(503, 'no depth frame yet')
                    return
                i = camera.intrinsics
                self.send_response(200)
                self.send_header('Content-Type', 'image/png')
                self.send_header('Content-Length', str(len(png)))
                self.send_header('X-Depth-Scale', repr(i['depth_scale']))
                for k in ('fx', 'fy', 'cx', 'cy'):
                    self.send_header('X-' + k.capitalize(), repr(i[k]))
                self.send_header('X-Timestamp', repr(camera.stamp))
                self.send_header('X-Filters', json.dumps(camera.filters))
                self.end_headers()
                self.wfile.write(png)
            elif self.path.startswith('/filters') and \
                    isinstance(camera, RealSenseCamera):
                from urllib.parse import parse_qsl, urlparse
                query = dict(parse_qsl(urlparse(self.path).query))
                try:
                    now = camera.set_filters(**query) if query else \
                        camera.filters
                except (ValueError, RuntimeError) as e:
                    self.send_error(400, f'bad filter setting: {e}')
                    return
                body = json.dumps(now).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path.startswith('/intrinsics') and \
                    isinstance(camera, RealSenseCamera):
                body = json.dumps(camera.intrinsics).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path.startswith('/snapshot'):
                jpeg = camera.next_jpeg()
                if jpeg is None:
                    self.send_error(503, 'camera not delivering frames')
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Content-Length', str(len(jpeg)))
                self.end_headers()
                self.wfile.write(jpeg)
            elif self.path.startswith('/video'):
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                try:
                    while True:
                        jpeg = camera.next_jpeg()
                        if jpeg is None:         # camera lost: wait for it
                            continue
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                         + f'Content-Length: {len(jpeg)}\r\n\r\n'.encode()
                                         + jpeg + b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass                     # viewer disconnected
            else:
                self.send_error(404, 'use /video, /snapshot' + (
                    ', /depth or /intrinsics'
                    if isinstance(camera, RealSenseCamera) else ''))

        def log_message(self, *args):        # keep the console quiet
            pass

    return Handler


def camera_index(wanted):
    """The number OpenCV opens a camera by, from its number or part of its name.

    A name must match exactly one camera: otherwise this stops and lists the
    connected ones, rather than streaming the wrong camera.
    """
    if wanted.isdigit():
        return int(wanted)
    try:
        from pygrabber.dshow_graph import FilterGraph
    except ImportError:
        raise SystemExit('finding a camera by name needs pygrabber: pip install pygrabber')

    # In DirectShow order, the same order cv2.CAP_DSHOW numbers cameras in
    names = FilterGraph().get_input_devices()
    matches = [i for i, name in enumerate(names) if wanted.lower() in name.lower()]
    if len(matches) != 1:
        problem = 'several cameras match' if matches else 'no camera matches'
        connected = '\n'.join(f'  {i}: {name}' for i, name in enumerate(names))
        raise SystemExit(f'{problem} "{wanted}". Connected cameras:\n{connected}')
    return matches[0]


def main():
    ap = argparse.ArgumentParser(description='Stream a webcam over HTTP (MJPEG).')
    ap.add_argument('--camera', default='0',
                    help='part of the camera name (e.g. LifeCam), or its Windows number')
    ap.add_argument('--width', type=int, default=1280)
    ap.add_argument('--height', type=int, default=720)
    ap.add_argument('--quality', type=int, default=90, help='JPEG quality 1-100')
    ap.add_argument('--port', type=int, default=8081)
    ap.add_argument('--realsense', action='store_true',
                    help='Intel RealSense through pyrealsense2: colour on '
                    '/video plus aligned depth on /depth')
    ap.add_argument('--serial', default='',
                    help='--realsense: serial number, if several are plugged in')
    ap.add_argument('--depth-width', type=int, default=848)
    ap.add_argument('--depth-height', type=int, default=480)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--spatial', choices=['on', 'off'], default='off',
                    help='--realsense: spatial depth smoothing (off: it '
                    'flattens small parts)')
    ap.add_argument('--smooth-delta', type=float, default=2.0,
                    help='--realsense: spatial filter keeps depth steps '
                    'bigger than this, mm (RealSense default 20)')
    ap.add_argument('--spatial-passes', type=int, default=1)
    ap.add_argument('--temporal', choices=['on', 'off'], default='on')
    args = ap.parse_args()

    if args.realsense:
        camera = RealSenseCamera(args.width, args.height, args.quality,
                                 args.depth_width, args.depth_height,
                                 args.fps, args.serial,
                                 spatial=args.spatial == 'on',
                                 smooth_delta=args.smooth_delta,
                                 magnitude=args.spatial_passes,
                                 temporal=args.temporal == 'on')
        w, h = camera.size
        print(f'RealSense delivering {w}x{h} colour, '
              f'{args.depth_width}x{args.depth_height} depth aligned to it '
              f'(depth scale {camera.depth_scale:g} m)')
        print(f'depth:    http://localhost:{args.port}/depth')
    else:
        camera = Camera(args.camera, args.width, args.height, args.quality)
        w = int(camera.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(camera.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        print(f'camera "{args.camera}" (Windows camera {camera.index}) '
              f'delivering {w}x{h}')
    print(f'stream:   http://localhost:{args.port}/video')
    print(f'snapshot: http://localhost:{args.port}/snapshot   (Ctrl+C to stop)')
    ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(camera)).serve_forever()


if __name__ == '__main__':
    main()
