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
"""
import argparse
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2


class Camera:
    """Reads frames in the background and keeps the latest one as a JPEG."""

    def __init__(self, index, width, height, quality):
        self.cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)   # DirectShow: fast on Windows
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if not self.cap.isOpened():
            raise SystemExit(f'cannot open camera {index} (in use by another app?)')
        self.quality = quality
        self.jpeg = None
        self.lock = threading.Condition()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if ok:
                with self.lock:
                    self.jpeg = buf.tobytes()
                    self.lock.notify_all()

    def next_jpeg(self, timeout=2.0):
        with self.lock:
            self.lock.wait(timeout)
            return self.jpeg


def make_handler(camera):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path.startswith('/snapshot'):
                jpeg = camera.next_jpeg()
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
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                         + f'Content-Length: {len(jpeg)}\r\n\r\n'.encode()
                                         + jpeg + b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass                     # viewer disconnected
            else:
                self.send_error(404, 'use /video or /snapshot')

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
    args = ap.parse_args()

    index = camera_index(args.camera)
    camera = Camera(index, args.width, args.height, args.quality)
    w = int(camera.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(camera.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f'camera "{args.camera}" (Windows camera {index}) delivering {w}x{h}')
    print(f'stream:   http://localhost:{args.port}/video')
    print(f'snapshot: http://localhost:{args.port}/snapshot   (Ctrl+C to stop)')
    ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(camera)).serve_forever()


if __name__ == '__main__':
    main()
