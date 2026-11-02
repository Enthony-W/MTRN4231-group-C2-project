"""Streams a webcam over HTTP as MJPEG, like the DroidCam app does.

For WSL: webcams often deliver no frames over usbipd passthrough, but Windows
reads them fine. Run this with Windows Python (not in WSL), then use the
stream in WSL exactly like DroidCam:

  Windows:  pip install opencv-python
            python webcam_http_server.py --camera 0
  WSL:      ros2 launch fastener_detector overhead_camera.launch.py \
                source:=camera:http://localhost:8081/video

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


def main():
    ap = argparse.ArgumentParser(description='Stream a webcam over HTTP (MJPEG).')
    ap.add_argument('--camera', type=int, default=0, help='Windows camera index')
    ap.add_argument('--width', type=int, default=1280)
    ap.add_argument('--height', type=int, default=720)
    ap.add_argument('--quality', type=int, default=90, help='JPEG quality 1-100')
    ap.add_argument('--port', type=int, default=8081)
    args = ap.parse_args()

    camera = Camera(args.camera, args.width, args.height, args.quality)
    w = int(camera.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(camera.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f'camera {args.camera} delivering {w}x{h}')
    print(f'stream:   http://localhost:{args.port}/video')
    print(f'snapshot: http://localhost:{args.port}/snapshot   (Ctrl+C to stop)')
    ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(camera)).serve_forever()


if __name__ == '__main__':
    main()
