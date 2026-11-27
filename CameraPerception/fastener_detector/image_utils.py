"""sensor_msgs/Image <-> OpenCV conversion without cv_bridge.

cv_bridge works too, but on many systems it is built against a different
NumPy than pip-installed packages (e.g. ultralytics) pull in, which breaks
at import time. These helpers avoid that dependency entirely.
"""
import numpy as np
from sensor_msgs.msg import CompressedImage, Image

_CHANNELS = {'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4, 'mono8': 1,
             '8UC1': 1, '8UC3': 3}


def cv2_to_imgmsg(frame: np.ndarray, stamp=None, frame_id: str = '') -> Image:
    msg = Image()
    if stamp is not None:
        msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    frame = np.ascontiguousarray(frame)
    msg.height, msg.width = frame.shape[:2]
    if frame.ndim == 2:
        msg.encoding = 'mono8'
        msg.step = msg.width
    else:
        msg.encoding = 'bgr8' if frame.shape[2] == 3 else 'bgra8'
        msg.step = msg.width * frame.shape[2]
    msg.is_bigendian = 0
    msg.data = frame.tobytes()
    return msg


def imgmsg_to_bgr(msg: Image) -> np.ndarray:
    import cv2
    ch = _CHANNELS.get(msg.encoding)
    if ch is None:
        raise ValueError(f'unsupported image encoding: {msg.encoding}')
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = buf[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
    if msg.encoding == 'rgb8':
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if msg.encoding == 'rgba8':
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    if msg.encoding == 'bgra8':
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    if ch == 1:
        return cv2.cvtColor(img[:, :, 0], cv2.COLOR_GRAY2BGR)
    return img.copy()


def to_jpeg_msg(frame: np.ndarray, header, quality: int = 80) -> CompressedImage:
    import cv2
    msg = CompressedImage()
    msg.header = header
    msg.format = 'jpeg'
    ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
    msg.data = buf.tobytes() if ok else b''
    return msg


def jpeg_msg_to_bgr(msg: CompressedImage) -> np.ndarray:
    import cv2
    img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError('could not decode compressed image')
    return img
