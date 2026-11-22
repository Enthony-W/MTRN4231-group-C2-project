"""Make a smaller, fast-to-read copy of a video file.

Big phone videos (1080p / 4K, H.264 / HEVC) are slow to decode, especially
inside a virtual machine. Shrinking them once to e.g. 960 px wide with a
simple codec makes every later run much faster.

* Uses the ffmpeg command-line tool when it is installed (fast, multi-
  threaded), otherwise falls back to OpenCV (works everywhere, slower).
* Copies are cached in ~/.cache/fastener_detector/ and reused as long as the
  original file hasn't changed, so the shrink only happens once per video
  and width.
* All frames are kept, so frame numbers and "check every N frames" behave
  exactly as with the original.
"""
import hashlib
import os
import re
import shutil
import subprocess
import threading
from typing import Callable, Optional

import cv2

from . import settings

# gui.video_cache_dir in camera_perception.yaml
CACHE_DIR = os.path.expanduser(str(settings.get('gui', 'video_cache_dir')))

ProgressCb = Callable[[int, int], None]     # (frames done, total frames)


def video_size(path: str):
    cap = cv2.VideoCapture(path)
    try:
        if not cap.isOpened():
            return 0, 0, 0, 0.0
        return (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                int(cap.get(cv2.CAP_PROP_FRAME_COUNT)),
                float(cap.get(cv2.CAP_PROP_FPS)))
    finally:
        cap.release()


def needs_shrink(path: str, max_width: int) -> bool:
    w = video_size(path)[0]
    return max_width > 0 and w > max_width


def cached_path(path: str, max_width: int) -> str:
    st = os.stat(path)
    key = f'{os.path.abspath(path)}|{st.st_size}|{int(st.st_mtime)}|{max_width}'
    h = hashlib.sha1(key.encode()).hexdigest()[:12]
    base = os.path.splitext(os.path.basename(path))[0][:40]
    return os.path.join(CACHE_DIR, f'{base}_{max_width}w_{h}.mp4')


def shrink_video(path: str, max_width: int,
                 progress: Optional[ProgressCb] = None,
                 cancel: Optional[threading.Event] = None) -> str:
    """Return the path of a copy at most max_width wide (the original path
    if it's already small enough). Raises RuntimeError on failure and
    InterruptedError if cancelled."""
    if not needs_shrink(path, max_width):
        return path
    out = cached_path(path, max_width)
    if os.path.isfile(out) and os.path.getsize(out) > 0:
        return out
    os.makedirs(CACHE_DIR, exist_ok=True)
    tmp = out + '.part.mp4'
    total = video_size(path)[2]
    try:
        if shutil.which('ffmpeg'):
            _shrink_ffmpeg(path, tmp, max_width, total, progress, cancel)
        else:
            _shrink_opencv(path, tmp, max_width, total, progress, cancel)
        os.replace(tmp, out)
    finally:
        if os.path.exists(tmp):
            os.remove(tmp)
    return out


def _shrink_ffmpeg(src, dst, max_width, total, progress, cancel):
    # mpeg4 is built into every ffmpeg and very quick to decode again
    cmd = ['ffmpeg', '-y', '-hide_banner', '-loglevel', 'error',
           '-i', src, '-vf', f'scale={max_width}:-2', '-an',
           '-c:v', 'mpeg4', '-q:v', '3', '-g', '30',
           '-progress', 'pipe:1', '-nostats', dst]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, text=True)
    try:
        for line in proc.stdout:
            if cancel is not None and cancel.is_set():
                proc.kill()
                raise InterruptedError('cancelled')
            m = re.match(r'frame=(\d+)', line)
            if m and progress:
                progress(int(m.group(1)), total)
        proc.wait()
    finally:
        if proc.poll() is None:
            proc.kill()
    if proc.returncode != 0:
        err = proc.stderr.read().strip().splitlines()
        raise RuntimeError('ffmpeg failed: ' + (err[-1] if err else
                                                f'code {proc.returncode}'))


def _shrink_opencv(src, dst, max_width, total, progress, cancel):
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        raise RuntimeError(f'could not open {src}')
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    fps = fps if 1 <= fps <= 240 else \
        float(settings.get('camera', 'fallback_fps'))
    nw = max_width
    nh = int(round(h * max_width / w / 2)) * 2
    writer = cv2.VideoWriter(dst, cv2.VideoWriter_fourcc(*'mp4v'), fps,
                             (nw, nh))
    if not writer.isOpened():
        cap.release()
        raise RuntimeError('could not create the shrunk video')
    n = 0
    try:
        while True:
            if cancel is not None and cancel.is_set():
                raise InterruptedError('cancelled')
            ok, frame = cap.read()
            if not ok:
                break
            writer.write(cv2.resize(frame, (nw, nh),
                                    interpolation=cv2.INTER_AREA))
            n += 1
            if progress and n % 10 == 0:
                progress(n, total)
    finally:
        cap.release()
        writer.release()
    if n == 0:
        raise RuntimeError('no frames could be read from the video')
