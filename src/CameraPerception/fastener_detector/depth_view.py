"""What the wrist RealSense D435's depth sees, as a picture for the C2
control panel (Depth tab). No ROS imports here, so it can be tested alone.

render_depth_view() colours the aligned depth image and draws on it:

* every part the detector found (its box, scaled from the colour picture
  to the depth image), coloured by type,
* for each washer / hex bolt (nut) its measured thickness above the tray
  (thickness.py) or why it could not be measured,
* the part the task manager chose to pick (/task_manager/target) or, with
  no pick under way, the one it would pick next (/task_manager/next_pick:
  nearest the robot - the task manager's rule, not the detector's own
  target). It is the detector piece closest to the task manager's tray
  position: a thick outline, a PICK / NEXT tag and a banner with its type
  and thickness.

Two colourings:

* 'height' (default): height above the tray. One plane is fitted to the
  whole depth image (most of it is tray; parts, the rack and the arm are
  outliers) and each pixel is coloured by its distance from it, 0 ..
  max_mm. A 2 mm washer and a 6 mm nut get clearly different colours,
  which a plain distance colouring cannot show at 0.37 m.
* 'distance': distance from the camera, near = red, far = blue.

Pixels with no depth (shiny metal, too close) are black.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .thickness import DepthFrame, ThicknessParams, _fit_plane, _points

HIGHLIGHT = (255, 0, 255)            # BGR: the part chosen to pick
NO_DEPTH = (0, 0, 0)
SHORT = {'hex_screw': 'screw', 'hex_bolt': 'nut', 'washer': 'washer'}
CHECKED = ('washer', 'hex_bolt')     # the types thickness.py measures


@dataclass
class ViewParams:
    mode: str = 'height'             # height | distance
    max_mm: float = 12.0             # height colouring: this high = red
    width: int = 640                 # output picture width (0 = depth size)


@dataclass
class ViewPart:
    """One part to draw, in the detector's colour picture pixels."""
    label: str
    bbox: Tuple[float, float, float, float]       # x, y, w, h
    thickness_mm: Optional[float] = None
    note: str = ''                                # thickness check note
    local_mm: Optional[Tuple[float, float]] = None  # tray position


def _colormap():
    return getattr(cv2, 'COLORMAP_TURBO', cv2.COLORMAP_JET)


def _smooth(norm: np.ndarray) -> np.ndarray:
    """0..1 -> uint8, median filtered (the D435's ~1 mm pixel noise is
    about a tenth of the colour range)."""
    return cv2.medianBlur((norm * 255).astype(np.uint8), 5)


def height_map(frame: DepthFrame, stride: int = 8,
               p: Optional[ThicknessParams] = None
               ) -> Tuple[Optional[np.ndarray], str]:
    """Height (mm) of every pixel above the plane fitted to the whole
    depth image (NaN = no depth), or (None, why) if no plane fits."""
    p = p or ThicknessParams()
    H, W = frame.depth.shape[:2]
    vv, uu = np.mgrid[0:H:stride, 0:W:stride]
    pts = _points(frame, uu.ravel(), vv.ravel(), p)
    if len(pts) < 50:
        return None, f'too little depth ({len(pts)} points)'
    n, d, rms = _fit_plane(pts)
    if d > 0:                         # normal towards the camera
        n, d = -n, -d
    z = frame.depth.astype(np.float32) * float(frame.depth_scale)
    valid = (z >= p.min_depth_m) & (z <= p.max_depth_m)
    fx, fy, cx, cy = frame.fx, frame.fy, frame.cx, frame.cy
    if fx <= 0 or fy <= 0:
        fx = fy = W / (2.0 * math.tan(math.radians(69.0) / 2.0))
        cx, cy = W / 2.0, H / 2.0
    u = (np.arange(W, dtype=np.float32) - cx) / fx
    v = (np.arange(H, dtype=np.float32) - cy) / fy
    h = (z * (u[None, :] * n[0] + v[:, None] * n[1] + n[2]) - d) * 1000.0
    h[~valid] = np.nan
    return h, f'tray plane RMS {rms * 1000:.1f} mm'


def colour_depth(frame: DepthFrame, vp: ViewParams,
                 p: Optional[ThicknessParams] = None
                 ) -> Tuple[np.ndarray, str, str]:
    """BGR picture of the depth, the colouring used and a note."""
    p = p or ThicknessParams()
    mode = vp.mode if vp.mode in ('height', 'distance') else 'height'
    if mode == 'height':
        h, note = height_map(frame, p=p)
        if h is not None:
            top = max(1.0, float(vp.max_mm))
            norm = np.clip(np.nan_to_num(h, nan=0.0), 0.0, top) / top
            img = cv2.applyColorMap(_smooth(norm), _colormap())
            img[np.isnan(h)] = NO_DEPTH
            return img, 'height', note
        mode = 'distance'
        fallback = f'no tray plane ({note}) - showing distance'
    else:
        fallback = ''
    z = frame.depth.astype(np.float32) * float(frame.depth_scale)
    valid = (z >= p.min_depth_m) & (z <= p.max_depth_m)
    if not valid.any():
        img = np.zeros(frame.depth.shape[:2] + (3,), np.uint8)
        return img, 'distance', 'no valid depth pixels'
    lo, hi = np.percentile(z[valid], [2, 98])
    hi = max(hi, lo + 0.01)
    norm = 1.0 - np.clip((z - lo) / (hi - lo), 0.0, 1.0)   # near = red
    img = cv2.applyColorMap(_smooth(norm), _colormap())
    img[~valid] = NO_DEPTH
    return img, 'distance', fallback or \
        f'{lo * 1000:.0f} (red) .. {hi * 1000:.0f} mm (blue) from the camera'


def match_target(parts: Sequence[ViewPart],
                 target_mm: Optional[Tuple[float, float]]) -> Optional[int]:
    """Index of the part closest to the task manager's tray position (mm),
    or None (no position, or no part with a tray position)."""
    if target_mm is None:
        return None
    best, best_d = None, math.inf
    for i, part in enumerate(parts):
        if part.local_mm is None:
            continue
        dist = math.hypot(part.local_mm[0] - target_mm[0],
                          part.local_mm[1] - target_mm[1])
        if dist < best_d:
            best, best_d = i, dist
    return best


def _text(img, text, org, col=(255, 255, 255), scale=0.5, th=1):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0),
                th + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, col, th,
                cv2.LINE_AA)


def thickness_text(part: ViewPart) -> str:
    if part.label not in CHECKED:
        return 'not measured (screw)'
    if part.thickness_mm is not None:
        return f'{part.thickness_mm:.1f} mm thick'
    return 'thickness: no depth'


def _legend(img, vp: ViewParams, mode: str):
    """Colour bar, bottom right."""
    H, W = img.shape[:2]
    bw, bh = min(160, W // 3), 10
    x0, y0 = W - bw - 10, H - bh - 22
    bar = np.linspace(0, 255, bw).astype(np.uint8)[None, :].repeat(bh, 0)
    img[y0:y0 + bh, x0:x0 + bw] = cv2.applyColorMap(bar, _colormap())
    cv2.rectangle(img, (x0 - 1, y0 - 1), (x0 + bw, y0 + bh), (255, 255, 255))
    if mode == 'height':
        lo, hi = '0', f'{vp.max_mm:g} mm'
        title = 'height above tray'
    else:
        lo, hi = 'far', 'near'
        title = 'distance'
    _text(img, lo, (x0, y0 + bh + 14), scale=0.4)
    (tw, _), _ = cv2.getTextSize(hi, cv2.FONT_HERSHEY_SIMPLEX, 0.4, 1)
    _text(img, hi, (x0 + bw - tw, y0 + bh + 14), scale=0.4)
    _text(img, title, (x0, y0 - 5), scale=0.4)


def placeholder(reason: str, size=(640, 360),
                target: Optional[dict] = None) -> np.ndarray:
    """A grey picture saying why there is no depth (and the chosen part)."""
    W, H = size
    img = np.full((H, W, 3), 48, np.uint8)

    def plain(text, org, scale, th):
        cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale,
                    (210, 210, 210), th, cv2.LINE_AA)
    plain('No depth picture', (16, 75), 0.8, 2)
    y = 110
    for line in _wrap(reason, 60):
        plain(line, (16, y), 0.5, 1)
        y += 24
    if target:
        _banner(img, target, None, False)
    return img


def _wrap(text: str, n: int) -> List[str]:
    out, line = [], ''
    for word in str(text).split():
        if line and len(line) + 1 + len(word) > n:
            out.append(line)
            line = word
        else:
            line = f'{line} {word}'.strip()
    return out + ([line] if line else [])


def _banner(img, target: dict, part: Optional[ViewPart], in_view: bool):
    """Top banner: the part the task manager chose."""
    label = str(target.get('label', '?'))
    thick = part.thickness_mm if part is not None else None
    if thick is None:
        thick = target.get('thickness_mm')
    probe = ViewPart(label, (0, 0, 0, 0), thick)
    head = 'NEXT (nearest the robot)' if target.get('kind') == 'next' \
        else 'PICK'
    line = f'{head}: {SHORT.get(label, label)} - {thickness_text(probe)}'
    if not in_view:
        line += '  (not in this picture)'
    W = img.shape[1]
    cv2.rectangle(img, (0, 0), (W, 30), (40, 0, 40), -1)
    _text(img, line, (8, 21), HIGHLIGHT if in_view else (200, 200, 200),
          0.6, 2)


def render_depth_view(frame: DepthFrame, parts: Sequence[ViewPart],
                      image_size: Sequence[int],
                      target: Optional[dict] = None,
                      vp: Optional[ViewParams] = None,
                      colours: Optional[Dict[str, Tuple[int, int, int]]] = None,
                      p: Optional[ThicknessParams] = None
                      ) -> Tuple[np.ndarray, dict]:
    """The depth picture with the parts drawn on it.

    parts: in the colour picture the detector used (size image_size = w, h).
    target: the task manager's choice ({'label', 'local_mm': [x, y], ...})
    or None. Returns (BGR picture, info) - info: 'mode', 'note',
    'target_index' (index into parts or None), 'target' (that part's
    label / thickness)."""
    vp = vp or ViewParams()
    colours = colours or {}
    img, mode, note = colour_depth(frame, vp, p)
    Wd, Hd = frame.size
    out_w = int(vp.width) if vp.width and vp.width > 0 else Wd
    s_out = out_w / float(Wd)
    if abs(s_out - 1.0) > 1e-3:
        img = cv2.resize(img, (out_w, int(round(Hd * s_out))),
                         interpolation=cv2.INTER_AREA if s_out < 1
                         else cv2.INTER_NEAREST)
    iw, ih = (float(v) for v in image_size)
    sx, sy = Wd / iw * s_out, Hd / ih * s_out

    tmm = None
    if target and target.get('local_mm') is not None:
        tmm = tuple(float(v) for v in target['local_mm'])
    ti = match_target(parts, tmm)
    tag = 'NEXT' if target and target.get('kind') == 'next' else 'PICK'

    def box(part):
        x, y, w, h = part.bbox
        return (int(round(x * sx)), int(round(y * sy)),
                int(round((x + w) * sx)), int(round((y + h) * sy)))

    for i, part in enumerate(parts):
        if i == ti:
            continue
        x0, y0, x1, y1 = box(part)
        col = tuple(int(c) for c in colours.get(part.label, (255, 255, 255)))
        cv2.rectangle(img, (x0, y0), (x1, y1), col, 2)
        txt = SHORT.get(part.label, part.label)
        if part.label in CHECKED:
            txt += (f' {part.thickness_mm:.1f}mm'
                    if part.thickness_mm is not None else ' ?mm')
        _text(img, txt, (x0, max(12, y0 - 4)), col, 0.45)
    chosen = None
    if ti is not None:
        part = parts[ti]
        chosen = part
        x0, y0, x1, y1 = box(part)
        pad = 6
        cv2.rectangle(img, (x0 - pad, y0 - pad), (x1 + pad, y1 + pad),
                      (0, 0, 0), 7)
        cv2.rectangle(img, (x0 - pad, y0 - pad), (x1 + pad, y1 + pad),
                      HIGHLIGHT, 3)
        cx, cy = (x0 + x1) // 2, (y0 + y1) // 2
        cv2.drawMarker(img, (cx, cy), HIGHLIGHT, cv2.MARKER_CROSS, 24, 2)
        txt = f'{tag} {SHORT.get(part.label, part.label)}'
        if part.label in CHECKED:
            txt += (f' {part.thickness_mm:.1f} mm'
                    if part.thickness_mm is not None else ' (no depth)')
        _text(img, txt, (x0 - pad, min(img.shape[0] - 6, y1 + pad + 18)),
              HIGHLIGHT, 0.6, 2)
    if target:
        _banner(img, target, chosen, chosen is not None)
    _legend(img, vp, mode)
    _text(img, note, (8, img.shape[0] - 8), (220, 220, 220), 0.4)
    info = {'mode': mode, 'note': note, 'target_index': ti,
            'target': None if chosen is None else
            {'label': chosen.label, 'thickness_mm': chosen.thickness_mm,
             'note': chosen.note}}
    return img, info
