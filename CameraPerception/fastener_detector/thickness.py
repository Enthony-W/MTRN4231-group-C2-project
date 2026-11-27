"""How thick is a part on the tray? From the wrist RealSense D435's depth.

Used to tell washers from hex bolts: a washer is 0-3 mm thick, a hex bolt
(lying down, or a nut / bolt head seen from above) 5 mm or more. The colour
classifier can confuse the two from above (both are round-ish metal with a
middle); the height above the tray can't be confused.

How the height is measured (no ROS in here, so it can be tested alone):

1. The depth image is aligned to the colour picture (the RealSense does
   this: rs.align / aligned_depth_to_color), so the detector's bounding box
   in the colour picture is also where the part is in depth. The box is
   scaled if the detector worked on a smaller copy of the picture.
2. The tray around the part: depth pixels in a ring just outside the box.
   They are turned into 3D points with the camera intrinsics and a plane is
   fitted (least squares, then again without outliers, e.g. a neighbouring
   part or a tray marker edge in the ring). Fitting a plane, not taking one
   depth value, allows for the camera looking at the tray at an angle.
3. The part: depth pixels in the middle of the box (shrunk by
   `inner_margin`, so tray corners of the box don't count). Each point's
   height is its distance from the plane, towards the camera. The part's
   heights are first averaged over small patches (`smooth_px`), which cuts
   the ~1 mm pixel noise several times without lowering a flat top, then a
   high percentile (`height_percentile`) is taken, so the hole in a washer
   (tray seen through it) and the sloping edges don't pull it down.
4. No measurement (the colour label is kept) when:
     * too few valid depth pixels on the part, or far fewer than on the tray
       around it: shiny metal gives no depth, and the tray pixels left in
       the box would make any part look flat (a bolt read as a washer),
     * it reads flatter than `min_part_height_mm` (not seen in depth),
     * the ring of tray is not flat.

The D435 is accurate to about a millimetre per pixel at the ~0.35 m observe
distance; a part covers hundreds of pixels, and the tray plane is fitted
from hundreds more, so the height is good to a fraction of that - enough
for 3 vs 5 mm. It must be at least ~0.28 m from the tray (the D435's
shortest range at 1280x720).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np

WASHER = 'washer'
HEX_BOLT = 'hex_bolt'


@dataclass
class DepthFrame:
    """A depth image aligned to the colour picture, with what is needed to
    turn it into 3D. fx = 0: intrinsics unknown, the D435 colour camera's
    nominal 69 deg field of view is assumed."""
    depth: np.ndarray                     # H x W uint16 (or float) raw units
    depth_scale: float = 0.001            # metres per raw unit (D435: 1 mm)
    fx: float = 0.0
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0
    stamp: float = 0.0                    # seconds

    @property
    def size(self) -> Tuple[int, int]:
        return self.depth.shape[1], self.depth.shape[0]


@dataclass
class ThicknessParams:
    washer_max_mm: float = 3.0      # thicker than this is not a washer
    bolt_min_mm: float = 5.0        # at least this thick = hex bolt
    ring_gap_px: int = 4            # ring starts this far outside the box
    ring_width_px: int = 12         # ...and is this wide (depth pixels)
    inner_margin: float = 0.15      # shrink the box by this share per side
    height_percentile: float = 85.0
    min_ring_points: int = 40
    min_part_points: int = 15
    min_part_valid: float = 0.15    # share of the part's pixels with depth
    min_valid_vs_ring: float = 0.4  # ...and at least this share of the
                                    # ring's (shiny part: depth missing)
    smooth_px: int = 5              # average heights over this patch first
    min_part_height_mm: float = 0.6  # flatter: the part isn't in the depth
    max_plane_rms_mm: float = 2.5   # ring flatter than this, or no answer
    min_depth_m: float = 0.1        # ignore depth closer / further than
    max_depth_m: float = 2.0


@dataclass
class Measurement:
    height_mm: Optional[float]      # None = could not measure
    reason: str                     # why not, or 'ok'
    part_points: int = 0
    part_valid: float = 0.0
    ring_points: int = 0
    plane_rms_mm: float = 0.0

    def to_dict(self) -> dict:
        return {'height_mm': None if self.height_mm is None
                else round(self.height_mm, 2),
                'reason': self.reason, 'part_points': self.part_points,
                'part_valid': round(self.part_valid, 3),
                'ring_points': self.ring_points,
                'plane_rms_mm': round(self.plane_rms_mm, 2)}


def _points(frame: DepthFrame, us: np.ndarray, vs: np.ndarray,
            p: ThicknessParams) -> np.ndarray:
    """3D points (m, camera frame) of the valid depth pixels at us, vs."""
    z = frame.depth[vs, us].astype(np.float64) * frame.depth_scale
    ok = (z >= p.min_depth_m) & (z <= p.max_depth_m)
    us, vs, z = us[ok], vs[ok], z[ok]
    fx, fy, cx, cy = frame.fx, frame.fy, frame.cx, frame.cy
    if fx <= 0 or fy <= 0:
        # no intrinsics: the D435 colour camera's nominal 69 deg wide view
        W, H = frame.size
        fx = fy = W / (2.0 * np.tan(np.radians(69.0) / 2.0))
        cx, cy = W / 2.0, H / 2.0
    x = (us - cx) * z / fx
    y = (vs - cy) * z / fy
    return np.column_stack([x, y, z])


def _fit_plane(pts: np.ndarray) -> Tuple[np.ndarray, float, float]:
    """Plane n.x = d (|n| = 1) through pts, two passes (outliers out).
    Returns n, d and the RMS distance of the kept points."""
    def fit(q):
        c = q.mean(axis=0)
        _, _, vt = np.linalg.svd(q - c, full_matrices=False)
        n = vt[2]
        return n, float(n @ c)
    n, d = fit(pts)
    r = pts @ n - d
    mad = float(np.median(np.abs(r - np.median(r)))) * 1.4826
    keep = np.abs(r) <= max(3.0 * mad, 0.0015)
    if keep.sum() >= max(10, 0.5 * len(pts)):
        n, d = fit(pts[keep])
        r = pts[keep] @ n - d
    return n, d, float(np.sqrt(np.mean(r ** 2)))


def measure_height(frame: DepthFrame, bbox: Sequence[float],
                   image_size: Optional[Sequence[int]] = None,
                   p: Optional[ThicknessParams] = None) -> Measurement:
    """Height (mm) of the part in bbox (x, y, w, h in the colour picture the
    detector used, of size image_size = (w, h); None = same size as the
    depth image) above the tray around it."""
    p = p or ThicknessParams()
    W, H = frame.size
    sx = sy = 1.0
    if image_size:
        sx, sy = W / float(image_size[0]), H / float(image_size[1])
    x, y, w, h = (float(v) for v in bbox)
    x0, y0, x1, y1 = x * sx, y * sy, (x + w) * sx, (y + h) * sy
    if x1 - x0 < 3 or y1 - y0 < 3:
        return Measurement(None, 'part too small in the depth image')

    # ---- ring of tray around the box ----
    g, rw = p.ring_gap_px, p.ring_width_px
    ox0, oy0 = int(max(0, x0 - g - rw)), int(max(0, y0 - g - rw))
    ox1, oy1 = int(min(W, x1 + g + rw)), int(min(H, y1 + g + rw))
    vv, uu = np.mgrid[oy0:oy1, ox0:ox1]
    inside_gap = (uu >= x0 - g) & (uu < x1 + g) & (vv >= y0 - g) & \
        (vv < y1 + g)
    ring_px = int(np.count_nonzero(~inside_gap))
    ring = _points(frame, uu[~inside_gap], vv[~inside_gap], p)
    ring_valid = len(ring) / float(max(1, ring_px))
    if len(ring) < p.min_ring_points:
        return Measurement(None, f'too little tray depth around the part '
                           f'({len(ring)} points)', ring_points=len(ring))
    n, d, rms = _fit_plane(ring)
    if rms * 1000.0 > p.max_plane_rms_mm:
        return Measurement(None, f'tray around the part is not flat '
                           f'(RMS {rms * 1000:.1f} mm)', ring_points=len(ring),
                           plane_rms_mm=rms * 1000.0)
    # normal towards the camera (the camera is at the origin)
    if d > 0:
        n, d = -n, -d

    # ---- the part: middle of the box ----
    mx, my = (x1 - x0) * p.inner_margin, (y1 - y0) * p.inner_margin
    ix0, iy0 = int(max(0, np.floor(x0 + mx))), int(max(0, np.floor(y0 + my)))
    ix1, iy1 = int(min(W, np.ceil(x1 - mx))), int(min(H, np.ceil(y1 - my)))
    if ix1 <= ix0 or iy1 <= iy0:
        return Measurement(None, 'part box outside the depth image')
    vv, uu = np.mgrid[iy0:iy1, ix0:ix1]
    total = uu.size
    us, vs = uu.ravel(), vv.ravel()
    z = frame.depth[vs, us].astype(np.float64) * frame.depth_scale
    ok = (z >= p.min_depth_m) & (z <= p.max_depth_m)
    part = _points(frame, us, vs, p)
    valid = len(part) / float(max(1, total))
    m = Measurement(None, '', len(part), valid, len(ring), rms * 1000.0)
    if len(part) < p.min_part_points or valid < p.min_part_valid or \
            valid < p.min_valid_vs_ring * ring_valid:
        m.reason = (f'too little depth on the part ({len(part)} points, '
                    f'{valid:.0%} valid vs {ring_valid:.0%} around it - '
                    'shiny metal?)')
        return m
    # height map of the box (mm above the tray), averaged over patches
    hmap = np.zeros(uu.shape, np.float32)
    cnt = np.zeros(uu.shape, np.float32)
    hmap.ravel()[ok] = (part @ n - d) * 1000.0
    cnt.ravel()[ok] = 1.0
    k = max(1, int(p.smooth_px))
    if k > 1:
        hs = cv2.boxFilter(hmap, -1, (k, k), normalize=False,
                           borderType=cv2.BORDER_CONSTANT)
        cs = cv2.boxFilter(cnt, -1, (k, k), normalize=False,
                           borderType=cv2.BORDER_CONSTANT)
        good = cs >= max(3.0, 0.3 * k * k)
        heights = hs[good] / cs[good]
    else:
        heights = hmap[cnt > 0]
    if heights.size < p.min_part_points:
        m.reason = 'too little depth on the part after smoothing'
        return m
    h = float(np.percentile(heights, p.height_percentile))
    if h < p.min_part_height_mm:
        m.reason = (f'part not seen in depth (reads {h:.1f} mm, flat as the '
                    'tray)')
        return m
    m.height_mm = h
    m.reason = 'ok'
    return m


def label_from_height(height_mm: Optional[float],
                      p: Optional[ThicknessParams] = None) -> Optional[str]:
    """washer (<= washer_max_mm), hex_bolt (>= bolt_min_mm), or None (not
    measured, or in the gap between the two)."""
    p = p or ThicknessParams()
    if height_mm is None:
        return None
    if height_mm <= p.washer_max_mm:
        return WASHER
    if height_mm >= p.bolt_min_mm:
        return HEX_BOLT
    return None


def verify_label(label: str, m: Measurement,
                 p: Optional[ThicknessParams] = None) -> Tuple[str, str]:
    """The label to use for a washer / hex bolt detection, and a note.
    The depth decides when it can; otherwise the colour label stands."""
    p = p or ThicknessParams()
    if label not in (WASHER, HEX_BOLT):
        return label, 'not checked'
    by_depth = label_from_height(m.height_mm, p)
    if m.height_mm is None:
        return label, f'kept (no depth: {m.reason})'
    if by_depth is None:
        return label, (f'kept ({m.height_mm:.1f} mm is between '
                       f'{p.washer_max_mm:g} and {p.bolt_min_mm:g} mm)')
    if by_depth == label:
        return label, f'confirmed ({m.height_mm:.1f} mm)'
    return by_depth, f'CHANGED from {label} ({m.height_mm:.1f} mm thick)'


def verify_detections(detections, frame: Optional[DepthFrame],
                      image_size=None, p: Optional[ThicknessParams] = None):
    """Check every washer / hex bolt in detections_json 'detections' (dicts
    with label, bbox) against the depth. Returns (detections with the
    depth-checked label, report). Each report entry: index, colour label,
    final label, height_mm, note. With no depth frame nothing changes."""
    p = p or ThicknessParams()
    out, report = [], []
    for i, d in enumerate(detections):
        label = d.get('label')
        if label not in (WASHER, HEX_BOLT):
            out.append(d)
            continue
        if frame is None:
            m = Measurement(None, 'no depth image')
        else:
            m = measure_height(frame, d['bbox'], image_size, p)
        final, note = verify_label(label, m, p)
        report.append({'index': i, 'colour_label': label, 'label': final,
                       'height_mm': None if m.height_mm is None
                       else round(m.height_mm, 2),
                       'note': note, 'bbox': list(d['bbox'])})
        if final != label:
            d = dict(d, label=final, colour_label=label)
        d = dict(d, thickness_mm=report[-1]['height_mm'])
        out.append(d)
    return out, report
