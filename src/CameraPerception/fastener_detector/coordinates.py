"""Turn pixels into real coordinates (pure maths, no ROS - unit-testable).

Frames (all millimetres, angles in degrees):

  GLOBAL  robot base at (0, 0). The tray lies in the x < 0, y < 0 quadrant.
          Camera 2 gets it from reference ArUco markers taped to the table
          at measured robot positions (pixel -> table homography).

  TRAY / LOCAL
          ArUco markers on the tablet's corners: 0 bottom-left, 1 top-left,
          2 top-right, 3 bottom-right. Local (0, 0) = marker 0's CENTRE,
          x towards marker 3, y towards marker 1 (right-handed, like the
          global frame). Tray angle 0 deg = x along global +x.

  global = origin + R(angle) @ local

Camera 2: tray markers -> global positions -> tray origin + angle (and the
white area's centre). Camera 1: tray markers -> pixel-to-local mapping ->
every part in local mm -> global mm with camera 2's tray pose.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .work_area import _order_corners

PRIORITY = ('hex_screw', 'hex_bolt', 'washer')   # pick order


# ---------------------------------------------------------------------- #
# small helpers
# ---------------------------------------------------------------------- #
def wrap180(a: float) -> float:
    """-> (-180, 180]"""
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


def wrap90(a: float) -> float:
    """Direction of a line (no head/tail) -> (-90, 90]"""
    a = (a + 90.0) % 180.0 - 90.0
    return 90.0 if a == -90.0 else a


def rot(deg: float) -> np.ndarray:
    t = math.radians(deg)
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s], [s, c]])


def marker_centre(corners) -> np.ndarray:
    """Where the diagonals cross: the true centre of a square seen in
    perspective (the corners' average is slightly off)."""
    c = np.asarray(corners, np.float64).reshape(4, 2)
    p, r = c[0], c[2] - c[0]
    q, s = c[1], c[3] - c[1]
    den = r[0] * s[1] - r[1] * s[0]
    if abs(den) < 1e-9:
        return c.mean(axis=0)
    t = ((q[0] - p[0]) * s[1] - (q[1] - p[1]) * s[0]) / den
    return p + t * r


def apply_h(H: np.ndarray, pts) -> np.ndarray:
    pts = np.asarray(pts, np.float64).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(pts, H).reshape(-1, 2)


# ---------------------------------------------------------------------- #
# Camera 2: reference markers -> pixel-to-global homography
# ---------------------------------------------------------------------- #
@dataclass
class RefMarker:
    id: int
    x: float        # centre, global mm
    y: float
    yaw: float = 0.0   # deg; 0 = marker's printed top edge faces global +y


def parse_ref_markers(text: str) -> Dict[int, RefMarker]:
    """'id,x,y[,yaw]; id,x,y[,yaw]; ...'  (mm, deg)"""
    out = {}
    for chunk in (text or '').replace('\n', ';').split(';'):
        parts = [p for p in chunk.replace(':', ',').split(',') if p.strip()]
        if not parts:
            continue
        if len(parts) not in (3, 4):
            raise ValueError(f'bad reference marker "{chunk.strip()}" '
                             '(want id,x_mm,y_mm[,yaw_deg])')
        mid = int(float(parts[0]))
        vals = [float(p) for p in parts[1:]]
        out[mid] = RefMarker(mid, vals[0], vals[1],
                             vals[2] if len(vals) > 2 else 0.0)
    return out


def ref_marker_corners(ref: RefMarker, size_mm: float) -> np.ndarray:
    """Global corners in OpenCV's order (printed TL, TR, BR, BL)."""
    h = size_mm / 2.0
    local = np.array([[-h, h], [h, h], [h, -h], [-h, -h]])
    return local @ rot(ref.yaw).T + np.array([ref.x, ref.y])


def base_marker_refs(marker_id: int) -> Dict[int, RefMarker]:
    """Base-marker mode: the one marker at the robot base is global (0, 0)."""
    return {int(marker_id): RefMarker(int(marker_id), 0.0, 0.0, 0.0)}


class GlobalMapper:
    """Pixel -> global mm for camera 2, from whichever reference markers
    are visible. Uses each marker's 4 corners when the marker size is known
    (1 marker is enough), otherwise marker centres (needs 4 markers).

    image_axes_id (base-marker mode): the global axes follow camera 2's
    PICTURE instead of the marker's printed orientation. At that marker
    (which must be at global (0, 0)): up in the picture = +x, left = +y,
    so right = -y and down = -x. The marker can be stuck down any way
    round."""

    def __init__(self, refs: Dict[int, RefMarker], size_mm: float,
                 hold_checks: int = 15,
                 image_axes_id: Optional[int] = None,
                 axes_avg_checks: int = 15):
        self.refs = refs
        self.size_mm = float(size_mm)
        self.hold_checks = hold_checks
        self.image_axes_id = image_axes_id
        self.axes_avg_checks = axes_avg_checks
        self._axes_angles: List[float] = []   # recent image-up directions
        self.base_side_px: Optional[float] = None
        # the whole global frame hangs off this one marker: below this many
        # pixels wide its angle is ~1 deg off -> cm errors 300+ mm away
        self.min_base_px = 80.0
        self.H: Optional[np.ndarray] = None
        self.used_ids: List[int] = []
        self.error_mm: Optional[float] = None
        self._missed = 0
        self.status = 'no reference markers seen'

    def _align_to_image(self, H: np.ndarray, markers) -> np.ndarray:
        """Rotate the global frame about (0, 0) so that 'up in the picture'
        at the image_axes_id marker points along global +x."""
        m = next((m for m in markers
                  if int(m.id) == self.image_axes_id), None)
        if m is None:
            return H
        c = np.asarray(m.corners, np.float64).reshape(4, 2)
        centre = marker_centre(c)
        side = float(np.mean(np.linalg.norm(c - np.roll(c, 1, axis=0),
                                            axis=1)))
        self.base_side_px = side
        p = apply_h(H, [centre, centre + (0.0, -side)])   # one side 'up'
        d = p[1] - p[0]
        self._axes_angles.append(math.atan2(d[1], d[0]))
        del self._axes_angles[:-self.axes_avg_checks]
        # circular mean, so the angle doesn't jitter between checks
        phi = math.atan2(sum(math.sin(a) for a in self._axes_angles),
                         sum(math.cos(a) for a in self._axes_angles))
        c_, s_ = math.cos(-phi), math.sin(-phi)
        R = np.array([[c_, -s_, 0.0], [s_, c_, 0.0], [0.0, 0.0, 1.0]])
        return R @ H

    def update(self, markers) -> Optional[np.ndarray]:
        src, dst, ids = [], [], []
        for m in markers:
            ref = self.refs.get(int(m.id))
            if ref is None:
                continue
            ids.append(int(m.id))
            if self.size_mm > 0:
                src.extend(np.asarray(m.corners, np.float64))
                dst.extend(ref_marker_corners(ref, self.size_mm))
            else:
                src.append(marker_centre(m.corners))
                dst.append([ref.x, ref.y])
        H = None
        if len(src) >= 4:
            src_a, dst_a = np.array(src), np.array(dst)
            if len(src) == 4:
                H = cv2.getPerspectiveTransform(src_a.astype(np.float32),
                                                dst_a.astype(np.float32))
            else:
                H, _ = cv2.findHomography(src_a, dst_a, 0)
            if H is not None:
                err = np.linalg.norm(apply_h(H, src_a) - dst_a, axis=1)
                self.error_mm = float(err.mean())
        if H is not None:
            if self.image_axes_id is not None:
                H = self._align_to_image(H, markers)
            self.H, self.used_ids, self._missed = H, sorted(ids), 0
            if self.image_axes_id is not None:
                self.status = (f'robot base = marker {self.image_axes_id} '
                               '(0,0); x = up, y = left in camera 2')
                if self.base_side_px is not None and \
                        self.base_side_px < self.min_base_px:
                    self.status += (
                        f' - WARNING: marker {self.image_axes_id} is only '
                        f'{self.base_side_px:.0f} px wide, positions far '
                        'from it may be cm off: print it bigger (100 mm+) '
                        'or move camera 2 closer')
            else:
                self.status = (f'calibrated from marker(s) {self.used_ids}'
                               + (f', fit error {self.error_mm:.1f} mm'
                                  if len(src) > 4 else ''))
        else:
            self._missed += 1
            if self._missed > self.hold_checks:
                self.H = None
            if not self.refs:
                self.status = 'no reference markers configured'
            elif ids:
                self.status = (f'only marker(s) {sorted(ids)} seen - need '
                               'the marker size set, or 4 markers')
            else:
                self.status = ('reference markers '
                               f'{sorted(self.refs)} not in view'
                               + (' (holding last calibration)'
                                  if self.H is not None else ''))
        return self.H


# ---------------------------------------------------------------------- #
# Tray corners (also when the tray runs off the picture)
# ---------------------------------------------------------------------- #
def full_quad(poly: np.ndarray, shape) -> Optional[np.ndarray]:
    """4 tray corners (image px, TL TR BR BL) from the finder's polygon.
    A tray cut off by the image edge has 5-8 corners: its real corners are
    rebuilt by intersecting the tray edges that are not the image border."""
    if poly is None:
        return None
    poly = np.asarray(poly, np.float64).reshape(-1, 2)
    h, w = shape[:2]
    tol = 4.0

    def on_border(p, q):
        return ((p[0] <= tol and q[0] <= tol) or
                (p[1] <= tol and q[1] <= tol) or
                (p[0] >= w - 1 - tol and q[0] >= w - 1 - tol) or
                (p[1] >= h - 1 - tol and q[1] >= h - 1 - tol))

    edges = []
    n = len(poly)
    for i in range(n):
        p, q = poly[i], poly[(i + 1) % n]
        if not on_border(p, q) and np.linalg.norm(q - p) > 3:
            edges.append((p, q))
    # merge neighbouring, nearly parallel edges
    merged = []
    for p, q in edges:
        if merged:
            p0, q0 = merged[-1]
            a0 = math.degrees(math.atan2(*(q0 - p0)[::-1]))
            a1 = math.degrees(math.atan2(*(q - p)[::-1]))
            if abs(wrap90(a1 - a0)) < 8 and np.linalg.norm(p - q0) < 5:
                merged[-1] = (p0, q)
                continue
        merged.append((p, q))
    if len(merged) != 4:
        return None
    if len(edges) == len(poly) == 4:          # nothing cut off
        return _order_corners(poly)
    corners = []
    for i in range(4):
        (p1, q1), (p2, q2) = merged[i], merged[(i + 1) % 4]
        d1, d2 = q1 - p1, q2 - p2
        den = d1[0] * d2[1] - d1[1] * d2[0]
        if abs(den) < 1e-9:
            return None
        t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den
        corners.append(p1 + t * d1)
    return _order_corners(np.array(corners))


# ---------------------------------------------------------------------- #
# The tray frame: ArUco markers 0-3 on the tablet
# ---------------------------------------------------------------------- #
@dataclass
class TrayMarkers:
    """Markers on the tablet's corners. ids = (bottom-left = origin,
    top-left, top-right, bottom-right). dx = centre spacing 0 -> 3 (local
    x), dy = centre spacing 0 -> 1 (local y), mm."""
    ids: Tuple[int, int, int, int]
    dx: float
    dy: float
    size: float = 0.0          # printed black square side, mm (0 = unknown)

    def local_centres(self) -> Dict[int, Tuple[float, float]]:
        a, b, c, d = self.ids
        return {a: (0.0, 0.0), b: (0.0, self.dy), c: (self.dx, self.dy),
                d: (self.dx, 0.0)}


def parse_ids(text) -> Tuple[int, int, int, int]:
    ids = tuple(int(float(t)) for t in str(text).replace(';', ',')
                .split(',') if t.strip())
    if len(ids) != 4 or len(set(ids)) != 4:
        raise ValueError('tray_marker_ids needs 4 different ids: '
                         'bottom-left, top-left, top-right, bottom-right')
    return ids


def _first_by_id(markers):
    seen = {}
    for m in markers:
        seen.setdefault(int(m.id), m)
    return seen


def tray_points(markers, tm: TrayMarkers, corners: bool = False):
    """(pixel points, tray-local points, ids seen). With corners=True and
    the marker size known, each marker adds its 4 corners too (assumes the
    markers are stuck on upright: printed top edge towards local +y)."""
    loc = tm.local_centres()
    px, lc, ids = [], [], []
    for mid, m in _first_by_id(markers).items():
        if mid not in loc:
            continue
        ids.append(mid)
        c = np.asarray(m.corners, np.float64)
        px.append(marker_centre(c))
        lc.append(loc[mid])
        if corners and tm.size > 0:
            x, y = loc[mid]
            h = tm.size / 2
            px.extend(c)
            lc.extend([(x - h, y + h), (x + h, y + h), (x + h, y - h),
                       (x - h, y - h)])
    return np.array(px), np.array(lc), sorted(ids)


def local_h_from_markers(markers, tm: TrayMarkers):
    """Homography camera-1 pixels -> tray-local mm, or None.
    All 4 markers seen: exact, from their centres. Fewer: needs the marker
    size (uses their corners)."""
    px, lc, ids = tray_points(markers, tm)
    if len(ids) == 4:
        return cv2.getPerspectiveTransform(px.astype(np.float32),
                                           lc.astype(np.float32)), ids
    if tm.size > 0 and ids:
        px, lc, ids = tray_points(markers, tm, corners=True)
        H, _ = cv2.findHomography(px, lc, 0)
        return H, ids
    return None, ids


def tray_marker_centres(markers, ids: Sequence[int],
                        H_global: np.ndarray) -> Dict[int, np.ndarray]:
    """Camera 2: global mm of the CENTRE of every tray marker it can see
    (perspective-corrected through the table calibration)."""
    seen = _first_by_id(markers)
    out = {}
    for mid in ids:
        m = seen.get(int(mid))
        if m is not None:
            out[int(mid)] = apply_h(H_global, [marker_centre(m.corners)])[0]
    return out


def spacing_from_centres(centres: Dict[int, Sequence[float]],
                         ids: Sequence[int]
                         ) -> Tuple[Optional[float], Optional[float]]:
    """(dx, dy) centre spacing of the tray markers from their measured
    global centres. ids = (bottom-left, top-left, top-right, bottom-right).
    dx = 0 -> 3 (and 1 -> 2), dy = 0 -> 1 (and 3 -> 2), averaged over the
    pairs that are visible; None if no pair for that side is seen."""
    a, b, c, d = ids

    def mean_dist(pairs):
        ds = [float(np.linalg.norm(np.subtract(centres[p], centres[q])))
              for p, q in pairs if p in centres and q in centres]
        return sum(ds) / len(ds) if ds else None
    return mean_dist([(a, d), (b, c)]), mean_dist([(a, b), (d, c)])


class CentreFilter:
    """Smooths each marker's measured global centre between checks and
    remembers it while the marker is briefly covered."""

    def __init__(self, alpha: float = 0.3, jump_mm: float = 20.0):
        self.alpha, self.jump_mm = alpha, jump_mm
        self.centres: Dict[int, np.ndarray] = {}

    def reset(self):
        self.centres = {}

    def update(self, new: Dict[int, np.ndarray]) -> Dict[int, np.ndarray]:
        for mid, c in new.items():
            old = self.centres.get(mid)
            c = np.asarray(c, np.float64)
            if old is None or np.linalg.norm(c - old) > self.jump_mm:
                self.centres[mid] = c
            else:
                self.centres[mid] = old + self.alpha * (c - old)
        return self.centres


@dataclass
class TrayPose:
    """Tray frame in the global frame: local (0, 0) = marker 0's centre."""
    ox: float              # global position of local (0, 0)
    oy: float
    angle: float           # deg, local x (0 -> 3) vs global x
    length: float          # marker centre spacing along local x, mm
    width: float           # ... along local y
    fit_error: Optional[float] = None    # mm, how well the markers agree
    markers_seen: Tuple[int, ...] = ()
    white_center: Optional[Tuple[float, float]] = None   # white area centre
    stamp: float = 0.0
    # camera 2's measured global centre of each tray marker {id: (x, y)}
    marker_centres: Optional[Dict[int, Tuple[float, float]]] = None

    @property
    def origin(self) -> np.ndarray:
        return np.array([self.ox, self.oy])

    @property
    def cx(self) -> float:
        return self.to_global(self.length / 2, self.width / 2)[0]

    @property
    def cy(self) -> float:
        return self.to_global(self.length / 2, self.width / 2)[1]

    def to_global(self, lx: float, ly: float) -> Tuple[float, float]:
        g = self.origin + rot(self.angle) @ np.array([lx, ly])
        return float(g[0]), float(g[1])

    def corners(self) -> np.ndarray:
        """global positions of markers 0, 3, 2, 1 (origin, +x, far, +y)"""
        L, W = self.length, self.width
        return np.array([self.to_global(x, y)
                         for x, y in ((0, 0), (L, 0), (L, W), (0, W))])

    def to_dict(self) -> dict:
        d = {'origin_mm': [round(self.ox, 1), round(self.oy, 1)],
             'angle_deg': round(self.angle, 2),
             'center_mm': [round(self.cx, 1), round(self.cy, 1)],
             'length_mm': round(self.length, 1),
             'width_mm': round(self.width, 1),
             'markers_seen': list(self.markers_seen)}
        if self.fit_error is not None:
            d['fit_error_mm'] = round(self.fit_error, 2)
        if self.white_center is not None:
            d['white_center_mm'] = [round(self.white_center[0], 1),
                                    round(self.white_center[1], 1)]
        if self.marker_centres:
            d['marker_centres_mm'] = {
                str(k): [round(v[0], 1), round(v[1], 1)]
                for k, v in sorted(self.marker_centres.items())}
        return d

    @classmethod
    def from_dict(cls, d) -> Optional['TrayPose']:
        if not d:
            return None
        return cls(d['origin_mm'][0], d['origin_mm'][1], d['angle_deg'],
                   d['length_mm'], d['width_mm'], d.get('fit_error_mm'),
                   tuple(d.get('markers_seen', ())),
                   tuple(d['white_center_mm']) if d.get('white_center_mm')
                   else None, 0.0,
                   {int(k): tuple(v) for k, v in
                    d['marker_centres_mm'].items()}
                   if d.get('marker_centres_mm') else None)


def fit_rigid(local_pts, global_pts) -> Tuple[float, np.ndarray, float]:
    """Best rotation (deg) + translation taking local -> global (no
    scale), and the mean leftover error (mm)."""
    L = np.asarray(local_pts, np.float64)
    G = np.asarray(global_pts, np.float64)
    lc, gc = L.mean(axis=0), G.mean(axis=0)
    a, b = L - lc, G - gc
    ang = math.degrees(math.atan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])
                                  .sum(), (a * b).sum()))
    t = gc - rot(ang) @ lc
    err = np.linalg.norm(L @ rot(ang).T + t - G, axis=1).mean()
    return ang, t, float(err)


def tray_pose_from_markers(markers, tm: TrayMarkers,
                           H_global: np.ndarray) -> Optional[TrayPose]:
    """Camera 2: tray markers -> global (via the table calibration), then
    the rotation + shift that fits their known layout. Needs 2+ markers."""
    px, lc, ids = tray_points(markers, tm)
    if len(ids) < 2:
        return None
    g = apply_h(H_global, px)
    ang, t, err = fit_rigid(lc, g)
    return TrayPose(float(t[0]), float(t[1]), wrap180(ang), tm.dx, tm.dy,
                    err, tuple(ids))


class TrayPoseFilter:
    """Smooths camera 2's tray pose; jumps straight to a new pose when the
    tray has clearly been moved."""

    def __init__(self, alpha: float = 0.3, jump_mm: float = 25.0,
                 jump_deg: float = 8.0):
        self.alpha, self.jump_mm, self.jump_deg = alpha, jump_mm, jump_deg
        self.jump_size_mm = 10.0   # bigger spacing change = different tray
        self.pose: Optional[TrayPose] = None

    def reset(self):
        self.pose = None

    def update(self, new: TrayPose) -> TrayPose:
        p = self.pose
        if p is None or abs(wrap180(new.angle - p.angle)) > self.jump_deg or \
                math.hypot(new.ox - p.ox, new.oy - p.oy) > self.jump_mm or \
                abs(new.length - p.length) > self.jump_size_mm or \
                abs(new.width - p.width) > self.jump_size_mm:
            self.pose = new
            return new
        a = self.alpha
        self.pose = TrayPose(
            p.ox + a * (new.ox - p.ox), p.oy + a * (new.oy - p.oy),
            wrap180(p.angle + a * wrap180(new.angle - p.angle)),
            p.length + a * (new.length - p.length),
            p.width + a * (new.width - p.width),
            new.fit_error, new.markers_seen,
            new.white_center, new.stamp, new.marker_centres)
        return self.pose


# ---------------------------------------------------------------------- #
# Parts -> coordinates, and choosing ONE target
# ---------------------------------------------------------------------- #
@dataclass
class Piece:
    label: str
    score: float
    local: Tuple[float, float]                     # mm
    local_angle: Optional[float] = None            # deg, screws only
    glob: Optional[Tuple[float, float]] = None     # mm
    glob_angle: Optional[float] = None
    px: Tuple[float, float] = (0.0, 0.0)           # camera 1 pixel
    bbox: Optional[Tuple[int, int, int, int]] = None   # camera 1 box x,y,w,h
    thickness_mm: Optional[float] = None           # wrist depth (washer/nut)

    def to_dict(self) -> dict:
        d = {'label': self.label, 'score': round(self.score, 3),
             'local_mm': [round(self.local[0], 1), round(self.local[1], 1)],
             'pixel': [round(self.px[0], 1), round(self.px[1], 1)]}
        if self.bbox is not None:
            d['bbox'] = [int(v) for v in self.bbox]
        if self.thickness_mm is not None:
            d['thickness_mm'] = round(float(self.thickness_mm), 2)
        if self.local_angle is not None:
            d['local_angle_deg'] = round(self.local_angle, 1)
        if self.glob is not None:
            d['global_mm'] = [round(self.glob[0], 1), round(self.glob[1], 1)]
            if self.glob_angle is not None:
                d['global_angle_deg'] = round(self.glob_angle, 1)
        return d


def pieces_from_detections(dets, H_local: np.ndarray,
                           tray: Optional[TrayPose]) -> List[Piece]:
    out = []
    for d in dets:
        if d.label not in PRIORITY:
            continue
        cx, cy = d.center
        lx, ly = apply_h(H_local, [(cx, cy)])[0]
        la = None
        if d.label == 'hex_screw':
            box = d.rotated_box if d.rotated_box is not None else \
                cv2.boxPoints(cv2.minAreaRect(d.contour))
            b = apply_h(H_local, np.asarray(box, np.float64))
            e1, e2 = b[1] - b[0], b[2] - b[1]
            ax = e1 if np.linalg.norm(e1) >= np.linalg.norm(e2) else e2
            la = wrap90(math.degrees(math.atan2(ax[1], ax[0])))
        info = getattr(d, 'info', None) or {}
        t = info.get('thickness_mm')
        p = Piece(d.label, float(d.score), (float(lx), float(ly)), la,
                  px=(float(cx), float(cy)),
                  bbox=tuple(int(v) for v in d.bbox),
                  thickness_mm=None if t is None else float(t))
        if tray is not None:
            p.glob = tray.to_global(lx, ly)
            if la is not None:
                p.glob_angle = wrap90(la + tray.angle)
        out.append(p)
    return out


class TargetSelector:
    """One piece at a time: screws first, then bolts (nuts), then washers;
    within a type, the one nearest the robot base (or the tray origin when
    there is no global position). Sticks with the current target while it
    is still seen, so the target doesn't hop between checks."""

    def __init__(self, stick_mm: float = 15.0):
        self.stick_mm = stick_mm
        self.current: Optional[Piece] = None

    def reset(self):
        self.current = None

    @staticmethod
    def _dist(p: Piece) -> float:
        x, y = p.glob if p.glob is not None else p.local
        return math.hypot(x, y)

    def select(self, pieces: Sequence[Piece]) -> Optional[Piece]:
        for label in PRIORITY:
            group = [p for p in pieces if p.label == label]
            if not group:
                continue
            cur = self.current
            if cur is not None and cur.label == label:
                near = min(group, key=lambda p: math.hypot(
                    p.local[0] - cur.local[0], p.local[1] - cur.local[1]))
                if math.hypot(near.local[0] - cur.local[0],
                              near.local[1] - cur.local[1]) <= self.stick_mm:
                    self.current = near
                    return near
            self.current = min(group, key=self._dist)
            return self.current
        self.current = None
        return None


def remaining_counts(pieces: Sequence[Piece]) -> Dict[str, int]:
    return {k: sum(1 for p in pieces if p.label == k) for k in PRIORITY}


def pick_quaternion(yaw_deg: float) -> Tuple[float, float, float, float]:
    """Tool pointing straight down (180 deg about x), turned yaw about z.
    Returns (x, y, z, w)."""
    h = math.radians(yaw_deg) / 2.0
    # q = Rz(yaw) * Rx(pi)
    return (math.cos(h), math.sin(h), 0.0, 0.0)
