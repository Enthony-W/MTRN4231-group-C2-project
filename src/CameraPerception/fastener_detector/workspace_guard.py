"""Workspace guard: is a person's arm inside the area the global ArUco
markers mark out? (No ROS in here, so it can be tested on its own.)

How it works, per frame from the overhead camera (webcam 2):

1. Zone. ArUco markers are found with the same detector as the rest of the
   package. Every marker in `zone_marker_ids` (or every marker, if the list
   is empty) is remembered where it was last seen, so a hand covering a
   marker does not make the zone vanish. The zone is the convex hull of all
   the remembered markers' corners, grown by `zone_margin_px`.
   `zone_extend_{left,right,top,bottom}_mm` push an edge of the zone
   further out, in mm on the table: e.g. zone_extend_right_mm = 100 moves
   the edge through the two right-most markers 100 mm further right (to
   cover the bin rack). The marker squares are the ruler (`zone_marker_size_mm`),
   each end of the edge measured by its own marker, so the camera's
   perspective is allowed for.
   With fewer than 3 markers (or a listed id never seen) there is no zone.

2. Arm. Inside the zone, a pixel counts as "arm" when it is
     * skin coloured (YCrCb box - the UR arm is grey/blue, so it is ignored),
     * AND NOT a "table colour": a wooden bench is skin coloured too, so
       the guard learns which skin-like colours (Cr, Cb) the empty table
       has and ignores them. Skin is pinker than wood, so a hand still
       stands out. Ignoring colours (not places) also means a moved tray
       leaves no false "arm" behind: the bare wood it uncovers is table
       coloured. The table colours keep adapting slowly, but only from
       pixels that match the background (never from a hand),
     * AND different (in colour) from the learned background,
     * AND NOT a shadow: darker than the background with the same colour
       balance ((Cr-128)/Y and (Cb-128)/Y kept), as a shadow on wood is.
       Skin is pinker than wood, so a hand changes the balance.
   The background is a running average that only learns where nothing is
   detected, so an arm held still is not slowly absorbed into it.
   Blobs smaller than `min_blob_frac` of the zone are ignored (noise).

3. Start-up learning (and after reset). The background is learned from
   frames with no movement in the zone, and the guard says STOP until it
   is done. An arm in the zone during learning restarts it, so an arm is
   never learned as background. How "an arm" is spotted then:
     * a table that is not skin coloured: any skin (as before),
     * a skin-coloured table: skin that is not a table colour, using the
       table colours saved last time (`table_model_file`). With no saved
       file this can't be told apart, so the first learning trusts that
       the area is clear and saves the table colours for next time.
     * saved table colours gone stale (light or table changed): a big
       skin-coloured area (`static_skin_frac` of the zone) that does not
       move for `static_skin_s` is the table, not an arm (arms move and
       are smaller), so the table colours are relearned from it instead of
       learning restarting forever.

4. Debounce. `trigger_frames` frames in a row with an arm -> STOP.
   `clear_seconds` with no arm -> clear (unless `latch`, then reset()).

5. Fail-safe. No zone (markers not found yet) -> STOP, if `stop_if_no_zone`.
   A stale camera is handled by the ROS node (it knows the time between
   frames).

Debugging false positives: draw_guard(..., debug=True) tints every stage
on the picture (see draw_guard).

Limits (it is a vision aid, NOT a certified safety device): gloves, long
sleeves or very unusual lighting can hide skin. Lower `min_blob_frac`, or
widen the colour box, if it misses arms; raise them if it trips on things.
"""
from __future__ import annotations

import os
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from . import settings
from .aruco import ArucoDetector, ArucoParams, Marker

ZONE_OK_COLOUR = settings.colour('zone_ok')          # B, G, R
ZONE_ALERT_COLOUR = settings.colour('zone_alert')
ARM_COLOUR = settings.colour('arm')
# debug tints (B, G, R)
TABLE_TINT = (255, 160, 0)        # skin-coloured but a table colour: ignored
STATIC_TINT = (0, 220, 255)       # skin, not table, but not moving: background
ARM_TINT = (0, 0, 255)            # passed every test: arm pixels
SMALL_COLOUR = (170, 170, 170)    # arm pixels in a blob too small to count

_BIN = 2                          # table colour histogram: Cr, Cb per bin
_NB = 256 // _BIN


@dataclass
@settings.defaults_from('workspace_guard')
class GuardParams:
    enabled: bool
    # ---- zone ----
    zone_marker_ids: List[int]  # [] = any
    zone_margin_px: int  # grow (+) or shrink (-) the zone
    # push that edge of the zone (as seen in the picture) out, mm
    zone_extend_left_mm: float
    zone_extend_right_mm: float
    zone_extend_top_mm: float
    zone_extend_bottom_mm: float
    zone_marker_size_mm: float  # printed black square side of zone markers
    marker_memory_s: float  # forget a marker unseen this long; 0 = never
    stop_if_no_zone: bool  # fail safe until the markers are found
    # ---- arm detection ----
    # YCrCb skin box (works for most skin tones under indoor light)
    skin_cr_min: int
    skin_cr_max: int
    skin_cb_min: int
    skin_cb_max: int
    skin_y_min: int  # ignore very dark pixels
    use_background: bool  # also require a change from background
    bg_diff_thresh: float  # how different from background (0-255)
    bg_learn_rate: float  # 0..1, how fast the background adapts
    bg_warmup_frames: int  # still frames used to learn the first background
    min_blob_frac: float  # of the zone area
    min_blob_px: int  # absolute floor, pixels
    # ---- table colours (skin-coloured tables) ----
    use_table_colours: bool  # ignore skin-like colours the empty table has
    table_colour_mass: float  # share of the table's skin-like pixels covered
    table_learn_rate: float  # 0..1 per frame, from background pixels only
    table_model_file: str  # saved table colours ('' = don't save)
    skin_table_frac: float  # zone this skin coloured = a skin-coloured table
    # learning stuck on "skin" that is really the table (light changed since
    # the table colours were saved): this much of the zone, not moving, for
    # this long -> relearn the table colours from it and carry on (0 = off)
    static_skin_frac: float
    static_skin_s: float
    # ---- start-up learning ----
    shadow_min_ratio: float  # a shadow keeps at least this much brightness
    shadow_chroma_tol: float  # colour balance change still a shadow; 0 = off
    motion_thresh: float  # frame-to-frame change that counts as movement
    still_frac: float  # zone share moving above which a frame isn't learned
    # ---- decision ----
    trigger_frames: int  # consecutive arm frames -> STOP
    clear_seconds: float  # no arm for this long -> clear
    latch: bool  # stay stopped until reset()


@dataclass
class Blob:
    area: float
    bbox: Tuple[int, int, int, int]
    contour: np.ndarray


@dataclass
class GuardResult:
    stop: bool
    reason: str
    arm_present: bool                       # this frame, before debounce
    blobs: List[Blob]
    zone: Optional[np.ndarray]              # N x 2 int32 polygon, or None
    markers_seen: List[int]
    markers_used: List[int]
    learning_background: bool
    # for debugging (draw_guard(debug=True)); masks are 0/255 uint8
    debug: Dict[str, np.ndarray] = field(default_factory=dict)
    small_blobs: List[Blob] = field(default_factory=list)
    stats: Dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {
            'stop': self.stop, 'reason': self.reason,
            'arm_present': self.arm_present,
            'blobs': [{'area': round(b.area, 1), 'bbox': list(b.bbox)}
                      for b in self.blobs],
            'small_blobs': len(self.small_blobs),
            'zone': None if self.zone is None else self.zone.tolist(),
            'markers_seen': self.markers_seen,
            'markers_used': self.markers_used,
            'learning_background': self.learning_background,
            'stats': {k: round(float(v), 4) for k, v in self.stats.items()},
        }


class TableColours:
    """Which skin-like colours belong to the empty table: a 2D histogram of
    (Cr, Cb) over background pixels inside the skin box. A pixel whose
    colour falls in the bins holding `mass` of those pixels is "table"."""

    MIN_SHARE = 0.005     # fewer table-skin pixels than this: no model

    def __init__(self):
        self.hist: Optional[np.ndarray] = None
        self._lut: Optional[np.ndarray] = None
        self._lut_mass = None

    @property
    def ready(self) -> bool:
        return self.hist is not None

    def clear(self):
        self.hist, self._lut = None, None

    def learn(self, ycc: np.ndarray, mask: np.ndarray, zone_px: float,
              rate: float):
        """Blend in the colours of ycc where mask > 0 (rate 1 = replace)."""
        sel = mask > 0
        n = int(np.count_nonzero(sel))
        h = np.zeros((_NB, _NB), np.float32)
        if n >= self.MIN_SHARE * zone_px:
            cr = ycc[..., 1][sel].astype(np.int32) // _BIN
            cb = ycc[..., 2][sel].astype(np.int32) // _BIN
            h = np.bincount(cr * _NB + cb, minlength=_NB * _NB) \
                .reshape(_NB, _NB).astype(np.float32) / n
        elif self.hist is not None and rate < 1.0:
            return                  # too few pixels to say anything new
        if self.hist is None or rate >= 1.0:
            self.hist = h
        else:
            self.hist = (1.0 - rate) * self.hist + rate * h
        self._lut = None

    def lut(self, mass: float) -> np.ndarray:
        if self._lut is None or self._lut_mass != mass:
            lut = np.zeros((_NB, _NB), np.uint8)
            if self.hist is not None and self.hist.sum() > 0:
                h = cv2.GaussianBlur(self.hist, (3, 3), 0)
                v = np.sort(h.ravel())[::-1]
                c = np.cumsum(v) / v.sum()
                th = v[min(int(np.searchsorted(c, mass)), len(v) - 1)]
                lut[h >= max(th, 1e-12)] = 255
            self._lut, self._lut_mass = lut, mass
        return self._lut

    def mask(self, ycc: np.ndarray, mass: float) -> np.ndarray:
        lut = self.lut(mass)
        return lut[ycc[..., 1] // _BIN, ycc[..., 2] // _BIN]

    def save(self, path: str):
        path = os.path.expanduser(path)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        tmp = path + '.tmp.npy'
        np.save(tmp, self.hist)
        os.replace(tmp, path)

    def load(self, path: str) -> bool:
        path = os.path.expanduser(path)
        try:
            h = np.load(path)
        except (OSError, ValueError):
            return False
        if h.shape != (_NB, _NB):
            return False
        self.hist, self._lut = h.astype(np.float32), None
        return True


class WorkspaceGuard:
    def __init__(self, params: Optional[GuardParams] = None,
                 aruco_params: Optional[ArucoParams] = None):
        self.params = params or GuardParams()
        self.aruco = ArucoDetector(aruco_params or ArucoParams())
        self._markers: Dict[int, Tuple[np.ndarray, float]] = {}
        self._bg: Optional[np.ndarray] = None
        self._bg_frames = 0
        self._prev_gray: Optional[np.ndarray] = None
        self._shape = None
        self._hits = 0
        self._last_arm_time = -1e9
        self._stopped_by_arm = False
        self._latched = False
        self._learn_now = False
        self._static_skin_held = 0.0       # still, stale-table time (s)
        self._last_learn_t: Optional[float] = None
        self._static_moved: Optional[np.ndarray] = None
        self.table_relearned = 0          # times the stale table colours were replaced
        self.table = TableColours()
        # table colours saved last time: used to spot an arm at start-up
        # on a skin-coloured table
        self.table_from_file = bool(
            self.params.table_model_file and
            self.table.load(self.params.table_model_file))
        self.saved_table_to: Optional[str] = None

    # -------------------------------------------------------------- #
    def reset(self, forget_markers: bool = False, learn_now: bool = False):
        """Clear a latched stop and relearn the background (call with the
        area clear). learn_now: take the very next frame as the background
        (and table colours) straight away, whatever is in it."""
        self._learn_now = learn_now
        self._static_skin_held = 0.0
        self._last_learn_t = None
        self._static_moved = None
        self._bg = None
        self._bg_frames = 0
        self._prev_gray = None
        self._hits = 0
        self._stopped_by_arm = False
        self._latched = False
        self._last_arm_time = -1e9
        if forget_markers:
            self._markers.clear()

    # -------------------------------------------------------------- #
    def _update_markers(self, markers: Sequence[Marker], now: float):
        wanted = set(self.params.zone_marker_ids)
        for m in markers:
            if wanted and m.id not in wanted:
                continue
            self._markers[m.id] = (m.corners.astype(np.float32), now)
        if self.params.marker_memory_s > 0:
            for mid in [k for k, (_, t) in self._markers.items()
                        if now - t > self.params.marker_memory_s]:
                del self._markers[mid]

    def zone_polygon(self) -> Tuple[Optional[np.ndarray], str]:
        wanted = self.params.zone_marker_ids
        if wanted:
            missing = [i for i in wanted if i not in self._markers]
            if missing:
                return None, f'zone markers not seen yet: {missing}'
        if len(self._markers) < 3:
            return None, (f'need 3+ zone markers, have '
                          f'{sorted(self._markers)}')
        pts = [c for c, _ in self._markers.values()]
        pts += self._extended_corners()
        hull = cv2.convexHull(np.concatenate(pts).astype(np.float32)) \
            .reshape(-1, 2)
        g = self.params.zone_margin_px
        if g:
            ctr = hull.mean(axis=0)
            d = hull - ctr
            n = np.linalg.norm(d, axis=1, keepdims=True)
            n[n == 0] = 1.0
            hull = ctr + d * np.maximum(n + g, 1.0) / n
        return np.round(hull).astype(np.int32), ''

    def _extended_corners(self) -> List[np.ndarray]:
        """Corners of the edge markers moved out by zone_extend_*_mm, one
        side of the picture at a time (left, right, top, bottom)."""
        p = self.params
        ext = [float(p.zone_extend_left_mm), float(p.zone_extend_right_mm),
               float(p.zone_extend_top_mm), float(p.zone_extend_bottom_mm)]
        if p.zone_marker_size_mm <= 0 or len(self._markers) < 2:
            return []
        corners = [c for c, _ in self._markers.values()]
        centres = np.array([c.mean(axis=0) for c in corners])
        out = []
        # side -> (picture axis, +1 = towards larger x / y)
        for mm, (axis, sign) in zip(ext, ((0, -1), (0, 1), (1, -1),
                                              (1, 1))):
            if mm == 0:
                continue
            # the two markers furthest out on that side make the edge
            idx = np.argsort(sign * centres[:, axis])[-2:]
            a, b = centres[idx[0]], centres[idx[1]]
            d = b - a
            n = np.array([-d[1], d[0]], np.float32)
            norm = float(np.linalg.norm(n))
            if norm < 1e-6:
                continue
            n /= norm
            if sign * n[axis] < 0:
                n = -n                          # point outwards
            for i in idx:
                c = corners[i]
                side_px = float(np.mean(np.linalg.norm(
                    c - np.roll(c, 1, axis=0), axis=1)))
                px_per_mm = side_px / p.zone_marker_size_mm
                out.append(c + n * (mm * px_per_mm))
        return out

    # -------------------------------------------------------------- #
    def _skin_mask(self, ycc: np.ndarray) -> np.ndarray:
        p = self.params
        lo = np.array([p.skin_y_min, p.skin_cr_min, p.skin_cb_min], np.uint8)
        hi = np.array([255, p.skin_cr_max, p.skin_cb_max], np.uint8)
        return cv2.inRange(ycc, lo, hi)

    def _foreground_mask(self, blur_f: np.ndarray) -> np.ndarray:
        """Different from the background in any colour channel (a hand on
        wood of the same brightness still differs in colour)."""
        d = cv2.split(cv2.absdiff(blur_f, self._bg))
        diff = cv2.max(cv2.max(d[0], d[1]), d[2])
        _, m = cv2.threshold(diff, self.params.bg_diff_thresh, 255,
                             cv2.THRESH_BINARY)
        return m.astype(np.uint8)

    def _learn_background(self, blur_f, keep_out: Optional[np.ndarray]):
        p = self.params
        if self._bg is None or self._bg.shape != blur_f.shape:
            self._bg = blur_f.copy()
            self._bg_frames = 1
            return
        self._bg_frames += 1
        rate = 1.0 / self._bg_frames if self._bg_frames <= p.bg_warmup_frames \
            else p.bg_learn_rate
        if keep_out is None:
            cv2.accumulateWeighted(blur_f, self._bg, rate)
        else:
            learn = cv2.bitwise_not(keep_out)
            cv2.accumulateWeighted(blur_f, self._bg, rate, mask=learn)

    def _shadow_mask(self, ycc: np.ndarray, cand: np.ndarray) -> np.ndarray:
        """255 where a candidate pixel is only a shadow on the background:
        darker by a factor in [shadow_min_ratio, 0.97] with the same colour
        balance. Worked out on the candidate pixels only (few)."""
        p = self.params
        out = np.zeros_like(cand)
        sel = cand > 0
        if p.shadow_chroma_tol <= 0 or not sel.any():
            return out
        bg = cv2.cvtColor(np.clip(self._bg, 0, 255).astype(np.uint8),
                          cv2.COLOR_BGR2YCrCb)
        c = ycc[sel].astype(np.float32)
        b = bg[sel].astype(np.float32)
        y, yb = np.maximum(c[:, 0], 1.0), np.maximum(b[:, 0], 1.0)
        ratio = y / yb
        dcr = np.abs((c[:, 1] - 128) / y - (b[:, 1] - 128) / yb)
        dcb = np.abs((c[:, 2] - 128) / y - (b[:, 2] - 128) / yb)
        shadow = (ratio >= p.shadow_min_ratio) & (ratio <= 0.97) & \
            (dcr <= p.shadow_chroma_tol) & (dcb <= p.shadow_chroma_tol)
        out[sel] = np.where(shadow, 255, 0).astype(np.uint8)
        return out

    def _blobs(self, mask, min_area) -> Tuple[List[Blob], List[Blob]]:
        """(big enough, too small) blobs of a 0/255 mask, biggest first."""
        big, small = [], []
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            a = cv2.contourArea(c)
            b = Blob(a, tuple(int(v) for v in cv2.boundingRect(c)), c)
            (big if a >= min_area else small).append(b)
        big.sort(key=lambda b: -b.area)
        return big, small

    def _save_table(self):
        path = self.params.table_model_file
        if not path or not self.table.ready:
            return
        try:
            self.table.save(path)
            self.saved_table_to = os.path.expanduser(path)
        except OSError:
            self.saved_table_to = None

    # -------------------------------------------------------------- #
    def process(self, bgr: np.ndarray, now: Optional[float] = None,
                markers: Optional[Sequence[Marker]] = None) -> GuardResult:
        p = self.params
        now = time.monotonic() if now is None else now
        if bgr.shape != self._shape:          # new camera / resolution
            self._shape = bgr.shape
            self._bg = None
            self._bg_frames = 0
            self._prev_gray = None
            self._markers.clear()
        if markers is None:
            markers = self.aruco.detect(bgr)
        seen = sorted({m.id for m in markers})
        self._update_markers(markers, now)
        zone, why = self.zone_polygon()
        used = sorted(self._markers)
        dbg: Dict[str, np.ndarray] = {}
        stats: Dict[str, float] = {}
        small: List[Blob] = []

        def result(stop, reason, arm=False, blobs=(), learning=False):
            return GuardResult(stop, reason, arm, list(blobs), zone, seen,
                               used, learning, dbg, small, stats)

        if not p.enabled:
            return result(False, 'guard disabled')
        if zone is None:
            self._hits = 0
            return result(p.stop_if_no_zone or self._latched,
                          'NO ZONE: ' + why)

        h, w = bgr.shape[:2]
        zone_mask = np.zeros((h, w), np.uint8)
        cv2.fillPoly(zone_mask, [zone], 255)
        # the markers themselves are black/white: never "arm", but leave
        # them out so their edges can't add to a blob
        zone_mask[self.aruco.marker_mask(bgr.shape, markers) > 0] = 0
        zone_area = max(1.0, float(cv2.countNonZero(zone_mask)))
        min_area = max(float(p.min_blob_px), p.min_blob_frac * zone_area)
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

        def clean(m):
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
            return cv2.morphologyEx(m, cv2.MORPH_CLOSE, k, iterations=2)

        def share(m):
            return cv2.countNonZero(m) / zone_area

        blur = cv2.GaussianBlur(bgr, (5, 5), 0)
        ycc = cv2.cvtColor(blur, cv2.COLOR_BGR2YCrCb)
        blur_f = blur.astype(np.float32)
        gray = ycc[..., 0]
        skin = cv2.bitwise_and(self._skin_mask(ycc), zone_mask)
        dbg['skin'] = skin
        stats['skin'] = share(skin)

        def table_mask():
            if not (p.use_table_colours and self.table.ready):
                return None
            t = cv2.bitwise_and(self.table.mask(ycc, p.table_colour_mass),
                                skin)
            dbg['table'] = t
            stats['table'] = share(t)
            return t

        # ---------------- learning the background ----------------
        if self._learn_now:                   # reset(learn_now=True)
            self._learn_now = False
            self._bg = blur_f.copy()
            self._bg_frames = p.bg_warmup_frames
            if p.use_table_colours:
                self.table.learn(ycc, skin, zone_area, 1.0)
                self._save_table()
        learning = p.use_background and (
            self._bg is None or self._bg.shape != blur_f.shape or
            self._bg_frames < p.bg_warmup_frames)
        if learning:
            moving = 0.0
            mv = None
            if self._prev_gray is not None:
                mv = cv2.absdiff(gray, self._prev_gray)
                mv = cv2.bitwise_and(
                    (mv > p.motion_thresh).astype(np.uint8) * 255, zone_mask)
                moving = share(mv)
            self._prev_gray = gray.copy()
            dt = 0.0 if self._last_learn_t is None else \
                min(max(now - self._last_learn_t, 0.0), 1.0)
            self._last_learn_t = now
            stats['moving'] = moving
            skin_table = p.use_table_colours and \
                stats['skin'] >= p.skin_table_frac
            # what counts as "an arm" while learning (see module notes)
            if not skin_table:
                suspect = skin
            else:
                t = table_mask() if self.table_from_file else None
                suspect = None if t is None else \
                    cv2.bitwise_and(skin, cv2.bitwise_not(t))
            arm_blobs = []
            if suspect is not None:
                suspect = clean(suspect)
                dbg['arm'] = suspect
                stats['arm'] = share(suspect)
                arm_blobs, small[:] = self._blobs(suspect, min_area)
            if arm_blobs and suspect is not None and skin_table and \
                    p.static_skin_frac > 0.0:
                # A large skin-coloured area that does not move is the table
                # (the saved table colours are stale: light / table changed),
                # not an arm - arms move and are never this big. After
                # static_skin_s of it, relearn the table colours from the
                # current picture instead of restarting learning forever.
                # "Still" is judged on the suspect pixels themselves, so
                # people moving elsewhere in the zone and camera noise don't
                # count, and a brief blip pauses the timer instead of
                # restarting it (it decays at the same rate it builds).
                big = share(suspect) >= p.static_skin_frac
                sus_px = max(1, cv2.countNonZero(suspect))
                sus_moving = 0.0 if mv is None else \
                    cv2.countNonZero(cv2.bitwise_and(mv, suspect)) / sus_px
                stats['suspect_moving'] = sus_moving
                still = sus_moving <= p.still_frac
                if big:
                    self._static_skin_held = max(
                        0.0, self._static_skin_held + (dt if still else -dt))
                    # everything that moved while waiting (a hand, say) is
                    # kept out of the relearned table colours
                    if mv is not None:
                        self._static_moved = mv.copy() \
                            if self._static_moved is None else \
                            cv2.bitwise_or(self._static_moved, mv)
                else:
                    self._static_skin_held = 0.0
                    self._static_moved = None
                if big:
                    held = self._static_skin_held
                    stats['static_skin_s'] = held
                    if held >= p.static_skin_s:
                        learn_px = skin
                        if self._static_moved is not None:
                            learn_px = cv2.bitwise_and(skin, cv2.bitwise_not(
                                cv2.dilate(self._static_moved, k,
                                           iterations=4)))
                        self._static_moved = None
                        self.table.learn(ycc, learn_px, zone_area, 1.0)
                        self._save_table()
                        self.table_from_file = True
                        self.table_relearned += 1
                        self._static_skin_held = 0.0
                        self._bg = None
                        self._bg_frames = 0
                        self._hits = 0
                        return result(
                            True, 'table colours relearned: '
                            f'{share(suspect):.0%} of the zone was still '
                            'skin-coloured for '
                            f'{p.static_skin_s:.0f} s (light or table changed)'
                            ' - learning the background again', False, (),
                            True)
                    self._bg = None
                    self._bg_frames = 0
                    self._hits = 0
                    return result(
                        True, f'learning: {share(suspect):.0%} of the zone '
                        'skin-coloured but still - table colours look stale, '
                        f'relearning them in {p.static_skin_s - held:.0f} s '
                        'unless it moves (keep the area clear)', True,
                        arm_blobs, True)
            else:
                self._static_skin_held = 0.0
                self._static_moved = None
            if arm_blobs:
                # skin seen: start again, so an arm is never learned
                self._bg = None
                self._bg_frames = 0
                self._hits = 0
                return result(True, 'skin in zone while learning background '
                              '- keep the area clear', True, arm_blobs, True)
            if moving > p.still_frac:
                return result(True, 'learning background - waiting for the '
                              f'zone to be still ({moving:.1%} moving)',
                              False, (), True)
            self._learn_background(blur_f, None)
            if self._bg_frames >= p.bg_warmup_frames:
                if p.use_table_colours:
                    # finished: the table colours of the clear area
                    self.table.learn(ycc, skin, zone_area, 1.0)
                    self._save_table()
                note = ' (skin-coloured table, no saved table colours: ' \
                    'assumed clear)' if skin_table and \
                    not self.table_from_file else ''
                return result(True, 'background learned' + note, False, (),
                              True)
            note = ' - skin-coloured table, assuming it is clear' \
                if skin_table and not self.table_from_file else ''
            return result(True, f'learning background {self._bg_frames}/'
                          f'{p.bg_warmup_frames} - keep the area clear'
                          + note, False, (), True)

        # ---------------- detecting ----------------
        cand = skin
        table = table_mask()
        if table is not None:
            cand = cv2.bitwise_and(cand, cv2.bitwise_not(table))
        fg = None
        if p.use_background:
            fg = cv2.bitwise_and(self._foreground_mask(blur_f), zone_mask)
            dbg['moving'] = fg
            stats['moving'] = share(fg)
            # skin, not a table colour, but matching the background
            dbg['static'] = cv2.bitwise_and(cand, cv2.bitwise_not(fg))
            cand = cv2.bitwise_and(cand, fg)
            shadow = self._shadow_mask(ycc, cand)
            if shadow.any():
                cand = cv2.bitwise_and(cand, cv2.bitwise_not(shadow))
                dbg['static'] = cv2.bitwise_or(dbg['static'], shadow)
            stats['static'] = share(dbg['static'])
        cand = clean(cand)
        dbg['arm'] = cand
        stats['arm'] = share(cand)
        blobs, small[:] = self._blobs(cand, min_area)
        arm = bool(blobs)

        if p.use_background:
            # never learn anything that might be an arm: every arm pixel
            # (small blobs too), grown
            keep_out = cv2.dilate(cand, k, iterations=6) \
                if cv2.countNonZero(cand) else None
            self._learn_background(blur_f, keep_out)
            if p.use_table_colours and p.table_learn_rate > 0:
                # table colours follow the light, from background only
                bgpix = cv2.bitwise_and(skin, cv2.bitwise_not(fg))
                if keep_out is not None:
                    bgpix = cv2.bitwise_and(bgpix, cv2.bitwise_not(keep_out))
                self.table.learn(ycc, bgpix, zone_area, p.table_learn_rate)

        # ---- debounce ----
        if arm:
            self._hits += 1
            self._last_arm_time = now
            if self._hits >= max(1, p.trigger_frames):
                self._stopped_by_arm = True
                if p.latch:
                    self._latched = True
        else:
            self._hits = 0
            if self._stopped_by_arm and \
                    now - self._last_arm_time >= p.clear_seconds:
                self._stopped_by_arm = False

        if self._latched:
            reason = 'LATCHED: arm was in the zone - call reset'
            if arm:
                reason = f'ARM IN ZONE ({len(blobs)} blob(s)), latched'
            return result(True, reason, arm, blobs)
        if self._stopped_by_arm:
            if arm:
                reason = f'ARM IN ZONE ({len(blobs)} blob(s))'
            else:
                left = p.clear_seconds - (now - self._last_arm_time)
                reason = f'arm left zone, clearing in {max(0.0, left):.1f}s'
            return result(True, reason, arm, blobs)
        return result(False, 'clear', arm, blobs)


# ------------------------------------------------------------------ #
def _tint(out: np.ndarray, mask: Optional[np.ndarray], colour, alpha: float):
    if mask is None or not mask.any():
        return
    sel = mask > 0
    out[sel] = (out[sel] * (1.0 - alpha) +
                np.array(colour, np.float32) * alpha).astype(np.uint8)


def draw_guard(bgr: np.ndarray, res: GuardResult,
               debug: bool = False) -> np.ndarray:
    """Zone, arm blobs and a STOP/OK banner. debug=True also tints each
    stage of the arm test, to see why something did (or did not) count:
      blue   skin-coloured, but a table colour -> ignored
      yellow skin-coloured, not table, but not moving or only a shadow
      red    passed every test: arm pixels
      orange outline = arm blob that counts; grey outline = too small
    and a legend with each stage's share of the zone."""
    out = bgr
    colour = ZONE_ALERT_COLOUR if res.stop else ZONE_OK_COLOUR
    if res.zone is not None:
        if not debug:       # debug: outline only, so the tints stay clear
            overlay = out.copy()
            cv2.fillPoly(overlay, [res.zone], colour)
            cv2.addWeighted(overlay, 0.15, out, 0.85, 0, dst=out)
        cv2.polylines(out, [res.zone.reshape(-1, 1, 2)], True, colour, 2,
                      cv2.LINE_AA)
    if debug and res.debug:
        d = res.debug
        _tint(out, d.get('table'), TABLE_TINT, 0.35)
        _tint(out, d.get('static'), STATIC_TINT, 0.35)
        _tint(out, d.get('arm'), ARM_TINT, 0.55)
        for b in res.small_blobs:
            if b.area >= 20:
                cv2.drawContours(out, [b.contour], -1, SMALL_COLOUR, 1)
    zone_px = None
    if res.zone is not None:
        zone_px = max(1.0, cv2.contourArea(res.zone.reshape(-1, 1, 2)))
    for b in res.blobs:
        cv2.drawContours(out, [b.contour], -1, ARM_COLOUR, 2)
        x, y, w, h = b.bbox
        cv2.rectangle(out, (x, y), (x + w, y + h), ARM_COLOUR, 1)
        if debug:
            txt = f'arm {b.area / zone_px:.1%}' if zone_px else 'arm'
            cv2.putText(out, txt, (x, max(12, y - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, ARM_COLOUR, 1,
                        cv2.LINE_AA)
    banner = ('STOP - ' if res.stop else 'OK - ') + res.reason
    (tw, th), _ = cv2.getTextSize(banner, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
    cv2.rectangle(out, (0, 0), (tw + 16, th + 16), colour, -1)
    cv2.putText(out, banner, (8, th + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (255, 255, 255), 2, cv2.LINE_AA)
    if debug:
        _draw_legend(out, res)
    return out


def _draw_legend(out: np.ndarray, res: GuardResult):
    s = res.stats
    rows = [(TABLE_TINT, f'table colour (ignored) {s.get("table", 0):.1%}'),
            (STATIC_TINT, f'skin colour, still/shadow {s.get("static", 0):.1%}'),
            (ARM_TINT, f'arm pixels {s.get("arm", 0):.1%}'),
            (ARM_COLOUR, f'arm blobs {len(res.blobs)}  (too small '
             f'{sum(1 for b in res.small_blobs if b.area >= 20)})')]
    if res.learning_background:
        rows.append(((255, 255, 255), 'learning background'))
    font, fs = cv2.FONT_HERSHEY_SIMPLEX, 0.45
    lh = 18
    wmax = max(cv2.getTextSize(t, font, fs, 1)[0][0] for _, t in rows)
    h, w = out.shape[:2]
    # bottom right: the GUI writes its own status in the bottom left
    x0, y0 = max(4, w - wmax - 30), h - lh * len(rows) - 10
    box = out[y0 - 4:h - 2, x0 - 4:w - 2]
    box[:] = (box * 0.35).astype(np.uint8)
    for i, (c, t) in enumerate(rows):
        y = y0 + i * lh
        cv2.rectangle(out, (x0, y), (x0 + 14, y + 12), c, -1)
        cv2.putText(out, t, (x0 + 20, y + 11), font, fs, (255, 255, 255), 1,
                    cv2.LINE_AA)


def guard_from_settings(save_table: bool = True) -> WorkspaceGuard:
    """A guard with the workspace_guard: settings of
    camera_perception.yaml, as the workspace_guard node uses them.
    save_table=False: read the saved table colours but never write them
    (the GUI preview, so it can't overwrite the node's file)."""
    cfg = settings.node_params('workspace_guard')
    p = GuardParams()
    p.zone_marker_ids = parse_ids(cfg['zone_marker_ids'])
    g = WorkspaceGuard(p, ArucoParams(dictionary=str(cfg['aruco_dictionary'])))
    if not save_table:
        g.params.table_model_file = ''
    return g


def parse_ids(text) -> List[int]:
    """'0, 1,2 3' -> [0, 1, 2, 3]; '' / 'all' -> []"""
    if isinstance(text, (list, tuple)):
        return [int(v) for v in text]
    text = str(text).strip().lower()
    if text in ('', 'all', 'any'):
        return []
    return [int(t) for t in text.replace(',', ' ').split()]
