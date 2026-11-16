"""Workspace guard: is a person's arm inside the area the global ArUco
markers mark out? (No ROS in here, so it can be tested on its own.)

How it works, per frame from the overhead camera (webcam 2):

1. Zone. ArUco markers are found with the same detector as the rest of the
   package. Every marker in `zone_marker_ids` (or every marker, if the list
   is empty) is remembered where it was last seen, so a hand covering a
   marker does not make the zone vanish. The zone is the convex hull of all
   the remembered markers' corners, grown by `zone_margin_px`.
   With fewer than 3 markers (or a listed id never seen) there is no zone.

2. Arm. Inside the zone, a pixel counts as "arm" when it is
     * skin coloured (YCrCb box - the UR arm is grey/blue, so it is ignored),
     * AND different from the learned background (so a brown table or
       cardboard tray that happens to be skin-ish is ignored).
   The background is a running average that only learns where nothing is
   detected, so an arm held still is not slowly absorbed into it.
   Blobs smaller than `min_blob_frac` of the zone are ignored (noise).

3. Debounce. `trigger_frames` frames in a row with an arm -> STOP.
   `clear_seconds` with no arm -> clear (unless `latch`, then reset()).

4. Fail-safe. No zone (markers not found yet) -> STOP, if `stop_if_no_zone`.
   A stale camera is handled by the ROS node (it knows the time between
   frames).

Limits (it is a vision aid, NOT a certified safety device): gloves, long
sleeves or very unusual lighting can hide skin. Lower `min_blob_frac`, or
widen the colour box, if it misses arms; raise them if it trips on things.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from .aruco import ArucoDetector, ArucoParams, Marker

ZONE_OK_COLOUR = (0, 200, 0)        # BGR
ZONE_ALERT_COLOUR = (0, 0, 255)
ARM_COLOUR = (0, 165, 255)


@dataclass
class GuardParams:
    enabled: bool = True
    # ---- zone ----
    zone_marker_ids: List[int] = field(default_factory=list)  # [] = any
    zone_margin_px: int = 0          # grow (+) or shrink (-) the zone
    marker_memory_s: float = 0.0     # forget a marker unseen this long; 0 = never
    stop_if_no_zone: bool = True     # fail safe until the markers are found
    # ---- arm detection ----
    # YCrCb skin box (works for most skin tones under indoor light)
    skin_cr_min: int = 135
    skin_cr_max: int = 180
    skin_cb_min: int = 80
    skin_cb_max: int = 135
    skin_y_min: int = 40             # ignore very dark pixels
    use_background: bool = True      # also require a change from background
    bg_diff_thresh: float = 25.0     # how different from background (0-255)
    bg_learn_rate: float = 0.02      # 0..1, how fast the background adapts
    bg_warmup_frames: int = 15       # frames used to learn the first background
    min_blob_frac: float = 0.004     # of the zone area
    min_blob_px: int = 250           # absolute floor, pixels
    # ---- decision ----
    trigger_frames: int = 2          # consecutive arm frames -> STOP
    clear_seconds: float = 1.0       # no arm for this long -> clear
    latch: bool = False              # stay stopped until reset()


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

    def to_dict(self) -> dict:
        return {
            'stop': self.stop, 'reason': self.reason,
            'arm_present': self.arm_present,
            'blobs': [{'area': round(b.area, 1), 'bbox': list(b.bbox)}
                      for b in self.blobs],
            'zone': None if self.zone is None else self.zone.tolist(),
            'markers_seen': self.markers_seen,
            'markers_used': self.markers_used,
            'learning_background': self.learning_background,
        }


class WorkspaceGuard:
    def __init__(self, params: Optional[GuardParams] = None,
                 aruco_params: Optional[ArucoParams] = None):
        self.params = params or GuardParams()
        self.aruco = ArucoDetector(aruco_params or ArucoParams())
        self._markers: Dict[int, Tuple[np.ndarray, float]] = {}
        self._bg: Optional[np.ndarray] = None
        self._bg_frames = 0
        self._shape = None
        self._hits = 0
        self._last_arm_time = -1e9
        self._stopped_by_arm = False
        self._latched = False
        self._learn_now = False

    # -------------------------------------------------------------- #
    def reset(self, forget_markers: bool = False, learn_now: bool = False):
        """Clear a latched stop and relearn the background (call with the
        area clear). learn_now: take the very next frame as the background
        straight away - for a zone with skin-coloured things that never
        leave (e.g. a cardboard tray), which would otherwise keep the
        start-up learning from finishing."""
        self._learn_now = learn_now
        self._bg = None
        self._bg_frames = 0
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
        pts = np.concatenate([c for c, _ in self._markers.values()])
        hull = cv2.convexHull(pts).reshape(-1, 2)
        g = self.params.zone_margin_px
        if g:
            ctr = hull.mean(axis=0)
            d = hull - ctr
            n = np.linalg.norm(d, axis=1, keepdims=True)
            n[n == 0] = 1.0
            hull = ctr + d * np.maximum(n + g, 1.0) / n
        return np.round(hull).astype(np.int32), ''

    # -------------------------------------------------------------- #
    def _skin_mask(self, bgr: np.ndarray) -> np.ndarray:
        p = self.params
        ycc = cv2.cvtColor(bgr, cv2.COLOR_BGR2YCrCb)
        lo = np.array([p.skin_y_min, p.skin_cr_min, p.skin_cb_min], np.uint8)
        hi = np.array([255, p.skin_cr_max, p.skin_cb_max], np.uint8)
        return cv2.inRange(ycc, lo, hi)

    def _foreground_mask(self, gray_f: np.ndarray) -> np.ndarray:
        diff = cv2.absdiff(gray_f, self._bg)
        return (diff > self.params.bg_diff_thresh).astype(np.uint8) * 255

    def _learn_background(self, gray_f, keep_out: Optional[np.ndarray]):
        p = self.params
        if self._bg is None or self._bg.shape != gray_f.shape:
            self._bg = gray_f.copy()
            self._bg_frames = 1
            return
        self._bg_frames += 1
        rate = 1.0 / self._bg_frames if self._bg_frames <= p.bg_warmup_frames \
            else p.bg_learn_rate
        if keep_out is None:
            cv2.accumulateWeighted(gray_f, self._bg, rate)
        else:
            learn = cv2.bitwise_not(keep_out)
            cv2.accumulateWeighted(gray_f, self._bg, rate, mask=learn)

    # -------------------------------------------------------------- #
    def process(self, bgr: np.ndarray, now: Optional[float] = None,
                markers: Optional[Sequence[Marker]] = None) -> GuardResult:
        p = self.params
        now = time.monotonic() if now is None else now
        if bgr.shape != self._shape:          # new camera / resolution
            self._shape = bgr.shape
            self._bg = None
            self._bg_frames = 0
            self._markers.clear()
        if markers is None:
            markers = self.aruco.detect(bgr)
        seen = sorted({m.id for m in markers})
        self._update_markers(markers, now)
        zone, why = self.zone_polygon()
        used = sorted(self._markers)

        def result(stop, reason, arm=False, blobs=(), learning=False):
            return GuardResult(stop, reason, arm, list(blobs), zone, seen,
                               used, learning)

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

        cand = cv2.bitwise_and(self._skin_mask(bgr), zone_mask)
        gray_f = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY),
                                  (5, 5), 0).astype(np.float32)
        if self._learn_now:                   # reset(learn_now=True)
            self._learn_now = False
            self._bg = gray_f.copy()
            self._bg_frames = p.bg_warmup_frames
        learning = p.use_background and (
            self._bg is None or self._bg.shape != gray_f.shape or
            self._bg_frames < p.bg_warmup_frames)
        if p.use_background and not learning:
            cand = cv2.bitwise_and(cand, self._foreground_mask(gray_f))

        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, k)
        cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, k, iterations=2)

        min_area = max(float(p.min_blob_px), p.min_blob_frac * zone_area)
        blobs = []
        contours, _ = cv2.findContours(cand, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            a = cv2.contourArea(c)
            if a >= min_area:
                blobs.append(Blob(a, tuple(int(v) for v in
                                           cv2.boundingRect(c)), c))
        blobs.sort(key=lambda b: -b.area)
        arm = bool(blobs)

        if learning:
            # The first background is built only from frames with no skin
            # in the zone, so an arm there at start-up is never learned as
            # background. Skin seen -> start again.
            if arm:
                self._bg = None
                self._bg_frames = 0
            else:
                self._learn_background(gray_f, None)
        elif p.use_background:
            keep_out = None
            if arm:
                keep_out = np.zeros((h, w), np.uint8)
                cv2.drawContours(keep_out, [b.contour for b in blobs], -1,
                                 255, -1)
                keep_out = cv2.dilate(keep_out, k, iterations=6)
            self._learn_background(gray_f, keep_out)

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
            return result(True, reason, arm, blobs, learning)
        if self._stopped_by_arm:
            if arm:
                reason = f'ARM IN ZONE ({len(blobs)} blob(s))'
            else:
                left = p.clear_seconds - (now - self._last_arm_time)
                reason = f'arm left zone, clearing in {max(0.0, left):.1f}s'
            return result(True, reason, arm, blobs, learning)
        if learning:
            if arm:
                return result(True, 'skin in zone while learning background',
                              arm, blobs, learning)
            return result(False, 'learning background - keep the area clear',
                          arm, blobs, learning)
        return result(False, 'clear', arm, blobs, learning)


# ------------------------------------------------------------------ #
def draw_guard(bgr: np.ndarray, res: GuardResult) -> np.ndarray:
    out = bgr
    colour = ZONE_ALERT_COLOUR if res.stop else ZONE_OK_COLOUR
    if res.zone is not None:
        overlay = out.copy()
        cv2.fillPoly(overlay, [res.zone], colour)
        cv2.addWeighted(overlay, 0.15, out, 0.85, 0, dst=out)
        cv2.polylines(out, [res.zone.reshape(-1, 1, 2)], True, colour, 2,
                      cv2.LINE_AA)
    for b in res.blobs:
        cv2.drawContours(out, [b.contour], -1, ARM_COLOUR, 2)
        x, y, w, h = b.bbox
        cv2.rectangle(out, (x, y), (x + w, y + h), ARM_COLOUR, 1)
    banner = ('STOP - ' if res.stop else 'OK - ') + res.reason
    (tw, th), _ = cv2.getTextSize(banner, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
    cv2.rectangle(out, (0, 0), (tw + 16, th + 16), colour, -1)
    cv2.putText(out, banner, (8, th + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (255, 255, 255), 2, cv2.LINE_AA)
    return out


def parse_ids(text) -> List[int]:
    """'0, 1,2 3' -> [0, 1, 2, 3]; '' / 'all' -> []"""
    if isinstance(text, (list, tuple)):
        return [int(v) for v in text]
    text = str(text).strip().lower()
    if text in ('', 'all', 'any'):
        return []
    return [int(t) for t in text.replace(',', ' ').split()]
