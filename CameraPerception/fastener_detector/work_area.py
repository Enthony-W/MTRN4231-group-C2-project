"""Find the white rectangle (sheet of paper / white board) the parts lie on.

Pure OpenCV/NumPy, no ROS imports, so it can be unit-tested.

Used to make a camera look for screws, bolts and washers ONLY inside the
white rectangle: everything outside it is painted over before detection,
and any detection whose centre is outside is dropped. If no rectangle is
found, nothing is detected (after a short hold, so one bad frame or a hand
over the sheet doesn't make it flicker).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional

import cv2
import numpy as np

RECT_COLOUR = (0, 220, 0)        # BGR, outline when found
MISSING_COLOUR = (0, 0, 255)     # BGR, warning text when not found


@dataclass
class WorkAreaParams:
    min_area_frac: float = 0.05   # rectangle must cover >= this of the image
    max_saturation: int = 70      # 0-255; 'white' = low colour saturation
    min_brightness: int = 40      # 0-255; never call anything darker white
    relative_brightness: float = 0.55  # 'white' = at least this fraction
                                  # of the brightest white in the picture.
                                  # Relative, so it follows the webcam's
                                  # auto-exposure (a lit tray turns grey
                                  # when the camera gets close)
    min_rectangularity: float = 0.80  # area / area of its fitted rectangle
    margin_px: int = 4            # shrink the area this much (sheet edge
                                  # and its shadow are not parts)
    hold_checks: int = 5          # keep the last rectangle this many checks
                                  # when it can't be seen (hand over it...)
    work_size: int = 320          # analysis resolution (longest side)


def _odd(n: int) -> int:
    n = int(round(n))
    return n if n % 2 == 1 else n + 1


class WorkAreaFinder:
    def __init__(self, params: Optional[WorkAreaParams] = None):
        self.params = params or WorkAreaParams()
        self.last: Optional[np.ndarray] = None   # Nx2 float32 corners
        self.found_now = False                   # seen in the latest check
        self._missed = 0

    def reset(self):
        self.last = None
        self.found_now = False
        self._missed = 0

    # ------------------------------------------------------------------ #
    def find_rectangle(self, bgr: np.ndarray) -> Optional[np.ndarray]:
        """Corners (Nx2, image pixels) of the biggest white rectangle, or
        None. Normally 4 corners (clockwise from top-left); 5-8 when the
        sheet runs off the edge of the picture. No hold / memory."""
        p = self.params
        h, w = bgr.shape[:2]
        sc = min(1.0, p.work_size / float(max(h, w)))
        small = cv2.resize(bgr, None, fx=sc, fy=sc,
                           interpolation=cv2.INTER_AREA) if sc < 1 else bgr
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        v = cv2.GaussianBlur(hsv[:, :, 2], (5, 5), 0)
        s = cv2.medianBlur(hsv[:, :, 1], 5)
        # threshold relative to the brightest colourless area in view, so
        # it follows auto-exposure and uneven lighting. (Otsu would split
        # a tray that fills the picture into its brighter / dimmer halves.)
        neutral = v[s <= p.max_saturation]
        if neutral.size < 0.02 * v.size:
            return None
        top = float(np.percentile(neutral, 99))
        t = max(float(p.min_brightness), p.relative_brightness * top)
        white = ((v >= t) & (s <= p.max_saturation)).astype(np.uint8) * 255
        # close small gaps (ruled lines, glare edges); parts lying on the
        # sheet become holes, which the outer contour ignores
        k = cv2.getStructuringElement(
            cv2.MORPH_RECT, (_odd(max(3, 0.015 * max(small.shape[:2]))),) * 2)
        white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, k)
        white = cv2.morphologyEx(white, cv2.MORPH_OPEN, k)

        cs, _ = cv2.findContours(white, cv2.RETR_EXTERNAL,
                                 cv2.CHAIN_APPROX_SIMPLE)
        img_area = float(small.shape[0] * small.shape[1])
        best, best_area = None, 0.0
        for c in cs:
            a = cv2.contourArea(c)
            if a < p.min_area_frac * img_area or a <= best_area:
                continue
            # a part crossing the sheet edge makes a notch: use the hull
            hull = cv2.convexHull(c)
            peri = cv2.arcLength(hull, True)
            quad = None
            bh, bw = small.shape[:2]
            ap = cv2.approxPolyDP(hull, 0.008 * peri, True).reshape(-1, 2)
            ap = _drop_cut_corners(ap, small.shape)
            on_edge = ((ap[:, 0] <= 2) | (ap[:, 1] <= 2) |
                       (ap[:, 0] >= bw - 3) | (ap[:, 1] >= bh - 3))
            if len(ap) == 4:
                quad = ap.astype(np.float32)
            elif 5 <= len(ap) <= 8 and on_edge.sum() >= 2:
                # a sheet running off the picture is cut by the image
                # edge: 5-8 corners, some of them on the border
                quad = ap.astype(np.float32)
            else:
                for eps in (0.03, 0.04, 0.06):
                    ap = cv2.approxPolyDP(hull, eps * peri, True)
                    if len(ap) == 4 and cv2.isContourConvex(ap):
                        quad = ap.reshape(4, 2).astype(np.float32)
                        break
            if quad is None:
                quad = cv2.boxPoints(cv2.minAreaRect(hull)).astype(np.float32)
            # rectangular enough? (the clipped part of a sheet still is)
            rect_a = cv2.minAreaRect(quad)[1]
            ra = float(rect_a[0] * rect_a[1])
            qa = abs(cv2.contourArea(quad))
            if qa <= 0 or a / qa < p.min_rectangularity or \
                    (len(quad) == 4 and qa / max(ra, 1e-6) < 0.6):
                continue
            best, best_area = quad, a
        if best is None:
            return None
        best = best / sc
        best = self._refine(bgr, best, t)
        return _order_corners(best) if len(best) == 4 else best

    def _refine(self, bgr, poly, t):
        """Exact corners: fit a straight line to each side of the sheet at
        full resolution (ignoring the corners and any notches, e.g. a part
        or marker at the edge) and intersect neighbouring sides. The coarse
        polygon's corners sit a few pixels inside the real ones."""
        p = self.params
        h, w = bgr.shape[:2]
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        v = cv2.GaussianBlur(hsv[:, :, 2], (3, 3), 0)
        s = cv2.medianBlur(hsv[:, :, 1], 3)
        mask = ((v >= t) & (s <= p.max_saturation)).astype(np.uint8)
        cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                 cv2.CHAIN_APPROX_NONE)
        ctr = tuple(float(c) for c in poly.mean(axis=0))
        cand = [c for c in cs if cv2.contourArea(c) > 0.25 *
                abs(cv2.contourArea(poly.astype(np.float32)))]
        cand = [c for c in cand if cv2.pointPolygonTest(c, ctr, False) >= 0] \
            or cand
        if not cand:
            return poly
        pts = max(cand, key=cv2.contourArea).reshape(-1, 2).astype(
            np.float64)
        n = len(poly)
        tol_b = 3.0

        def on_border(a, b_):
            return ((a[0] <= tol_b and b_[0] <= tol_b) or
                    (a[1] <= tol_b and b_[1] <= tol_b) or
                    (a[0] >= w - 1 - tol_b and b_[0] >= w - 1 - tol_b) or
                    (a[1] >= h - 1 - tol_b and b_[1] >= h - 1 - tol_b))

        lines = []                  # (point, unit direction) per side
        for i in range(n):
            P, Q = poly[i].astype(np.float64), poly[(i + 1) % n].astype(
                np.float64)
            d = Q - P
            L = float(np.linalg.norm(d))
            if L < 1e-6:
                return poly
            d /= L
            if on_border(P, Q):
                lines.append((P, d))
                continue
            nrm = np.array([-d[1], d[0]])
            rel = pts - P
            along = rel @ d / L
            off = np.abs(rel @ nrm)
            sel = pts[(along > 0.12) & (along < 0.88) &
                      (off < max(4.0, 0.03 * L))]
            if len(sel) < 12:
                lines.append((P, d))
                continue
            # pass 1 near the coarse side, pass 2 tight around that fit, so
            # a notch (marker / part at the edge) can't pull the line
            p0, (du, dv) = P, d
            for tol in (None, 2.5):
                if tol is not None:
                    nrm = np.array([-dv, du])
                    off = np.abs((pts - p0) @ nrm)
                    along = (pts - P) @ d / L
                    sel2 = pts[(along > 0.05) & (along < 0.95) & (off < tol)]
                    if len(sel2) >= 12:
                        sel = sel2
                du, dv, x0, y0 = cv2.fitLine(sel.astype(np.float32),
                                             cv2.DIST_HUBER, 0, 0.01,
                                             0.01).ravel()
                p0 = np.array([x0, y0], np.float64)
            lines.append((p0, np.array([du, dv], np.float64)))
        out = []
        diag = float(np.hypot(*(poly.max(axis=0) - poly.min(axis=0))))
        for i in range(n):
            (p1, d1), (p2, d2) = lines[i - 1], lines[i]
            den = d1[0] * d2[1] - d1[1] * d2[0]
            if abs(den) < 1e-9:
                out.append(poly[i])
                continue
            k = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den
            c = p1 + k * d1
            out.append(c if np.linalg.norm(c - poly[i]) < 0.05 * diag
                       else poly[i])
        return np.array(out, np.float32)

    def update(self, bgr: np.ndarray) -> Optional[np.ndarray]:
        """find_rectangle() with a short hold. Returns the corners to use
        (possibly the previous ones) or None."""
        quad = self.find_rectangle(bgr)
        self.found_now = quad is not None
        if quad is not None:
            self.last, self._missed = quad, 0
        else:
            self._missed += 1
            if self._missed > self.params.hold_checks:
                self.last = None
        return self.last

    # ------------------------------------------------------------------ #
    def inside_mask(self, shape, quad: np.ndarray) -> np.ndarray:
        """255 inside the (slightly shrunk) rectangle."""
        mask = np.zeros(shape[:2], np.uint8)
        cv2.fillConvexPoly(mask, np.round(quad).astype(np.int32), 255)
        m = int(self.params.margin_px)
        if m > 0:
            mask = cv2.erode(mask, cv2.getStructuringElement(
                cv2.MORPH_RECT, (2 * m + 1, 2 * m + 1)))
        return mask

    @staticmethod
    def keep_inside(dets: List, inside: np.ndarray) -> List:
        h, w = inside.shape[:2]

        def ok(d):
            cx, cy = d.center
            return inside[min(h - 1, max(0, int(cy))),
                          min(w - 1, max(0, int(cx)))] > 0
        return [d for d in dets if ok(d)]


def _drop_cut_corners(ap: np.ndarray, shape) -> np.ndarray:
    """A corner hidden by something dark (a marker, a part, the bezel)
    shows up as a short extra side. Drop such short sides (not on the image
    border) and meet their neighbours where they would have met."""
    ap = np.asarray(ap, np.float64).reshape(-1, 2)
    n = len(ap)
    if n <= 4:
        return ap
    h, w = shape[:2]

    def border(p, q):
        return ((p[0] <= 2 and q[0] <= 2) or (p[1] <= 2 and q[1] <= 2) or
                (p[0] >= w - 3 and q[0] >= w - 3) or
                (p[1] >= h - 3 and q[1] >= h - 3))

    sides = [(ap[i], ap[(i + 1) % n]) for i in range(n)]
    lens = [np.linalg.norm(q - p) for p, q in sides]
    longest = max(l for (p, q), l in zip(sides, lens) if not border(p, q)) \
        if any(not border(p, q) for p, q in sides) else max(lens)
    keep = [i for i, ((p, q), l) in enumerate(zip(sides, lens))
            if border(p, q) or l >= 0.2 * longest]
    if len(keep) == n or len(keep) < 3:
        return ap
    out = []
    for k in range(len(keep)):
        (p1, q1), (p2, q2) = sides[keep[k - 1]], sides[keep[k]]
        d1, d2 = q1 - p1, q2 - p2
        den = d1[0] * d2[1] - d1[1] * d2[0]
        if abs(den) < 1e-9:
            out.append(p2)
            continue
        t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den
        out.append(p1 + t * d1)
    out = np.array(out)
    # stay sensible: new corners inside an enlarged picture
    if (out < -0.5 * max(h, w)).any() or (out > 1.5 * max(h, w)).any():
        return ap
    return out


def _order_corners(pts: np.ndarray) -> np.ndarray:
    """top-left, top-right, bottom-right, bottom-left (clockwise on screen),
    by angle around the centre - works at any rotation"""
    pts = np.asarray(pts, np.float32).reshape(-1, 2)
    c = pts.mean(axis=0)
    ang = np.arctan2(pts[:, 1] - c[1], pts[:, 0] - c[0])
    pts = pts[np.argsort(ang)]                 # clockwise on screen
    start = int(np.argmin(pts[:, 0] + pts[:, 1]))
    return np.roll(pts, -start, axis=0)


def draw_work_area(bgr: np.ndarray, quad: Optional[np.ndarray],
                   found_now: bool = True) -> np.ndarray:
    """Outline the rectangle, or say it's missing. Draws in place."""
    h, w = bgr.shape[:2]
    if quad is not None:
        pts = np.round(quad).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(bgr, [pts], True, RECT_COLOUR, 2, cv2.LINE_AA)
        if not found_now:
            cv2.putText(bgr, 'white rectangle: holding last position',
                        (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 200, 255), 2, cv2.LINE_AA)
    else:
        txt = 'No white rectangle found - not looking for parts'
        (tw, th), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
        x, y = max(5, (w - tw) // 2), h // 2
        cv2.rectangle(bgr, (x - 8, y - th - 10), (x + tw + 8, y + 10),
                      (0, 0, 0), -1)
        cv2.putText(bgr, txt, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    MISSING_COLOUR, 2, cv2.LINE_AA)
    return bgr
