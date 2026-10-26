"""Classical computer-vision classifier for hex screws, hex bolts and washers.

Pure OpenCV/NumPy, no ROS imports, so it can be unit-tested and reused
outside ROS.

Two modes (parameter ``mode``):

mode = "shape" (default) - tuned on real footage of parts on lined paper
------------------------------------------------------------------------
* HEX SCREW - a long, thin part (length / width >= 3), e.g. socket-head
              cap screws lying on their side.
* HEX BOLT  - a compact hexagonal part, e.g. a (nyloc) hex nut, seen from
              the top or from the side. Its middle is solid metal / nylon.
* WASHER    - a compact round/oval ring. Through its big hole you see the
              paper, so its middle matches the background.
Segmentation: the paper's brightness is estimated locally (so shadows and
uneven light don't matter), the brightest colour channel is used (so blue
ruled lines disappear), and thin lines are erased by a small opening.

mode = "thread" - the original rules for hex-HEAD bolts and screws
------------------------------------------------------------------
1. Segment parts from the background (Otsu threshold, auto polarity).
2. For every part contour:
   * WASHER    - outline is close to a circle/ellipse AND it has a centre hole.
                 (A hex nut also has a hole, but its outline is a hexagon, so it
                 is rejected as "other".)
   * Elongated parts (seen from the side) are straightened with PCA, then the
     silhouette is scanned along its length:
       - the wide end is the hex head, the rest is the shank;
       - thread crests make the top and bottom edges of the silhouette
         "ripple". The fraction of the shank that ripples is measured.
     HEX SCREW   - shank threaded (almost) all the way to the head
                   (fully threaded hex cap screw / set screw).
     HEX BOLT    - shank only partly threaded, with a plain section under
                   the head.
   * A hexagonal blob with no hole is a hex head seen from the top. From that
     view a bolt and a screw look identical, so it is reported as
     "hex_head_top" rather than guessed.

Lay parts on their side for bolt/screw classification. Good lighting and a
plain, contrasting background matter far more than any parameter.
"""

from __future__ import annotations

from dataclasses import dataclass, field, fields, asdict
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

WASHER = 'washer'
HEX_BOLT = 'hex_bolt'
HEX_SCREW = 'hex_screw'
HEX_HEAD_TOP = 'hex_head_top'
OTHER = 'other'

TARGET_CLASSES = (HEX_SCREW, HEX_BOLT, WASHER)
ALL_CLASSES = (HEX_SCREW, HEX_BOLT, WASHER, HEX_HEAD_TOP, OTHER)

# BGR colours used for drawing
CLASS_COLOURS: Dict[str, Tuple[int, int, int]] = {
    HEX_SCREW: (255, 140, 0),     # blue-ish
    HEX_BOLT: (0, 200, 0),        # green
    WASHER: (0, 165, 255),        # orange
    HEX_HEAD_TOP: (200, 0, 200),  # magenta
    OTHER: (128, 128, 128),       # grey
}


@dataclass
class ClassifierParams:
    """Every field here is exposed as a ROS parameter by detector_node."""
    mode: str = 'shape'               # 'shape' | 'thread' (see module doc)
    # --- shape mode ---
    bg_window: float = 0.10           # how far around (fraction of the image
                                      # size) the paper brightness is judged.
                                      # Must be bigger than the biggest part
    shadow_screws: bool = True        # find screws whose shadow joins them
                                      # to other parts (by their metal core)
    paper_blank: bool = False         # blank very dark off-paper areas first
    nested_parts: bool = True         # also find parts inside a frame
    parts_off_frame: bool = False     # recover parts stuck to such a frame
    paper_only: bool = True           # ignore anything off the paper
                                      # (desk, cloth around the sheet)
    find_pale_washers: bool = True    # extra search for washers almost the
                                      # same colour as the paper (by their
                                      # double ring outline)
    pale_resolution: int = 800        # working size for that search
    bg_ignore_bright: bool = True     # also ignore parts brighter than the
                                      # paper (shiny zinc washers)
    bg_resolution: int = 160          # working size for the paper estimate
    bg_smooth: float = 3.0            # blur of the paper estimate (px at
                                      # that size)
    diff_thresh: int = 18             # how much darker/brighter than the
                                      # paper a pixel must be to be a part
    line_erase: int = 5               # erase lines thinner than this (px at
                                      # 1280 px image size; scales with size)
    thin_keep_diff: float = 90.0      # thinner than line_erase but this
                                      # dark: kept (thin screws)
    seam_width: int = 7               # also erase long straight lines up to
                                      # this thick (paper seams / sheet edges)
    min_area_frac: float = 0.0002     # parts smaller than this * image area
                                      # are ignored
    screw_min_aspect: float = 3.0     # length / width to count as a screw
    screw_max_aspect: float = 30.0
    screw_min_contrast: float = 55.0  # a screw is shiny/dark metal; paper
                                      # edges and shadows are much fainter
    screw_min_width: float = 8.0      # px at 1280 px image size
    screw_min_length: float = 0.05    # fraction of image size (64 px at 1280)
    screw_min_fill: float = 0.38      # a screw is straight: it fills much of
                                      # its bounding rectangle; a curved arc
                                      # of a shiny washer doesn't
    hole_max_diff: float = 14.0       # a washer's hole shows paper: pixels
                                      # this close to the paper colour
    hole_max_aspect: float = 3.0      # tilted washers have oval holes
    short_screw_min_aspect: float = 1.35  # stubby screws: this elongated,
    short_screw_min_end_ratio: float = 1.6  # and head this much wider
    nut_min_hexness: float = 0.02     # outline this hexagonal -> nut, even
                                      # with light through its hole
    hole_close: int = 5               # bridge ruled lines crossing a hole
    compact_max_aspect: float = 2.2   # nuts / washers are roughly round
    washer_center_max: float = 15.0   # middle no more different from the
                                      # paper than this -> washer, else nut
    split_touching: bool = True       # split parts that touch each other
    split_neck: float = 0.35          # how deep the neck between two
                                      # touching parts must be to split
    split_neck_screw: float = 0.6     # ...and when cutting a part off a
                                      # screw (deeper, so heads stay on)
    arc_merge_max_aspect: float = 2.2 # broken pieces are joined only if
                                      # together they make a round part...
    merge_max_growth: float = 1.2     # ...no more than this much longer
                                      # than the biggest piece
    # --- thread mode: segmentation ---
    blur_ksize: int = 1
    threshold_mode: str = 'otsu'      # 'otsu' | 'adaptive' | 'fixed'
    fixed_threshold: int = 100
    adaptive_block: int = 51
    adaptive_c: int = 10
    polarity: str = 'auto'            # 'auto' | 'dark_parts' | 'light_parts'
    morph_kernel: int = 0
    min_area: float = 600.0           # px^2, smaller blobs are ignored
    max_area_frac: float = 0.6        # ignore blobs bigger than this * image
    ignore_border: bool = True        # drop blobs touching the image edge
    # --- washer ---
    washer_min_hole_ratio: float = 0.04   # hole area / outer area
    washer_min_roundness: float = 0.90    # 1 = perfect ellipse
    washer_max_aspect: float = 1.6        # allows some perspective tilt
    # --- hex head seen from the top ---
    hex_min_roundness: float = 0.60
    # --- side-view bolts / screws ---
    elongated_min_aspect: float = 1.8
    head_min_ratio: float = 1.2           # head width / shank width
    edge_smooth: int = 3                  # px, outline smoothing
    thread_ripple_thresh: float = 0.009   # edge ripple RMS / shank width
    screw_min_thread_frac: float = 0.80   # >= this fraction -> hex screw
    bolt_min_thread_frac: float = 0.10    # below this -> no thread found
    # --- output ---
    min_score: float = 0.0                # hide detections scoring below this
    show_other: bool = False

    @classmethod
    def field_names(cls) -> List[str]:
        return [f.name for f in fields(cls)]

    def as_dict(self) -> dict:
        return asdict(self)


@dataclass
class Detection:
    label: str
    score: float
    bbox: Tuple[int, int, int, int]          # x, y, w, h
    contour: np.ndarray
    rotated_box: Optional[np.ndarray] = None  # 4x2 points for elongated parts
    info: Dict[str, float] = field(default_factory=dict)

    @property
    def center(self) -> Tuple[float, float]:
        x, y, w, h = self.bbox
        return x + w / 2.0, y + h / 2.0


def _odd(n: int) -> int:
    n = max(1, int(n))
    return n if n % 2 == 1 else n + 1


def _moving_average(a: np.ndarray, k: int) -> np.ndarray:
    k = max(1, min(int(k), len(a)))
    if k <= 1:
        return a.astype(np.float64)
    pad = k // 2
    padded = np.pad(a.astype(np.float64), (pad, k - 1 - pad), mode='edge')
    return np.convolve(padded, np.ones(k) / k, mode='valid')


class FastenerClassifier:
    def __init__(self, params: Optional[ClassifierParams] = None):
        self.params = params or ClassifierParams()
        self.last_mask: Optional[np.ndarray] = None
        self._exclude = None
        self._gray = None
        self._tex = None

    # ------------------------------------------------------------------ #
    # Segmentation
    # ------------------------------------------------------------------ #
    def segment(self, bgr: np.ndarray) -> np.ndarray:
        p = self.params
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
        if p.blur_ksize > 1:
            gray = cv2.GaussianBlur(gray, (_odd(p.blur_ksize),) * 2, 0)

        if p.polarity == 'auto':
            # the image border is assumed to be background
            border = np.concatenate([gray[0, :], gray[-1, :],
                                     gray[:, 0], gray[:, -1]])
            otsu_t, _ = cv2.threshold(gray, 0, 255,
                                      cv2.THRESH_BINARY | cv2.THRESH_OTSU)
            parts_dark = float(np.median(border)) > otsu_t
        else:
            parts_dark = p.polarity == 'dark_parts'

        ttype = cv2.THRESH_BINARY_INV if parts_dark else cv2.THRESH_BINARY
        if p.threshold_mode == 'adaptive':
            mask = cv2.adaptiveThreshold(gray, 255,
                                         cv2.ADAPTIVE_THRESH_GAUSSIAN_C, ttype,
                                         _odd(max(3, p.adaptive_block)),
                                         p.adaptive_c)
        elif p.threshold_mode == 'fixed':
            _, mask = cv2.threshold(gray, p.fixed_threshold, 255, ttype)
        else:
            _, mask = cv2.threshold(gray, 0, 255, ttype | cv2.THRESH_OTSU)

        if p.morph_kernel > 1:
            k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                          (_odd(p.morph_kernel),) * 2)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
        self.last_mask = mask
        return mask

    # ------------------------------------------------------------------ #
    # Main entry point
    # ------------------------------------------------------------------ #
    def detect(self, bgr: np.ndarray,
               exclude: Optional[np.ndarray] = None) -> List[Detection]:
        """exclude: optional mask (255 = ignore), e.g. where ArUco markers
        are, so a black marker square isn't taken for a nut."""
        if bgr.ndim == 2:
            bgr = cv2.cvtColor(bgr, cv2.COLOR_GRAY2BGR)
        self._exclude = exclude if exclude is not None and exclude.any() \
            else None
        if self._exclude is not None:
            bgr = self._paint_over(bgr, exclude)
        if self.params.mode == 'thread':
            dets = self._detect_thread(bgr)
        else:
            dets = self._detect_shape(bgr)
        if self.params.mode == 'thread':
            for d in dets:
                if d.label in (HEX_SCREW, HEX_BOLT) and \
                        d.rotated_box is not None and 'head' not in d.info:
                    head = self._screw_head(d.contour, metal_only=False)
                    if head is not None:
                        d.info['head'] = head
        if exclude is not None and exclude.any():
            h, w = exclude.shape[:2]
            def outside(d):
                cx, cy = d.center
                return exclude[min(h - 1, max(0, int(cy))),
                               min(w - 1, max(0, int(cx)))] == 0
            dets = [d for d in dets if outside(d)]
        return dets

    @staticmethod
    def _paint_over(bgr, exclude):
        """Fill excluded areas with the colour of the paper around them."""
        out = bgr.copy()
        n, lab = cv2.connectedComponents((exclude > 0).astype(np.uint8))
        k = np.ones((15, 15), np.uint8)
        for i in range(1, n):
            area = (lab == i).astype(np.uint8)
            ring = cv2.dilate(area, k) & (1 - area) & (exclude == 0)
            if ring.any():
                out[area > 0] = np.median(bgr[ring > 0], axis=0)
        return out

    # ------------------------------------------------------------------ #
    # Shape mode
    # ------------------------------------------------------------------ #
    def background_difference(self, bgr: np.ndarray) -> np.ndarray:
        """|pixel - local paper brightness| using the brightest channel.

        Blue (or any coloured) ruled lines are almost as bright as the paper
        in their brightest channel, so they mostly vanish. The paper
        brightness is found with a large morphological closing on a small
        copy, which ignores dark objects of any size and follows shadows.
        """
        b_, g_, r_ = cv2.split(bgr)
        v = cv2.max(cv2.max(b_, g_), r_)      # brightest channel (fast)
        h, w = v.shape
        res = float(self.params.bg_resolution)
        sc = min(1.0, res / max(h, w))
        small = cv2.resize(v, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA)
        kk = _odd(max(5, round(self.params.bg_window * res)))
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kk, kk))
        bg = cv2.morphologyEx(small, cv2.MORPH_CLOSE, k)   # drop dark parts
        if self.params.bg_ignore_bright:                  # and bright ones
            bg = cv2.morphologyEx(bg, cv2.MORPH_OPEN, k)
        # light smoothing only, so the step between two sheets of paper
        # of different brightness stays sharp
        bg = cv2.GaussianBlur(bg, (0, 0), self.params.bg_smooth)
        bg = cv2.resize(bg, (w, h), interpolation=cv2.INTER_LINEAR)
        return cv2.absdiff(bg, v)

    def _detect_shape(self, bgr: np.ndarray) -> List[Detection]:
        p = self.params
        h_img, w_img = bgr.shape[:2]
        size = max(h_img, w_img)
        diff = self.background_difference(bgr)
        self._gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
        gm = cv2.magnitude(cv2.Sobel(self._gray, cv2.CV_32F, 1, 0),
                           cv2.Sobel(self._gray, cv2.CV_32F, 0, 1))
        self._tex = cv2.boxFilter(gm, -1, (5, 5))

        mask = (diff > p.diff_thresh).astype(np.uint8) * 255
        er = _odd(round(p.line_erase * size / 1280.0))
        if er > 1:   # erase ruled lines and specks...
            raw = mask
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                    cv2.getStructuringElement(
                                        cv2.MORPH_ELLIPSE, (er, er)))
            # ...but keep thin things that are very dark (a thin screw on a
            # light pad); ruled lines are faint
            dark = ((diff > p.thin_keep_diff) & (raw > 0)).astype(np.uint8)
            dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN,
                                    np.ones((2, 2), np.uint8)) * 255
            thin = cv2.subtract(dark, mask)       # what the erasing removed
            n, lab, st, _ = cv2.connectedComponentsWithStats(thin, 8)
            long_len = p.screw_min_length * size  # only screw-long pieces
            for i in range(1, n):
                if max(st[i, cv2.CC_STAT_WIDTH],
                       st[i, cv2.CC_STAT_HEIGHT]) >= long_len:
                    mask[lab == i] = 255
        # erase long thin lines (paper seams, sheet edges) so a part lying
        # on one isn't joined to it
        kt = _odd(round(p.seam_width * size / 1280.0))
        if kt > 1:
            opened = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                      cv2.getStructuringElement(
                                          cv2.MORPH_ELLIPSE, (kt, kt)))
            thin = cv2.subtract(mask, opened)
            n, lab, st, _ = cv2.connectedComponentsWithStats(thin, 8)
            long_len = 0.1 * size
            for i in range(1, n):
                ext = max(st[i, cv2.CC_STAT_WIDTH], st[i, cv2.CC_STAT_HEIGHT])
                if ext >= long_len and \
                        st[i, cv2.CC_STAT_AREA] / ext <= kt:
                    mask[lab == i] = 0
        # anything off the paper (desk, the dark surround of a light pad)
        # is blanked first, so it can't swallow parts lying near the edge
        if p.paper_only and p.paper_blank:
            dark = self._dark_surround(bgr)
            if dark is not None:
                mask[dark > 0] = 0
        ck = _odd(size / 140.0)   # glue broken pieces of one part together
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE,
                                cv2.getStructuringElement(
                                    cv2.MORPH_ELLIPSE, (ck, ck)))
        self.last_mask = mask

        contours = self._outer_contours(mask) if p.nested_parts else \
            cv2.findContours(mask, cv2.RETR_EXTERNAL,
                             cv2.CHAIN_APPROX_NONE)[0]
        min_area = p.min_area_frac * h_img * w_img
        max_area = p.max_area_frac * h_img * w_img
        blobs = []
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < min_area * 0.3 or area > max_area:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            if w * h > 0.15 * h_img * w_img and \
                    area < 0.3 * cv2.contourArea(cv2.convexHull(cnt)):
                # a frame/edge round the paper, not a part - but a part may
                # be stuck to it: erase the thin frame, keep solid pieces
                for pc in (self._parts_off_frame(cnt, mask, size)
                           if p.parts_off_frame else []):
                    blobs.append({'cnt': pc, 'area': cv2.contourArea(pc),
                                  'box': cv2.boundingRect(pc),
                                  'border': False,
                                  'aspect': self._aspect(pc),
                                  'solidity': self._solidity(pc)})
                continue
            on_border = (x <= 1 or y <= 1 or x + w >= w_img - 1 or
                         y + h >= h_img - 1)
            if on_border:
                # something running off the edge (e.g. a paper seam) may
                # have a real part stuck to it: look again with a stricter
                # threshold that only metal passes, and keep what's clear
                # of the edge
                for pc in self._rescue_from_border(cnt, diff, (h_img, w_img),
                                                   er, size):
                    pa = cv2.contourArea(pc)
                    if pa >= min_area:
                        blobs.append({'cnt': pc, 'area': pa,
                                      'box': cv2.boundingRect(pc),
                                      'border': False,
                                      'aspect': self._aspect(pc),
                                      'solidity': self._solidity(pc)})
            pieces = [cnt]
            if p.split_touching and not on_border:
                pieces = self._split_touching(cnt, (x, y, w, h))
                if p.shadow_screws:
                    pieces = [q for pc in pieces
                              for q in self._split_by_metal(pc)]
            for pc in pieces:
                pa = cv2.contourArea(pc)
                if pa <= 0:
                    continue
                blobs.append({'cnt': pc, 'area': pa,
                              'box': cv2.boundingRect(pc),
                              'border': on_border,
                              'aspect': self._aspect(pc),
                              'solidity': self._solidity(pc)})

        blobs = self._merge_fragments(blobs, size)

        # washers: find the paper-coloured hole; if another part lies
        # against the washer, peel it off as its own piece
        extra = []
        for b in blobs:
            b['hole'] = None
            if b['border'] or b['area'] < min_area or \
                    b['aspect'] >= p.screw_min_aspect:
                continue
            hole = self._find_hole(b['cnt'], diff)
            if hole is None:
                continue
            b['hole'] = hole
            if b['solidity'] < 0.9 or b['aspect'] > 1.35:
                washer, others = self._peel_washer(b['cnt'], hole)
                if others:
                    b['cnt'] = washer
                    b['area'] = cv2.contourArea(washer)
                    b['aspect'] = self._aspect(washer)
                    for c in others:
                        extra.append({'cnt': c, 'area': cv2.contourArea(c),
                                      'box': cv2.boundingRect(c),
                                      'border': False, 'hole': None,
                                      'aspect': self._aspect(c),
                                      'solidity': self._solidity(c)})
        blobs += extra

        detections: List[Detection] = []
        for b in blobs:
            if b['area'] < min_area:
                continue
            if p.ignore_border and b['border']:
                continue
            det = self._classify_shape(b, diff)
            if det.label == OTHER and not p.show_other:
                continue
            if det.score < p.min_score:
                continue
            detections.append(det)
        detections = self._drop_overlaps(detections)
        if p.find_pale_washers:
            for det in self._find_pale_washers(bgr, diff, detections,
                                               min_area):
                if det.score >= p.min_score:
                    detections.append(det)
        if p.paper_only:
            paper = self.paper_region(bgr, self._exclude)
            if paper is not None:
                # pale washers (found by their rims only) must sit well
                # inside the sheet: patterned cloth can fake their rims
                k = _odd(0.08 * max(h_img, w_img))
                inner = cv2.erode(paper, cv2.getStructuringElement(
                    cv2.MORPH_ELLIPSE, (k, k)))
                def on_paper(d):
                    cx, cy = d.center
                    m = inner if d.info.get('pale') else paper
                    return m[min(h_img - 1, max(0, int(cy))),
                             min(w_img - 1, max(0, int(cx)))] > 0
                detections = [d for d in detections if on_paper(d)]
        return detections

    def _dark_surround(self, bgr):
        """Areas far darker than the paper, e.g. round a light pad (a
        shadow is never this dark), excluding the parts themselves."""
        h, w = bgr.shape[:2]
        sc = 160.0 / max(h, w)
        small = cv2.resize(bgr, None, fx=sc, fy=sc,
                           interpolation=cv2.INTER_AREA)
        v = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)[:, :, 2]
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        vb = cv2.morphologyEx(v, cv2.MORPH_CLOSE, k)      # ignore parts
        level = float(np.percentile(vb, 70))
        dark = (vb < 0.45 * level).astype(np.uint8)
        dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, k)
        n, lab, st, _ = cv2.connectedComponentsWithStats(dark, 4)
        keep = np.zeros_like(dark)
        for i in range(1, n):          # only big areas joined to the edge
            x, y, ww, hh, a = st[i]
            if a > 0.03 * dark.size and (x == 0 or y == 0 or
                                         x + ww >= dark.shape[1] or
                                         y + hh >= dark.shape[0]):
                keep[lab == i] = 1
        if not keep.any():
            return None
        return cv2.resize(keep * 255, (w, h), interpolation=cv2.INTER_NEAREST)

    def paper_region(self, bgr, exclude=None, margin=True):
        """The sheet(s) of paper: the big bright, colourless area (holes
        filled in, so parts and markers lying on it count as inside).
        None if no clear sheet is found - then nothing is filtered."""
        h, w = bgr.shape[:2]
        sc = 160.0 / max(h, w)
        small = cv2.resize(bgr, None, fx=sc, fy=sc,
                           interpolation=cv2.INTER_AREA)
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        v = hsv[:, :, 2]
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        vb = cv2.morphologyEx(v, cv2.MORPH_CLOSE, k)       # ignore parts
        sat = cv2.medianBlur(hsv[:, :, 1], 5)
        level = float(np.percentile(vb, 70))
        cand = ((vb > 0.7 * level) & (sat < 60)).astype(np.uint8)
        if exclude is not None:          # markers lie on the paper too
            ex = cv2.resize(exclude, (cand.shape[1], cand.shape[0]),
                            interpolation=cv2.INTER_NEAREST)
            cand[ex > 0] = 1
        cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, k)
        n, lab, st, _ = cv2.connectedComponentsWithStats(cand, 4)
        if n < 2:
            return None
        big = [i for i in range(1, n)
               if st[i, cv2.CC_STAT_AREA] > 0.08 * cand.size]
        if not big:
            return None
        reg = np.isin(lab, big).astype(np.uint8)
        cs, _ = cv2.findContours(reg, cv2.RETR_EXTERNAL,
                                 cv2.CHAIN_APPROX_SIMPLE)
        filled = np.zeros_like(reg)
        cv2.drawContours(filled, cs, -1, 1, -1)        # fill holes
        if filled.sum() < 0.2 * filled.size:
            return None
        # a small margin, so parts right at the paper's edge still count
        if margin:
            filled = cv2.dilate(filled, cv2.getStructuringElement(
                cv2.MORPH_ELLIPSE, (9, 9)))
        return cv2.resize(filled * 255, (w, h),
                          interpolation=cv2.INTER_NEAREST)

    @staticmethod
    def _drop_overlaps(dets):
        """One part reported twice (e.g. a nut's bright face and its
        outline): when two nuts/washers overlap mostly, keep the bigger."""
        compact = [d for d in dets if d.label in (HEX_BOLT, WASHER)]
        rest = [d for d in dets if d.label not in (HEX_BOLT, WASHER)]
        compact.sort(key=lambda d: -d.bbox[2] * d.bbox[3])
        kept = []
        for d in compact:
            x, y, w, h = d.bbox
            dup = False
            for k in kept:
                kx, ky, kw, kh = k.bbox
                ix = max(0, min(x + w, kx + kw) - max(x, kx))
                iy = max(0, min(y + h, ky + kh) - max(y, ky))
                if ix * iy > 0.5 * min(w * h, kw * kh):
                    dup = True
                    if d.label == WASHER and 'hole' in d.info:
                        k.label = WASHER     # trust a visible hole
                    break
            if not dup:
                kept.append(d)
        return rest + kept

    def _find_pale_washers(self, bgr, diff, existing, min_area):
        """Washers that are nearly paper-coloured don't stand out, but
        their outline does: a dark rim round the outside and another round
        the hole. Look for circles with both rims and paper in the middle."""
        h_img, w_img = bgr.shape[:2]
        sc = min(1.0, float(self.params.pale_resolution) / max(h_img, w_img))
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        if sc < 1.0:
            gray = cv2.resize(gray, None, fx=sc, fy=sc,
                              interpolation=cv2.INTER_AREA)
        gray = cv2.GaussianBlur(gray, (3, 3), 0)
        r_min = max(5, int(np.sqrt(min_area / np.pi) * sc))
        r_max = max(r_min + 2, int(0.08 * max(gray.shape)))
        try:
            circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT_ALT, 1.5,
                                       minDist=r_min * 2, param1=60,
                                       param2=0.75, minRadius=r_min,
                                       maxRadius=r_max)
        except cv2.error:
            circles = None
        if circles is None:
            return []
        gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0)
        gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1)
        mag = cv2.magnitude(gx, gy)
        g_thr = max(25.0, float(np.percentile(mag, 90)))
        gh, gw = gray.shape
        out = []
        for cx, cy, r in circles.reshape(-1, 3):
            # skip anything already found
            X, Y, R = cx / sc, cy / sc, r / sc
            if X - R < 2 or Y - R < 2 or X + R > w_img - 2 or \
                    Y + R > h_img - 2:
                continue
            if any(cv2.pointPolygonTest(d.contour, (float(X), float(Y)),
                                        True) > -R * 0.5 for d in existing):
                continue
            if any(np.hypot(X - o.center[0], Y - o.center[1]) < R
                   for o in out):
                continue
            ang = np.linspace(0, 2 * np.pi, 48, endpoint=False)
            def support(rad, width=2):
                best = np.zeros(len(ang), bool)
                for dr in range(-width, width + 1):
                    xs = np.clip((cx + (rad + dr) * np.cos(ang)).astype(int),
                                 0, gw - 1)
                    ys = np.clip((cy + (rad + dr) * np.sin(ang)).astype(int),
                                 0, gh - 1)
                    best |= mag[ys, xs] > g_thr
                return float(best.mean())
            outer = support(r)
            if outer < 0.7:
                continue
            # the hole's rim: the best ring between 25 % and 65 % of r
            inner_r, inner = 0.0, 0.0
            for rr in np.linspace(0.25 * r, 0.65 * r, 9):
                sup = support(rr, 1)
                if sup > inner:
                    inner_r, inner = rr, sup
            if inner < 0.6 or inner_r < 2:
                continue
            # paper in the hole: as bright as the paper just outside
            def ring_mean(r0, r1):
                m = np.zeros(gray.shape, np.uint8)
                cv2.circle(m, (int(cx), int(cy)), int(r1), 255, -1)
                if r0 > 0:
                    cv2.circle(m, (int(cx), int(cy)), int(r0), 0, -1)
                v = gray[m > 0]
                return float(np.median(v)) if v.size else 0.0
            hole = ring_mean(0, max(1.0, inner_r * 0.6))
            paper = ring_mean(r * 1.25, r * 1.6)
            if abs(hole - paper) > 18:
                continue
            area = np.pi * R * R
            if area < min_area:
                continue
            cnt = cv2.ellipse2Poly((int(X), int(Y)), (int(R), int(R)), 0,
                                   0, 360, 10).reshape(-1, 1, 2)
            score = float(np.clip(0.5 + 0.25 * outer + 0.25 * inner, 0, 1))
            # a nut lit from behind also shows two rims: check its outline
            if self._hexness(cnt) >= self.params.nut_min_hexness:
                out.append(Detection(HEX_BOLT, score, cv2.boundingRect(cnt),
                                     cnt, info={'area': float(area),
                                                'reason': 'hexagonal outline'}))
                continue
            out.append(Detection(WASHER, score, cv2.boundingRect(cnt), cnt,
                                 info={'area': float(area), 'pale': 1.0,
                                       'rim': outer, 'hole_rim': inner}))
        return out

    def _parts_off_frame(self, cnt, mask, size):
        h_img, w_img = mask.shape[:2]
        x, y, w, h = cv2.boundingRect(cnt)
        sub = mask[y:y + h, x:x + w]
        n, lab = cv2.connectedComponents(sub, 8)
        px, py = cnt[0][0]
        L = lab[py - y, px - x]
        if L == 0:
            return []
        frame = (lab == L).astype(np.uint8) * 255
        k = _odd(0.012 * size)
        solid = cv2.morphologyEx(frame, cv2.MORPH_OPEN,
                                 cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                                           (k, k)))
        out = []
        cs, _ = cv2.findContours(solid, cv2.RETR_EXTERNAL,
                                 cv2.CHAIN_APPROX_NONE)
        mg = 0.02 * size
        min_a = self.params.min_area_frac * h_img * w_img
        for c in cs:
            bx, by, bw, bh = cv2.boundingRect(c)
            gx, gy = bx + x, by + y
            if gx <= mg or gy <= mg or gx + bw >= w_img - mg or \
                    gy + bh >= h_img - mg:
                continue
            if cv2.contourArea(c) >= min_a and \
                    bw * bh < 0.02 * h_img * w_img:
                out.append(c + (x, y))
        return out

    @staticmethod
    def _outer_contours(mask):
        """Outlines of every separate shape, including shapes lying inside
        another one's hole - e.g. parts on a light pad, where the dark
        surround forms a frame round the whole picture. (Shapes at even
        depth in the outline tree: frame=0, its hole=1, parts=2, ...)"""
        cs, hier = cv2.findContours(mask, cv2.RETR_TREE,
                                    cv2.CHAIN_APPROX_NONE)
        if hier is None:
            return []
        hier = hier[0]
        out = []
        for i, c in enumerate(cs):
            depth, j = 0, hier[i][3]
            while j != -1:
                depth += 1
                j = hier[j][3]
            if depth % 2 == 0:
                out.append(c)
        return out

    def _rescue_from_border(self, cnt, diff, shape, er, size):
        p = self.params
        h_img, w_img = shape
        x, y, w, h = cv2.boundingRect(cnt)
        if w * h > 0.25 * h_img * w_img:      # the desk / a whole sheet
            return []
        F = np.zeros((h, w), np.uint8)
        cv2.drawContours(F, [cnt - (x, y)], -1, 255, -1)
        d = diff[y:y + h, x:x + w]
        strong = ((d > 2 * p.diff_thresh) & (F > 0)).astype(np.uint8) * 255
        # seams can be as dark as metal but are narrow: remove anything
        # thinner than about 12 px (at 1280 px image size)
        kw = _odd(round(13 * size / 1280.0))
        strong = cv2.morphologyEx(strong, cv2.MORPH_OPEN,
                                  cv2.getStructuringElement(
                                      cv2.MORPH_ELLIPSE, (kw, kw)))
        ck = _odd(size / 140.0)
        strong = cv2.morphologyEx(strong, cv2.MORPH_CLOSE,
                                  cv2.getStructuringElement(
                                      cv2.MORPH_ELLIPSE, (ck, ck)))
        out = []
        cs, _ = cv2.findContours(strong, cv2.RETR_EXTERNAL,
                                 cv2.CHAIN_APPROX_NONE)
        for c in cs:
            bx, by, bw, bh = cv2.boundingRect(c)
            gx, gy = bx + x, by + y
            mg = 0.04 * size          # well clear of the edge: a part cut
            if gx <= mg or gy <= mg or gx + bw >= w_img - mg or \
                    gy + bh >= h_img - mg:   # off by the frame isn't rescued
                continue
            out.append(c + (x, y))
        return out

    @staticmethod
    def _aspect(cnt) -> float:
        rw, rh = cv2.minAreaRect(cnt)[1]
        return max(rw, rh) / max(1.0, min(rw, rh))

    def _long_enough(self, cnt) -> bool:
        size = max(self._gray.shape) if self._gray is not None else 1280
        return max(cv2.minAreaRect(cnt)[1]) >= \
            self.params.screw_min_length * size

    @staticmethod
    def _straight(cnt) -> float:
        """How much of its bounding rectangle a shape fills (1 = straight
        bar, low = curved arc)."""
        rw, rh = cv2.minAreaRect(cnt)[1]
        return float(cv2.contourArea(cnt) / max(1.0, rw * rh))

    @staticmethod
    def _solidity(cnt) -> float:
        ha = cv2.contourArea(cv2.convexHull(cnt))
        return float(cv2.contourArea(cnt) / ha) if ha > 0 else 0.0

    def _split_touching(self, cnt, box):
        """Split one blob into several parts where it narrows sharply.

        The blob is filled (so a washer's hole doesn't count), then its
        distance-to-edge map is computed: every part has a "peak" in its
        middle. Two touching parts give two peaks joined by a low "neck".
        A peak is kept as its own part when the neck is lower than its
        height by at least split_neck (35 % by default). A screw's shank is
        the same width all along, so it has no neck and stays whole.
        """
        p = self.params
        x, y, w, h = box
        pad = 2
        m = np.zeros((h + 2 * pad, w + 2 * pad), np.uint8)
        cv2.drawContours(m, [cnt - (x - pad, y - pad)], -1, 255, -1)
        if self._solidity(cnt) > 0.92:          # convex: a single part
            return [cnt]
        if self._aspect(cnt) >= p.screw_min_aspect and \
                self._solidity(cnt) > 0.7 and \
                self._straight(cnt) >= 0.45:        # a lone straight screw
            return [cnt]
        D = cv2.distanceTransform(m, cv2.DIST_L2, 5)
        dmax = float(D.max())
        if dmax < 3:
            return [cnt]
        frac = p.split_neck
        min_h = max(2.5, 0.15 * dmax)
        step = max(0.5, dmax / 24.0)
        alive, kept = [], []                    # regions: [height, (r, c)]
        lvl = dmax
        while lvl > 0.5:
            n, lab = cv2.connectedComponents((D >= lvl).astype(np.uint8), 8)
            groups = {}
            for r in alive:
                groups.setdefault(int(lab[r[1]]), []).append(r)
            for L in range(1, n):
                if L not in groups:              # a new peak appears
                    sel = lab == L
                    idx = np.argmax(np.where(sel, D, -1))
                    rc = np.unravel_index(idx, D.shape)
                    r = [float(D[rc]), rc]
                    alive.append(r)
                    groups[L] = [r]
            for rs in groups.values():
                if len(rs) < 2:
                    continue
                rs.sort(key=lambda r: -r[0])
                for r in rs[1:]:                 # lower peaks meet the top one
                    alive.remove(r)
                    if r[0] >= min_h and (r[0] - lvl) >= frac * r[0]:
                        # deep neck: separate part. Remember how deep.
                        kept.append(r + [(r[0] - lvl) / r[0]])
            lvl -= step
        kept += [r + [1.0] for r in alive]
        if len(kept) < 2:
            return [cnt]
        # grow each part outward from its centre, level by level (from the
        # middle of the parts towards their edges), so the neck between two
        # parts becomes the border between them
        labels = np.zeros(m.shape, np.int32)
        for i, kr in enumerate(kept):
            hgt, rc = kr[0], kr[1]
            core = (D >= 0.75 * hgt).astype(np.uint8)
            n, lab = cv2.connectedComponents(core, 8)
            labels[(lab == lab[rc]) & (lab > 0)] = i + 1
        k3 = np.ones((3, 3), np.uint8)
        for lvl in list(np.arange(dmax, 0, -step)) + [0.0]:
            free = ((D >= lvl) & (labels == 0) & (m > 0))
            for _ in range(200):
                if not free.any():
                    break
                grew = False
                for i in range(len(kept)):
                    g = cv2.dilate((labels == i + 1).astype(np.uint8), k3) \
                        .astype(bool) & free
                    if g.any():
                        labels[g] = i + 1
                        free &= ~g
                        grew = True
                if not grew:
                    break
        out, necks = [], []
        for i in range(len(kept)):
            part = ((labels == i + 1) & (m > 0)).astype(np.uint8) * 255
            cs, _ = cv2.findContours(part, cv2.RETR_EXTERNAL,
                                     cv2.CHAIN_APPROX_NONE)
            if cs:
                c = max(cs, key=cv2.contourArea)
                out.append(c + (x - pad, y - pad))
                necks.append(kept[i][2])
        if len(out) < 2:
            return [cnt]
        # cutting a long part off something is only allowed across a really
        # narrow join: a screw's head joins its shank fairly smoothly (it
        # must stay whole), a nut lying against a screw joins it narrowly
        n_long = sum(self._aspect(c) >= p.screw_min_aspect for c in out)
        if n_long >= 2:
            return [cnt]             # never cut one screw into two
        if n_long == 1:
            if any(nk < p.split_neck_screw for c, nk in zip(out, necks)
                   if self._aspect(c) < p.screw_min_aspect):
                return [cnt]
            # and the long piece must really be a screw: long enough, and
            # much longer than what's cut off it (not a sliver of a washer)
            lp = [c for c in out if self._aspect(c) >= p.screw_min_aspect][0]
            llen = max(cv2.minAreaRect(lp)[1])
            if not self._long_enough(lp) or any(
                    llen < 1.5 * max(cv2.minAreaRect(c)[1])
                    for c in out if c is not lp):
                return [cnt]
            # a screw's own head is only ~1.5x the shank's width; a nut
            # lying against it is much wider. Don't cut heads off.
            sw = min(cv2.minAreaRect(lp)[1])
            if any(min(cv2.minAreaRect(c)[1]) < 2.2 * sw
                   for c in out if c is not lp):
                return [cnt]
        return out

    def _is_complete(self, b) -> bool:
        """A piece that already looks like a whole nut or washer: compact,
        round-ish and solid."""
        return (b['aspect'] < 1.5 and b['solidity'] > 0.85)

    def _merge_fragments(self, blobs, size):
        """A shiny washer can fall apart into broken arcs. Join pieces back
        together when both are clearly incomplete (arcs or odd shapes) and
        together they form one round part. A complete part (a whole nut or
        washer) is never joined to anything."""
        p = self.params
        max_piece = 0.03 * size * size
        cand, others = [], []
        for b in blobs:
            # screws are never joined to anything
            is_screw = b['aspect'] >= p.screw_min_aspect and \
                self._long_enough(b['cnt']) and \
                self._straight(b['cnt']) >= 0.3
            (cand if not b['border'] and b['area'] < max_piece and
             not is_screw else others).append(b)
        def extent(c):
            return max(cv2.minAreaRect(c)[1])
        for b in cand:
            b['extent'] = extent(b['cnt'])
        grow = size * 0.01
        changed = True
        while changed and len(cand) > 1:
            changed = False
            for i in range(len(cand)):
                for j in range(i + 1, len(cand)):
                    a, b = cand[i], cand[j]
                    ca, cb = self._is_complete(a), self._is_complete(b)
                    if ca and cb:
                        continue                 # two whole parts: never
                    # a broken piece may join a whole part only if it hugs
                    # it (barely makes it longer); two broken pieces may
                    # join if together they're not much bigger
                    growth = p.merge_max_growth if not (ca or cb) else 1.15
                    if ca or cb:
                        whole, frag = (a, b) if ca else (b, a)
                        if frag['area'] > 0.35 * whole['area']:
                            continue         # not a small broken-off bit
                    if not self._boxes_touch(a['box'], b['box'], grow):
                        continue
                    cnt = np.vstack([a['cnt'], b['cnt']])
                    hull = cv2.convexHull(cnt)
                    asp = self._aspect(hull)
                    if asp > p.arc_merge_max_aspect:
                        continue                 # wouldn't make a round part
                    # pieces of ONE broken part join up to about the size
                    # of its biggest piece; separate neighbouring parts
                    # would make something much bigger
                    ext = extent(hull)
                    if ext > growth * max(a['extent'], b['extent']):
                        continue
                    ha = cv2.contourArea(hull)
                    area = a['area'] + b['area']
                    cand[i] = {
                        'cnt': hull, 'area': area,
                        'box': cv2.boundingRect(hull), 'border': False,
                        'aspect': asp, 'extent': ext,
                        'solidity': area / ha if ha > 0 else 0.0}
                    del cand[j]
                    changed = True
                    break
                if changed:
                    break
        return others + cand

    @staticmethod
    def _boxes_touch(a, b, grow) -> bool:
        ax, ay, aw, ah = a
        bx, by, bw, bh = b
        return not (ax + aw + grow < bx or bx + bw + grow < ax or
                    ay + ah + grow < by or by + bh + grow < ay)

    @staticmethod
    def _center_difference(diff, hull, frac=0.3) -> float:
        """Median background difference in the middle of a part
        (an ellipse 30 % the size of the part's outline)."""
        if len(hull) < 5:
            return 255.0
        (cx, cy), (a, b), ang = cv2.fitEllipse(hull)
        m = np.zeros(diff.shape, np.uint8)
        cv2.ellipse(m, ((cx, cy), (max(2.0, a * frac), max(2.0, b * frac)),
                        ang), 255, -1)
        vals = diff[m > 0]
        return float(np.median(vals)) if vals.size else 255.0

    @staticmethod
    def _filled(cnt):
        x, y, w, h = cv2.boundingRect(cnt)
        m = np.zeros((h, w), np.uint8)
        cv2.drawContours(m, [cnt - (x, y)], -1, 255, -1)
        return m, (x, y)

    def _find_hole(self, cnt, diff):
        """Look for a washer hole: a patch inside the part, away from its
        edge, where the paper shows through. Returns the hole's contour in
        image coordinates, or None."""
        p = self.params
        F, (x, y) = self._filled(cnt)
        h, w = F.shape
        if h < 8 or w < 8:
            return None
        inner = cv2.erode(F, cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                                       (5, 5)))
        d = diff[y:y + h, x:x + w]
        low = ((d < p.hole_max_diff) & (inner > 0)).astype(np.uint8) * 255
        low = cv2.morphologyEx(low, cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
        # a ruled line crossing the hole would split it: close small gaps
        if p.hole_close > 1:
            low = cv2.morphologyEx(low, cv2.MORPH_CLOSE,
                                   cv2.getStructuringElement(
                                       cv2.MORPH_ELLIPSE,
                                       (p.hole_close, p.hole_close))) & inner
        cs, _ = cv2.findContours(low, cv2.RETR_EXTERNAL,
                                 cv2.CHAIN_APPROX_NONE)
        best, best_a = None, 0.0
        area = float(cv2.countNonZero(F))
        for c in cs:
            a = cv2.contourArea(c)
            if a < max(6.0, 0.03 * area):
                continue
            # the hole must be enclosed by metal, not touch the outline
            # tilted washers have oval holes, up to about 3 : 1
            if self._solidity(c) < 0.6 or self._aspect(c) > p.hole_max_aspect:
                continue
            # the whole hole must be paper. A nyloc nut's white nylon ring
            # looks like paper too, but it has a dark hole in its middle
            hm = np.zeros_like(low)
            cv2.drawContours(hm, [c], -1, 255, -1)
            if np.mean(d[hm > 0] < p.hole_max_diff) < 0.8:
                continue
            if a > best_a:
                best, best_a = c, a
        return None if best is None else best + (x, y)

    def _peel_washer(self, cnt, hole):
        """A washer with another part lying against it: keep the washer
        (a ring around its hole) and return the rest as separate pieces."""
        F, (x, y) = self._filled(cnt)
        hole_l = hole - (x, y)
        if len(hole_l) < 5:
            return cnt, []
        (cx, cy), (ha, hb), ang = cv2.fitEllipse(hole_l)
        r_in = max(1.0, (ha + hb) / 4.0)
        h, w = F.shape
        pts, dists = [], []
        for t in np.linspace(0, 2 * np.pi, 72, endpoint=False):
            dx, dy = np.cos(t), np.sin(t)
            r = r_in * 0.5
            while True:
                px, py = int(round(cx + dx * r)), int(round(cy + dy * r))
                if px < 0 or py < 0 or px >= w or py >= h:
                    break
                if r > r_in and F[py, px] == 0:
                    break
                r += 1.0
            pts.append((cx + dx * r, cy + dy * r))
            dists.append(r)
        dists = np.array(dists)
        # directions running into the other part go much further: drop
        # them and fit the washer's outer edge to the rest
        keep = dists <= np.median(dists) * 1.25
        if keep.sum() < 12:
            return cnt, []
        ell = cv2.fitEllipse(np.array(pts, np.float32)[keep])
        (ex, ey), (ea, eb), eang = ell
        if min(ea, eb) < 2 * r_in:
            return cnt, []
        W = np.zeros_like(F)
        cv2.ellipse(W, ((ex, ey), (ea * 1.05, eb * 1.05), eang), 255, -1)
        W = W & F
        rest = cv2.subtract(F, cv2.dilate(W, np.ones((3, 3), np.uint8)))
        rest = cv2.morphologyEx(rest, cv2.MORPH_OPEN,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                                          (5, 5)))
        wa = float(cv2.countNonZero(W))
        others = []
        cs, _ = cv2.findContours(rest, cv2.RETR_EXTERNAL,
                                 cv2.CHAIN_APPROX_NONE)
        for c in cs:
            # keep only what looks like a part of its own (e.g. a nut):
            # compact and solid - not a sliver of the washer's own rim
            ca, sol = cv2.contourArea(c), self._solidity(c)
            if ca >= 0.12 * wa and \
                    self._aspect(c) <= self.params.compact_max_aspect and \
                    (sol >= 0.75 or (ca >= 0.25 * wa and sol >= 0.6)) \
                    or (ca >= 0.15 * wa and                # a screw lying
                        self._aspect(c) >= self.params.screw_min_aspect and
                        self._straight(c) >= self.params.screw_min_fill and
                        self._long_enough(c)):
                others.append(c + (x, y))
        if not others:
            return cnt, []
        wc, _ = cv2.findContours(W, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not wc:
            return cnt, []
        washer = max(wc, key=cv2.contourArea) + (x, y)
        return washer, others

    def _classify_shape(self, b, diff) -> Detection:
        p = self.params
        cnt = b['cnt']
        hull = cv2.convexHull(cnt)
        bbox = cv2.boundingRect(hull)
        aspect = self._aspect(hull)
        info = {'area': float(b['area']), 'aspect': float(aspect)}
        draw = hull

        if p.screw_min_aspect <= aspect <= p.screw_max_aspect:
            F, (x, y) = self._filled(cnt)
            vals = diff[y:y + F.shape[0], x:x + F.shape[1]][F > 0]
            contrast = float(np.percentile(vals, 90)) if vals.size else 0.0
            info['contrast'] = contrast
            if contrast < p.screw_min_contrast:
                info['reason'] = 'too faint for metal (paper edge/shadow)'
                return Detection(OTHER, 0.2, bbox, draw, info=info)
            rw, rh = cv2.minAreaRect(cnt)[1]
            size = max(diff.shape[:2])
            if min(rw, rh) < p.screw_min_width * size / 1280.0:
                info['reason'] = 'too thin for a screw (line/seam)'
                return Detection(OTHER, 0.2, bbox, draw, info=info)
            fill = b['area'] / max(1.0, rw * rh)
            info['fill'] = fill
            if fill < p.screw_min_fill:
                info['reason'] = 'curved (piece of a washer?)'
                return Detection(OTHER, 0.2, bbox, draw, info=info)
            if not self._long_enough(cnt):
                info['reason'] = 'too short for a screw'
                return Detection(OTHER, 0.2, bbox, draw, info=info)
            score = float(np.clip(0.6 + 0.4 * (aspect - p.screw_min_aspect)
                                  / 3.0, 0.0, 1.0))
            box = cv2.boxPoints(cv2.minAreaRect(cnt)).astype(np.int32)
            head = self._screw_head(cnt)
            if head is not None:
                info['head'] = head
            return Detection(HEX_SCREW, score, bbox, draw, box, info)

        # a short screw (pan head, short wood screw) is too stubby for the
        # length test, but one end (head) is clearly wider than the other
        # (tip); a nut or washer is the same at both ends
        if b.get('hole') is None and \
                p.short_screw_min_aspect <= aspect < p.screw_min_aspect:
            ratio, head = self._end_ratio(cnt)
            info['end_ratio'] = ratio
            # the stubbier it is, the clearer the head must be
            need = p.short_screw_min_end_ratio if aspect >= 1.7 else \
                p.short_screw_min_end_ratio + 0.3
            if ratio >= need and \
                    self._hexness(cnt) < p.nut_min_hexness:
                info['reason'] = 'short screw (head wider than tip)'
                if head is not None:
                    info['head'] = head
                box = cv2.boxPoints(cv2.minAreaRect(cnt)).astype(np.int32)
                return Detection(HEX_SCREW, 0.65, bbox, draw, box, info)

        if b.get('hole') is not None:
            info['hole'] = 1.0
            info['center_diff'] = self._center_difference(diff, hull)
            # lit from behind (light pad), a nut's hole shows light too.
            # A nut's outline is a hexagon, a washer's is round
            h6 = self._hexness(cnt)
            info['hexness'] = h6
            if h6 >= p.nut_min_hexness and self._solidity(cnt) >= 0.88:
                info['reason'] = 'hexagonal outline'
                return Detection(HEX_BOLT, float(np.clip(0.5 + 8 * h6, 0, 1)),
                                 bbox, draw, info=info)
            return Detection(WASHER, 0.95, bbox, draw, info=info)

        if aspect <= p.compact_max_aspect:
            c = self._center_difference(diff, hull)
            info['center_diff'] = c
            thr = max(1e-6, p.washer_center_max)
            if c <= thr:
                h6 = self._hexness(cnt)
                info['hexness'] = h6
                if h6 >= p.nut_min_hexness and self._solidity(cnt) >= 0.88:
                    info['reason'] = 'hexagonal outline'
                    return Detection(HEX_BOLT,
                                     float(np.clip(0.5 + 8 * h6, 0, 1)),
                                     bbox, draw, info=info)
                score = float(np.clip(1.0 - 0.5 * c / thr, 0.0, 1.0))
                return Detection(WASHER, score, bbox, draw, info=info)
            score = float(np.clip(0.5 + 0.5 * (c - thr) / (3 * thr),
                                  0.0, 1.0))
            return Detection(HEX_BOLT, score, bbox, draw, info=info)

        # a screw with its shadow beside it looks too wide. Look only at
        # the clearly-metal pixels (fine detail / shine); a smooth shadow
        # has none, so the screw's own long thin core shows through
        if self._gray is not None and aspect >= 1.8:
            core = self._metal_core(cnt)
            if core is not None:
                c_asp = self._aspect(core)
                c_len = max(cv2.minAreaRect(core)[1])
                if c_asp >= p.screw_min_aspect + 0.5 and \
                        c_len >= 0.55 * max(cv2.minAreaRect(cnt)[1]):
                    info['aspect'] = float(c_asp)
                    info['reason'] = 'screw found inside its shadow'
                    box = cv2.boxPoints(cv2.minAreaRect(core)) \
                        .astype(np.int32)
                    # (threads are full of detail, so the core alone can
                    # look widest at the thread end; measure the whole blob
                    # with the smooth shadow left out instead)
                    head = self._screw_head(cnt)
                    if head is not None:
                        info['head'] = head
                    return Detection(HEX_SCREW, 0.7,
                                     cv2.boundingRect(core),
                                     cv2.convexHull(core), box, info)
        info['reason'] = 'neither long nor compact'
        return Detection(OTHER, 0.2, bbox, draw, info=info)

    def _split_by_metal(self, cnt):
        """A screw whose shadow joins it to other parts makes one wide,
        irregular blob. If the clearly-metal pixels inside contain a long
        thin piece (the screw), replace the blob by its metal pieces."""
        p = self.params
        if self._solidity(cnt) > 0.82 or \
                self._aspect(cnt) >= p.screw_min_aspect:
            return [cnt]
        pieces = self._metal_pieces(cnt)
        if not pieces:
            return [cnt]
        # a screw with a nut at its end can still be one metal piece:
        # take the fat parts (nuts) off the thin part (the screw)
        more = []
        for c in pieces:
            more += self._thin_fat_split(c)
        pieces = more
        ext = max(cv2.minAreaRect(cnt)[1])
        long_ones = [c for c in pieces
                     if self._aspect(c) >= p.screw_min_aspect and
                     self._straight(c) >= 0.3 and
                     self._long_enough(c) and
                     max(cv2.minAreaRect(c)[1]) >= 0.5 * ext]
        if not long_ones:
            return [cnt]
        min_a = 0.03 * cv2.contourArea(cnt)
        return [c for c in pieces if cv2.contourArea(c) >= min_a]

    def _thin_fat_split(self, c):
        p = self.params
        if self._aspect(c) >= p.screw_min_aspect + 0.5:
            return [c]
        F, (x, y) = self._filled(c)
        if F.shape[0] < 6 or F.shape[1] < 6:
            return [c]
        F = cv2.copyMakeBorder(F, 2, 2, 2, 2, cv2.BORDER_CONSTANT, value=0)
        x, y = x - 2, y - 2
        D = cv2.distanceTransform(F, cv2.DIST_L2, 5)
        ridge = (D >= cv2.dilate(D, np.ones((3, 3), np.uint8))) & (D > 1)
        if not ridge.any():
            return [c]
        half = float(np.median(D[ridge]))             # half the thin width
        if not np.isfinite(half) or half > 0.25 * max(F.shape):
            return [c]
        k = _odd(2 * half * 1.6 + 1)
        se = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        fat = cv2.morphologyEx(F, cv2.MORPH_OPEN, se)
        fa, ta = cv2.countNonZero(fat), cv2.countNonZero(F)
        if fa < 0.08 * ta or fa > 0.8 * ta:
            return [c]
        thin = cv2.subtract(F, cv2.dilate(fat, np.ones((5, 5), np.uint8)))
        thin = cv2.morphologyEx(thin, cv2.MORPH_OPEN, np.ones((3, 3),
                                                              np.uint8))
        out = []
        for part in (fat, thin):
            cs, _ = cv2.findContours(part, cv2.RETR_EXTERNAL,
                                     cv2.CHAIN_APPROX_NONE)
            out += [q + (x, y) for q in cs if cv2.contourArea(q) > 20]
        # (0.3: a shank cut out of a blob is a bit ragged; washer arcs
        # are well below that)
        if not any(self._aspect(q) >= p.screw_min_aspect and
                   self._straight(q) >= 0.3 and
                   self._long_enough(q) for q in out):
            return [c]               # no screw came out of it: leave it
        return out

    def _metal_pieces(self, cnt):
        F, (x, y) = self._filled(cnt)
        h, w = F.shape
        tex = self._tex[y:y + h, x:x + w]
        core = ((tex > 45) & (F > 0)).astype(np.uint8) * 255
        size = max(self._gray.shape)
        k = _odd(round(5 * size / 1280.0))
        core = cv2.morphologyEx(core, cv2.MORPH_OPEN,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                                          (k, k)))
        core = cv2.morphologyEx(core, cv2.MORPH_CLOSE,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                                          (2 * k + 1,) * 2))
        cs, _ = cv2.findContours(core, cv2.RETR_EXTERNAL,
                                 cv2.CHAIN_APPROX_NONE)
        return [c + (x, y) for c in cs]

    def _end_ratio(self, cnt):
        """Width of the wider end / width of the narrower end, and the
        wider end's middle point (the head of a screw)."""
        F, (x, y) = self._filled(cnt)
        ys, xs = np.nonzero(F)
        if len(xs) < 30:
            return 1.0, None
        pts = np.stack([xs, ys], 1).astype(np.float64)
        c = pts - pts.mean(axis=0)
        evals, evecs = np.linalg.eigh(c.T @ c)
        axis = evecs[:, np.argmax(evals)]
        perp = np.array([-axis[1], axis[0]])
        u, v = c @ axis, c @ perp
        lo, hi = u.min(), u.max()
        if hi - lo < 10:
            return 1.0, None
        nb = 10
        bins = np.clip(((u - lo) / (hi - lo) * nb).astype(int), 0, nb - 1)
        width = np.zeros(nb)
        for b in range(nb):
            vb = v[bins == b]
            if vb.size:
                width[b] = np.percentile(vb, 95) - np.percentile(vb, 5)
        a, b_ = width[:2].mean(), width[-2:].mean()
        ratio = float(max(a, b_) / max(1.0, min(a, b_)))
        end = (u <= lo + 0.15 * (hi - lo)) if a > b_ else \
            (u >= hi - 0.15 * (hi - lo))
        hx, hy = pts[end].mean(axis=0)
        return ratio, [float(hx + x), float(hy + y)]

    def _screw_head(self, cnt, metal_only=True):
        """Where the screw's head is: the wider end. Width is measured
        across the screw at each point along it; with metal_only, smooth
        shadow next to the screw is left out of the measurement.
        Returns [x, y] (image pixels) or None if both ends look alike."""
        F, (x, y) = self._filled(cnt)
        if metal_only and self._tex is not None:
            h, w = F.shape
            tex = (self._tex[y:y + h, x:x + w] > 30).astype(np.uint8)
            k = max(3, _odd(round(min(cv2.minAreaRect(cnt)[1]) * 0.4)))
            tex = cv2.dilate(tex, cv2.getStructuringElement(
                cv2.MORPH_ELLIPSE, (k, k)))
            G = F & (tex * 255)
            if cv2.countNonZero(G) > 0.4 * cv2.countNonZero(F):
                F = G
        ys, xs = np.nonzero(F)
        if len(xs) < 20:
            return None
        pts = np.stack([xs, ys], 1).astype(np.float64)
        mean = pts.mean(axis=0)
        c = pts - mean
        evals, evecs = np.linalg.eigh(c.T @ c)
        axis = evecs[:, np.argmax(evals)]
        perp = np.array([-axis[1], axis[0]])
        u, v = c @ axis, c @ perp
        lo, hi = u.min(), u.max()
        if hi - lo < 10:
            return None
        nb = 20
        bins = np.clip(((u - lo) / (hi - lo) * nb).astype(int), 0, nb - 1)
        width = np.zeros(nb)
        for b in range(nb):
            vb = v[bins == b]
            if vb.size:
                width[b] = np.percentile(vb, 95) - np.percentile(vb, 5)
        a, b_ = width[:3].mean(), width[-3:].mean()
        if max(a, b_) < 1.1 * min(a, b_):
            return None                      # can't tell which end
        end = (u <= lo + 0.1 * (hi - lo)) if a > b_ else \
            (u >= hi - 0.1 * (hi - lo))
        hx, hy = pts[end].mean(axis=0)
        return [float(hx + x), float(hy + y)]

    def _hexness(self, cnt) -> float:
        """Hexagon score; small parts are re-traced on an enlarged,
        smoothed copy of the image so pixel steps don't hide the corners."""
        x, y, w, h = cv2.boundingRect(cnt)
        if self._gray is not None and min(w, h) < 48:
            pad = 4
            H, W = self._gray.shape
            x0, y0 = max(0, x - pad), max(0, y - pad)
            x1, y1 = min(W, x + w + pad), min(H, y + h + pad)
            g = self._gray[y0:y1, x0:x1].astype(np.uint8)
            k = 4
            big = cv2.resize(g, None, fx=k, fy=k,
                             interpolation=cv2.INTER_CUBIC)
            big = cv2.GaussianBlur(big, (0, 0), k * 0.6)
            F, (fx, fy) = self._filled(cnt)
            m = np.zeros(g.shape, np.uint8)
            m[fy - y0:fy - y0 + F.shape[0], fx - x0:fx - x0 + F.shape[1]] = F
            m = cv2.resize(cv2.dilate(m, np.ones((3, 3), np.uint8)),
                           (big.shape[1], big.shape[0]),
                           interpolation=cv2.INTER_NEAREST)
            vals = big[m > 0]
            if vals.size > 50:
                t, _ = cv2.threshold(vals.reshape(-1, 1), 0, 255,
                                     cv2.THRESH_BINARY + cv2.THRESH_OTSU)
                part = ((big < t) & (m > 0)).astype(np.uint8) * 255 \
                    if np.mean(big[m > 0]) < np.mean(big) else \
                    ((big > t) & (m > 0)).astype(np.uint8) * 255
                cs, _ = cv2.findContours(part, cv2.RETR_EXTERNAL,
                                         cv2.CHAIN_APPROX_NONE)
                if cs:
                    c = max(cs, key=cv2.contourArea)
                    if cv2.contourArea(c) > 0.5 * k * k * \
                            cv2.contourArea(cnt):
                        return self._hexness_of(c)
        return self._hexness_of(cnt)

    @staticmethod
    def _hexness_of(cnt, n_ang=180) -> float:
        """How clearly the outline is a hexagon: the strength of a six-fold
        in-and-out pattern in its radius (0 for a circle). Tilt is undone
        first by fitting an ellipse. Returns 0 unless six-fold is the
        strongest pattern, so lumpy outlines don't count."""
        pts = cnt.reshape(-1, 2).astype(np.float64)
        hull = cv2.convexHull(cnt)
        if len(pts) < 24 or len(hull) < 5:
            return 0.0
        (cx, cy), (a, b), ang = cv2.fitEllipse(hull)
        if min(a, b) < 8:
            return 0.0                      # too small to see corners
        t = np.deg2rad(ang)
        c, s = np.cos(t), np.sin(t)
        q = pts - (cx, cy)
        x = (q[:, 0] * c + q[:, 1] * s) / (a / 2)
        y = (-q[:, 0] * s + q[:, 1] * c) / (b / 2)
        th, r = np.arctan2(y, x), np.hypot(x, y)
        o = np.argsort(th)
        grid = np.linspace(-np.pi, np.pi, n_ang, endpoint=False)
        rr = np.interp(grid, th[o], r[o], period=2 * np.pi)
        rr = rr / rr.mean()
        spec = np.abs(np.fft.rfft(rr - 1.0)) / n_ang * 2
        others = np.r_[spec[3:6], spec[7:11]]
        if spec[6] < 1.3 * others.max():
            return 0.0
        return float(spec[6])

    def _metal_core(self, cnt):
        F, (x, y) = self._filled(cnt)
        h, w = F.shape
        tex = self._tex[y:y + h, x:x + w]
        core = ((tex > 45) & (F > 0)).astype(np.uint8) * 255
        size = max(self._gray.shape)
        k = _odd(round(5 * size / 1280.0))
        core = cv2.morphologyEx(core, cv2.MORPH_OPEN,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                                          (k, k)))
        core = cv2.morphologyEx(core, cv2.MORPH_CLOSE,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                                          (2 * k + 1,) * 2))
        cs, _ = cv2.findContours(core, cv2.RETR_EXTERNAL,
                                 cv2.CHAIN_APPROX_NONE)
        if not cs:
            return None
        c = max(cs, key=cv2.contourArea)
        if cv2.contourArea(c) < 0.15 * cv2.countNonZero(F):
            return None
        return c + (x, y)

    # ------------------------------------------------------------------ #
    # Thread mode
    # ------------------------------------------------------------------ #
    def _detect_thread(self, bgr: np.ndarray) -> List[Detection]:
        p = self.params
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        mask = self.segment(bgr)
        h_img, w_img = mask.shape[:2]
        max_area = p.max_area_frac * h_img * w_img

        contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP,
                                               cv2.CHAIN_APPROX_NONE)
        if hierarchy is None:
            return []
        hierarchy = hierarchy[0]

        detections: List[Detection] = []
        for i, cnt in enumerate(contours):
            if hierarchy[i][3] != -1:      # a hole, handled with its parent
                continue
            area = cv2.contourArea(cnt)
            if area < p.min_area or area > max_area:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            if p.ignore_border and (x <= 1 or y <= 1 or
                                    x + w >= w_img - 1 or y + h >= h_img - 1):
                continue

            holes = []
            child = hierarchy[i][2]
            while child != -1:
                holes.append(contours[child])
                child = hierarchy[child][0]
            hole_area = max((cv2.contourArea(c) for c in holes), default=0.0)

            det = self._classify(gray, cnt, area, hole_area)
            if det.label == OTHER and not p.show_other:
                continue
            if det.score < p.min_score:
                continue
            detections.append(det)
        return detections

    # ------------------------------------------------------------------ #
    # Per-contour classification
    # ------------------------------------------------------------------ #
    @staticmethod
    def _roundness(cnt: np.ndarray) -> Tuple[float, float]:
        """Fit an ellipse; return (roundness, aspect).

        roundness = 1 - normalised RMS distance of contour points from the
        fitted ellipse. ~0.97+ for circles/ellipses, ~0.93 for hexagons,
        lower for anything else.
        """
        if len(cnt) < 5:
            return 0.0, 99.0
        (cx, cy), (a, b), ang = cv2.fitEllipse(cnt)
        a, b = a / 2.0, b / 2.0
        if a <= 0 or b <= 0:
            return 0.0, 99.0
        t = np.deg2rad(ang)
        pts = cnt.reshape(-1, 2).astype(np.float64) - (cx, cy)
        xr = pts[:, 0] * np.cos(t) + pts[:, 1] * np.sin(t)
        yr = -pts[:, 0] * np.sin(t) + pts[:, 1] * np.cos(t)
        r = np.sqrt((xr / a) ** 2 + (yr / b) ** 2)   # == 1 on the ellipse
        rms = float(np.sqrt(np.mean((r - 1.0) ** 2)))
        aspect = max(a, b) / max(1e-6, min(a, b))
        return max(0.0, 1.0 - rms * 6.0), aspect

    def _classify(self, gray, cnt, area, hole_area) -> Detection:
        p = self.params
        bbox = cv2.boundingRect(cnt)
        rect = cv2.minAreaRect(cnt)
        rw, rh = rect[1]
        aspect = max(rw, rh) / max(1.0, min(rw, rh))
        roundness, ell_aspect = self._roundness(cnt)
        hole_ratio = hole_area / max(area + hole_area, 1.0)
        info = {'area': float(area), 'aspect': float(aspect),
                'roundness': float(roundness), 'hole_ratio': float(hole_ratio)}

        # ---------------- washer ----------------
        if hole_ratio >= p.washer_min_hole_ratio:
            if roundness >= p.washer_min_roundness and \
                    ell_aspect <= p.washer_max_aspect:
                score = float(np.clip(
                    0.5 + 0.5 * (roundness - p.washer_min_roundness) /
                    max(1e-6, 1.0 - p.washer_min_roundness), 0.0, 1.0))
                return Detection(WASHER, score, bbox, cnt, info=info)
            info['reason'] = 'hole but not round (nut?)'
            return Detection(OTHER, 0.3, bbox, cnt, info=info)

        # ---------------- elongated: side view ----------------
        if aspect >= p.elongated_min_aspect:
            return self._classify_side_view(gray, cnt, bbox, rect, info)

        # ---------------- compact, no hole: hex head from top ----------------
        approx = cv2.approxPolyDP(cnt, 0.03 * cv2.arcLength(cnt, True), True)
        info['vertices'] = float(len(approx))
        if 5 <= len(approx) <= 7 and roundness >= p.hex_min_roundness:
            return Detection(HEX_HEAD_TOP, 0.5, bbox, cnt, info=info)
        return Detection(OTHER, 0.2, bbox, cnt, info=info)

    # ------------------------------------------------------------------ #
    @staticmethod
    def _edge_profiles(cnt: np.ndarray, smooth: int = 3
                       ) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """Project contour points onto the part's principal axes (floating
        point, no re-rasterising) and return the two long edges as
        perpendicular offsets sampled every 1 px along the axis.
        """
        pts = cnt.reshape(-1, 2).astype(np.float64)
        if len(pts) < 20:
            return None
        if smooth > 1:   # soften the pixel staircase along the outline
            k = int(smooth)
            pad = np.concatenate([pts[-k:], pts, pts[:k]])
            ker = np.ones(k) / k
            pts = np.stack([np.convolve(pad[:, i], ker, 'same')[k:-k]
                            for i in range(2)], 1)
        mean = pts.mean(axis=0)
        c = pts - mean
        evals, evecs = np.linalg.eigh(c.T @ c)
        axis = evecs[:, np.argmax(evals)]
        perp = np.array([-axis[1], axis[0]])
        u = c @ axis
        v = c @ perp
        bins = np.floor(u - u.min()).astype(int)
        L = int(bins.max()) + 1
        idx = np.arange(L)
        # bin each edge separately (points above / below the axis) so a bin
        # that happens to hold points from only one edge can't corrupt the
        # other edge
        top = np.full(L, np.inf)
        bot = np.full(L, -np.inf)
        up, dn = v < 0, v >= 0
        np.minimum.at(top, bins[up], v[up])
        np.maximum.at(bot, bins[dn], v[dn])
        ok_t, ok_b = np.isfinite(top), np.isfinite(bot)
        if ok_t.sum() < 10 or ok_b.sum() < 10:
            return None
        top = np.interp(idx, idx[ok_t], top[ok_t])
        bot = np.interp(idx, idx[ok_b], bot[ok_b])
        return top, bot

    def _classify_side_view(self, gray, cnt, bbox, rect, info) -> Detection:
        p = self.params
        box = cv2.boxPoints(rect).astype(np.int32)
        prof = self._edge_profiles(cnt, p.edge_smooth)
        if prof is None or len(prof[0]) < 20:
            return Detection(OTHER, 0.1, bbox, cnt, box, info)
        top, bot = prof
        L = len(top)
        width = bot - top

        # head = wider end -> put it on the left
        q = max(3, L // 5)
        if width[:q].mean() < width[-q:].mean():
            top, bot, width = top[::-1], bot[::-1], width[::-1]

        shank_w = float(np.median(width[int(L * 0.4):]))
        head_w = float(width[:max(3, int(L * 0.3))].max())
        head_ratio = head_w / max(1.0, shank_w)
        info['head_ratio'] = head_ratio
        info['shank_width_px'] = shank_w
        if head_ratio < p.head_min_ratio or shank_w < 4:
            info['reason'] = 'no distinct head'
            return Detection(OTHER, 0.2, bbox, cnt, box, info)

        # end of head: first column after the max where width drops to shank
        head_peak = int(np.argmax(width[:max(3, int(L * 0.3))]))
        cut = (head_w + shank_w) / 2.0
        below = np.nonzero(width[head_peak:] < cut)[0]
        head_end = head_peak + (int(below[0]) if len(below) else 0)
        # skip the fillet under the head and the chamfered tip
        start = head_end + max(2, int(0.15 * shank_w))
        stop = L - max(2, int(0.3 * shank_w))
        if stop - start < max(10, shank_w):
            info['reason'] = 'shank too short'
            return Detection(OTHER, 0.2, bbox, cnt, box, info)

        # thread crests make each edge ripple with ~pitch period
        k = _odd(max(5, int(0.6 * shank_w)))
        ripple = np.zeros(stop - start)
        for edge in (top[start:stop], bot[start:stop]):
            hf = edge - _moving_average(edge, k)
            ripple += np.sqrt(_moving_average(hf ** 2, k))
        ripple = ripple / 2.0 / shank_w
        threaded = ripple > p.thread_ripple_thresh
        # tidy: close small gaps / remove specks
        threaded = _moving_average(threaded.astype(float), k) > 0.5
        thread_frac = float(threaded.mean())
        info['thread_frac'] = thread_frac
        info['ripple_mean'] = float(ripple.mean())

        if thread_frac >= p.screw_min_thread_frac:
            label = HEX_SCREW
            score = 0.6 + 0.4 * min(1.0, (thread_frac - p.screw_min_thread_frac)
                                    / max(1e-6, 1 - p.screw_min_thread_frac))
        elif thread_frac >= p.bolt_min_thread_frac:
            label = HEX_BOLT
            score = 0.6 + 0.4 * min(1.0, (p.screw_min_thread_frac - thread_frac)
                                    / max(1e-6, p.screw_min_thread_frac))
        else:
            label = HEX_BOLT
            score = 0.4
            info['reason'] = 'no thread visible'
        return Detection(label, float(score), bbox, cnt, box, info)


# ---------------------------------------------------------------------- #
# Drawing helper
# ---------------------------------------------------------------------- #
def draw_detections(bgr: np.ndarray, detections: List[Detection],
                    show_contours: bool = True) -> np.ndarray:
    out = bgr.copy()
    for d in detections:
        col = CLASS_COLOURS.get(d.label, (255, 255, 255))
        if show_contours:
            cv2.drawContours(out, [d.contour], -1, col, 2)
        if d.rotated_box is not None:
            cv2.polylines(out, [d.rotated_box.reshape(-1, 1, 2)], True, col, 1)
        x, y, w, h = d.bbox
        text = f'{d.label} {d.score:.2f}'
        if 'thread_frac' in d.info:
            text += f' t={d.info["thread_frac"]:.2f}'
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        ty = max(th + 4, y - 4)
        cv2.rectangle(out, (x, ty - th - 4), (x + tw + 4, ty + 2), col, -1)
        cv2.putText(out, text, (x + 2, ty - 2), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 0, 0), 1, cv2.LINE_AA)
    # yellow dots on screw heads, drawn last so labels never cover them
    r = max(5, int(round(max(out.shape[:2]) * 0.007)))
    for d in detections:
        if 'head' in d.info:
            hx, hy = (int(round(v)) for v in d.info['head'])
            cv2.circle(out, (hx, hy), r + 2, (0, 0, 0), -1, cv2.LINE_AA)
            cv2.circle(out, (hx, hy), r, (0, 255, 255), -1, cv2.LINE_AA)
    counts: Dict[str, int] = {}
    for d in detections:
        counts[d.label] = counts.get(d.label, 0) + 1
    y0 = 20
    for name in TARGET_CLASSES:
        cv2.putText(out, f'{name}: {counts.get(name, 0)}', (10, y0),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, CLASS_COLOURS[name], 2,
                    cv2.LINE_AA)
        y0 += 22
    return out


class CountSmoother:
    """Steady counts: the most common count of each part over the last N
    checks, so one bad frame doesn't make the numbers flicker."""

    def __init__(self, n: int = 5):
        from collections import deque
        self.n = max(1, int(n))
        self.hist = deque(maxlen=self.n)

    def reset(self):
        self.hist.clear()

    def set_n(self, n: int):
        from collections import deque
        n = max(1, int(n))
        if n != self.n:
            self.n = n
            self.hist = deque(self.hist, maxlen=n)

    def update(self, counts: Dict[str, int]) -> Dict[str, int]:
        from collections import Counter
        self.hist.append(dict(counts))
        out = {}
        for k in counts:
            # most common value; ties go to the most recent value
            c = Counter(h.get(k, 0) for h in self.hist)
            best = max(c.values())
            for h in reversed(self.hist):
                if c[h.get(k, 0)] == best:
                    out[k] = h.get(k, 0)
                    break
        return out
