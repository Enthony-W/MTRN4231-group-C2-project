"""ArUco marker detection (OpenCV's built-in cv2.aruco).

* Works with the new API (OpenCV >= 4.7, cv2.aruco.ArucoDetector) and the
  old one (cv2.aruco.detectMarkers).
* dictionary = one of DICTIONARIES below, or 'auto' to try the common ones
  (one more family per check, so it stays fast) and stick with whichever
  finds markers. Auto can take a few checks to find markers the first time.
* Optional 3D pose: give the printed marker's side length in metres and the
  camera's focal length / centre (from a calibration). Without a
  calibration a rough guess is used and the pose is marked "approximate".
* marker_mask() returns the area covered by markers, so the fastener
  detector can ignore it (a black marker square would otherwise look like
  a nut).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

DICTIONARIES = [
    'DICT_4X4_50', 'DICT_4X4_100', 'DICT_4X4_250', 'DICT_4X4_1000',
    'DICT_5X5_50', 'DICT_5X5_100', 'DICT_5X5_250', 'DICT_5X5_1000',
    'DICT_6X6_50', 'DICT_6X6_100', 'DICT_6X6_250', 'DICT_6X6_1000',
    'DICT_7X7_50', 'DICT_7X7_100', 'DICT_7X7_250', 'DICT_7X7_1000',
    'DICT_ARUCO_ORIGINAL',
    'DICT_APRILTAG_16h5', 'DICT_APRILTAG_25h9', 'DICT_APRILTAG_36h10',
    'DICT_APRILTAG_36h11',
]
# tried in this order by 'auto' (the biggest set of each size, so any id fits)
AUTO_ORDER = ['DICT_4X4_1000', 'DICT_5X5_1000', 'DICT_6X6_1000',
              'DICT_7X7_1000', 'DICT_ARUCO_ORIGINAL', 'DICT_APRILTAG_36h11']

MARKER_COLOUR = (255, 0, 255)      # BGR magenta


def aruco_available() -> bool:
    return hasattr(cv2, 'aruco')


@dataclass
class Marker:
    id: int
    corners: np.ndarray                 # 4 x 2, clockwise from top-left
    dictionary: str
    rvec: Optional[np.ndarray] = None   # rotation (Rodrigues), camera frame
    tvec: Optional[np.ndarray] = None   # position in metres, camera frame
    approximate_pose: bool = False

    @property
    def center(self) -> Tuple[float, float]:
        c = self.corners.mean(axis=0)
        return float(c[0]), float(c[1])

    @property
    def side_px(self) -> float:
        c = self.corners
        return float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4])
                              for i in range(4)]))

    @property
    def angle_deg(self) -> float:
        """In-image rotation: direction of the marker's top edge."""
        d = self.corners[1] - self.corners[0]
        return float(np.degrees(np.arctan2(d[1], d[0])))

    def to_dict(self) -> dict:
        out = {'id': int(self.id), 'dictionary': self.dictionary,
               'center': [round(v, 1) for v in self.center],
               'corners': [[round(float(x), 1), round(float(y), 1)]
                           for x, y in self.corners],
               'side_px': round(self.side_px, 1),
               'angle_deg': round(self.angle_deg, 1) + 0.0}   # no "-0" 
        if self.tvec is not None:
            out['position_m'] = [round(float(v), 4) for v in self.tvec]
            out['rotation_rvec'] = [round(float(v), 4) for v in self.rvec]
            out['distance_m'] = round(float(np.linalg.norm(self.tvec)), 4)
            out['approximate_pose'] = self.approximate_pose
        return out


@dataclass
class ArucoParams:
    enabled: bool = True
    dictionary: str = 'auto'
    marker_length_m: float = 0.0     # printed side length; 0 = no 3D pose
    fx: float = 0.0                  # camera calibration (pixels); 0 = guess
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0
    mask_margin: float = 0.15        # grow the masked area by this * side


class ArucoDetector:
    def __init__(self, params: Optional[ArucoParams] = None):
        self.params = params or ArucoParams()
        self._detectors: Dict[str, object] = {}
        self._auto_choice: Optional[str] = None
        self._rotate = 0

    # -------------------------------------------------------------- #
    def _detector(self, name: str):
        if name in self._detectors:
            return self._detectors[name]
        ar = cv2.aruco
        d = ar.getPredefinedDictionary(getattr(ar, name))
        if hasattr(ar, 'DetectorParameters'):
            prm = ar.DetectorParameters()
        else:                                   # very old OpenCV
            prm = ar.DetectorParameters_create()
        if hasattr(ar, 'CORNER_REFINE_SUBPIX'):
            prm.cornerRefinementMethod = ar.CORNER_REFINE_SUBPIX
        if hasattr(ar, 'ArucoDetector'):
            det = ('new', ar.ArucoDetector(d, prm))
        else:
            det = ('old', (d, prm))
        self._detectors[name] = det
        return det

    def _detect_with(self, gray, name) -> List[Marker]:
        kind, det = self._detector(name)
        if kind == 'new':
            corners, ids, _ = det.detectMarkers(gray)
        else:
            d, prm = det
            corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=prm)
        out = []
        if ids is not None:
            for c, i in zip(corners, ids.reshape(-1)):
                out.append(Marker(int(i), c.reshape(4, 2).astype(np.float32),
                                  name))
        return out

    def detect(self, bgr: np.ndarray) -> List[Marker]:
        p = self.params
        if not p.enabled or not aruco_available():
            return []
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 \
            else bgr
        if p.dictionary != 'auto':
            if p.dictionary not in DICTIONARIES or \
                    not hasattr(cv2.aruco, p.dictionary):
                return []
            markers = self._detect_with(gray, p.dictionary)
        else:
            # auto: try the family that worked last time, plus ONE other
            # family per check (rotating), so each check stays fast
            names = [n for n in AUTO_ORDER if hasattr(cv2.aruco, n)]
            tries = []
            if self._auto_choice:
                tries.append(self._auto_choice)
            if names:
                nxt = names[self._rotate % len(names)]
                self._rotate += 1
                if nxt not in tries:
                    tries.append(nxt)
            markers = []
            for name in tries:
                markers = self._detect_with(gray, name)
                if markers:
                    self._auto_choice = name
                    break
        if p.marker_length_m > 0:
            for m in markers:
                self._estimate_pose(m, gray.shape)
        return markers

    def _estimate_pose(self, m: Marker, shape):
        p = self.params
        h, w = shape[:2]
        approx = p.fx <= 0 or p.fy <= 0
        fx = p.fx if p.fx > 0 else float(max(w, h))   # ~ 53 deg field of view
        fy = p.fy if p.fy > 0 else fx
        cx = p.cx if p.cx > 0 else w / 2.0
        cy = p.cy if p.cy > 0 else h / 2.0
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], np.float64)
        s = p.marker_length_m / 2.0
        obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]],
                       np.float64)
        flag = getattr(cv2, 'SOLVEPNP_IPPE_SQUARE', cv2.SOLVEPNP_ITERATIVE)
        ok, rvec, tvec = cv2.solvePnP(obj, m.corners.astype(np.float64), K,
                                      np.zeros(5), flags=flag)
        if ok:
            m.rvec, m.tvec = rvec.reshape(3), tvec.reshape(3)
            m.approximate_pose = approx

    # -------------------------------------------------------------- #
    def marker_mask(self, shape, markers: List[Marker]) -> np.ndarray:
        """255 where a marker (plus its white border) is."""
        mask = np.zeros(shape[:2], np.uint8)
        for m in markers:
            c = m.corners
            ctr = c.mean(axis=0)
            grown = ctr + (c - ctr) * (1.0 + 2 * self.params.mask_margin)
            cv2.fillConvexPoly(mask, np.round(grown).astype(np.int32), 255)
        return mask


def draw_markers(bgr: np.ndarray, markers: List[Marker]) -> np.ndarray:
    out = bgr
    for m in markers:
        pts = np.round(m.corners).astype(np.int32)
        cv2.polylines(out, [pts.reshape(-1, 1, 2)], True, MARKER_COLOUR, 2,
                      cv2.LINE_AA)
        cv2.circle(out, tuple(pts[0]), 4, (0, 0, 255), -1)   # top-left corner
        x, y = np.int32(m.center)
        text = f'ArUco {m.id}'
        if m.tvec is not None:
            text += f' {np.linalg.norm(m.tvec) * 100:.0f}cm'
            if m.approximate_pose:
                text += '~'
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cv2.rectangle(out, (x - tw // 2 - 2, y - th - 4),
                      (x + tw // 2 + 2, y + 3), MARKER_COLOUR, -1)
        cv2.putText(out, text, (x - tw // 2, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return out
