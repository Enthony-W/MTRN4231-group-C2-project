"""Per-camera locating jobs (no ROS / Qt - testable).

TrayLocator  (camera 2): reference markers on the table -> table
             calibration; tablet markers 0-3 -> tray origin (marker 0) and
             angle in the GLOBAL frame; white area -> its global centre.

PartLocator  (camera 1): tablet markers 0-3 -> every part's TRAY-LOCAL mm,
             then GLOBAL mm using camera 2's tray pose, and ONE target
             (screws -> bolts -> washers).

`param(name)` returns the current value of a setting, so settings can
change while running.
"""
from __future__ import annotations

import time
from typing import Callable, Optional

import cv2
import numpy as np

from .coordinates import (CentreFilter, GlobalMapper, TargetSelector,
                          TrayMarkers, TrayPose, TrayPoseFilter, apply_h,
                          base_marker_refs, full_quad, marker_centre,
                          spacing_from_centres, tray_marker_centres,
                          local_h_from_markers, parse_ids, parse_ref_markers,
                          pieces_from_detections, remaining_counts,
                          tray_pose_from_markers)

AXIS_X = (0, 0, 255)       # BGR red   - local x
AXIS_Y = (0, 200, 0)       # BGR green - local y
TARGET = (0, 255, 255)     # BGR yellow
REF = (255, 128, 0)        # BGR blue  - table reference markers
FRAME = (255, 255, 0)      # BGR cyan  - tray marker rectangle


def _txt(img, text, org, col=(255, 255, 255), scale=0.6, th=2):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0),
                th + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, col, th,
                cv2.LINE_AA)


def _arrow(img, p0, p1, col, label):
    p0 = tuple(int(round(v)) for v in p0)
    p1 = tuple(int(round(v)) for v in p1)
    cv2.arrowedLine(img, p0, p1, col, 3, cv2.LINE_AA, tipLength=0.15)
    _txt(img, label, (p1[0] + 6, p1[1] + 6), col, 0.7)


def base_marker_id_from(param) -> Optional[int]:
    """The robot-base marker id, or None when base_marker_id < 0 (then the
    ref_markers list is used instead)."""
    try:
        mid = int(param('base_marker_id'))
    except Exception:   # parameter not declared / not a number
        return None
    return mid if mid >= 0 else None


def ref_markers_from(param):
    """(refs, image_axes_id). Raises ValueError on a bad ref_markers."""
    base = base_marker_id_from(param)
    if base is not None:
        return base_marker_refs(base), base
    return parse_ref_markers(str(param('ref_markers'))), None


def tray_markers_from(param, measured=None) -> TrayMarkers:
    """Raises ValueError with a readable message if the settings are off.

    measured = (dx, dy) spacing measured by camera 2. Used for any spacing
    left at 0 in the config, so the tray needn't be measured by hand."""
    ids = parse_ids(param('tray_marker_ids'))
    dx = float(param('tray_marker_spacing_x_mm'))
    dy = float(param('tray_marker_spacing_y_mm'))
    if measured is not None:
        mdx, mdy = measured
        if dx <= 0 and mdx:
            dx = float(mdx)
        if dy <= 0 and mdy:
            dy = float(mdy)
    if dx <= 0 or dy <= 0:
        raise ValueError('tray marker spacing unknown: camera 2 measures it '
                         'once it sees markers 0-3 (or set '
                         'tray_marker_spacing_x_mm / _y_mm in the config)')
    return TrayMarkers(ids, dx, dy, float(param('tray_marker_size_mm')))


def _draw_frame(img, H_local_to_px, tm: TrayMarkers, label_origin=True):
    L, W = tm.dx, tm.dy
    rect = apply_h(H_local_to_px, [(0, 0), (L, 0), (L, W), (0, W)])
    cv2.polylines(img, [np.round(rect).astype(np.int32).reshape(-1, 1, 2)],
                  True, FRAME, 2, cv2.LINE_AA)
    o = rect[0]
    _arrow(img, o, apply_h(H_local_to_px, [(min(80, L * .3), 0)])[0],
           AXIS_X, 'x')
    _arrow(img, o, apply_h(H_local_to_px, [(0, min(80, W * .3))])[0],
           AXIS_Y, 'y')
    if label_origin:
        _txt(img, '(0,0)', (int(o[0]) + 8, int(o[1]) + 22), (255, 255, 255),
             0.55)


class TrayLocator:
    def __init__(self, param: Callable[[str], object]):
        self.param = param
        self._ref_text = None
        self.mapper = GlobalMapper({}, 0.0)
        self.filter = TrayPoseFilter()
        self.centre_filter = CentreFilter()
        self.pose: Optional[TrayPose] = None
        self.tm: Optional[TrayMarkers] = None
        self.quad_px = None
        self._refs_seen = []
        self.centres = {}          # tray marker id -> global mm (smoothed)
        self._centres_px = {}      # tray marker id -> camera 2 pixel
        self.measured_spacing = (None, None)
        self.status = 'starting'

    def reset(self):
        self.filter.reset()
        self.centre_filter.reset()
        self.pose = None
        self.quad_px = None
        self.centres, self._centres_px = {}, {}
        self.measured_spacing = (None, None)

    def _measure_centres(self, markers, H):
        """Global centre of each tray marker 0-3 seen by camera 2, and the
        spacing between them (perspective is removed by the table
        calibration, so the warped quadrilateral in the picture becomes a
        true-size rectangle in mm)."""
        try:
            ids = parse_ids(self.param('tray_marker_ids'))
        except ValueError:
            return
        seen = {int(m.id): m for m in markers}
        self._centres_px = {i: marker_centre(seen[i].corners)
                            for i in ids if i in seen}
        if H is None:
            return
        self.centres = dict(self.centre_filter.update(
            tray_marker_centres(markers, ids, H)))
        # spacing from markers seen NOW (smoothed centres), else keep last
        now = {i: self.centres[i] for i in self._centres_px}
        dx, dy = spacing_from_centres(now, ids)
        old_dx, old_dy = self.measured_spacing
        self.measured_spacing = (dx if dx else old_dx, dy if dy else old_dy)

    def _sync_refs(self):
        key = (base_marker_id_from(self.param), str(self.param('ref_markers')))
        if key != self._ref_text:
            try:
                refs, axes_id = ref_markers_from(self.param)
            except ValueError as e:
                refs, axes_id = {}, None
                self.status = str(e)
            self.mapper.refs = refs
            if axes_id != self.mapper.image_axes_id:
                self.mapper.image_axes_id = axes_id
                self.mapper._axes_angles = []
                self.mapper.H = None
            self._ref_text = key
        self.mapper.size_mm = float(self.param('ref_marker_size_mm'))

    def update(self, frame, markers, work_area) -> dict:
        self._sync_refs()
        H = self.mapper.update(markers)
        self._refs_seen = [(int(m.id), np.asarray(m.corners))
                           for m in markers if int(m.id) in self.mapper.refs]
        poly = work_area.update(frame)
        self.quad_px = full_quad(poly, frame.shape) \
            if poly is not None else None
        self._measure_centres(markers, H)
        try:
            self.tm = tray_markers_from(self.param, self.measured_spacing)
        except ValueError as e:
            self.tm = None
            self.status = str(e) if H is not None else self.mapper.status
        if self.tm is not None:
            clash = set(self.tm.ids) & set(self.mapper.refs)
            if clash:
                self.status = (f'marker id(s) {sorted(clash)} used both on '
                               'the table and on the tray - change one')
            elif H is None:
                self.status = self.mapper.status
            else:
                raw = tray_pose_from_markers(markers, self.tm, H)
                if raw is None:
                    seen = sorted(set(int(m.id) for m in markers) &
                                  set(self.tm.ids))
                    self.status = (f'tray markers {list(self.tm.ids)}: only '
                                   f'{seen or "none"} seen - need 2+')
                else:
                    if self.quad_px is not None:
                        c = apply_h(H, self.quad_px).mean(axis=0)
                        raw.white_center = (float(c[0]), float(c[1]))
                    raw.stamp = time.time()
                    raw.marker_centres = {
                        i: (float(c[0]), float(c[1]))
                        for i, c in self.centres.items()
                        if i in self._centres_px}
                    self.pose = self.filter.update(raw)
                    self.status = 'ok'
                    if raw.fit_error > 5.0:
                        self.status = (f'ok - but the tray markers are '
                                       f'{raw.fit_error:.0f} mm off their '
                                       'layout: check tray_marker_spacing '
                                       'and ref_markers')
                    elif not (self.pose.cx < 0 and self.pose.cy < 0):
                        self.status = ('ok - but the tray is not in the '
                                       'x<0, y<0 quadrant (below-right of the '
                                       'base marker in camera 2): check '
                                       'base_marker_id / ref_markers')
        return {'calibration': self.mapper.status,
                'tray': self.pose.to_dict() if self.pose else None,
                'tray_status': self.status,
                'tray_marker_centres_mm': {
                    str(i): [round(float(c[0]), 1), round(float(c[1]), 1)]
                    for i, c in sorted(self.centres.items())
                    if i in self._centres_px},
                'measured_spacing_mm': [
                    round(v, 1) if v else None
                    for v in self.measured_spacing],
                'tray_spacing_mm': [
                    round(v, 1) if v else None
                    for v in (self.tm.dx, self.tm.dy)]
                if self.tm is not None else None}

    def draw(self, img):
        H = self.mapper.H
        for mid, c in self._refs_seen:
            cv2.polylines(img, [np.round(c).astype(np.int32)
                                .reshape(-1, 1, 2)], True, REF, 3,
                          cv2.LINE_AA)
            r = self.mapper.refs.get(mid)
            if r is not None:
                _txt(img, f'ref {mid} ({r.x:.0f},{r.y:.0f})',
                     (int(c[:, 0].min()), int(c[:, 1].max()) + 18), REF, 0.5)
        if self.quad_px is not None:
            cv2.polylines(img, [np.round(self.quad_px).astype(np.int32)
                                .reshape(-1, 1, 2)], True, (0, 220, 0), 1,
                          cv2.LINE_AA)
        self._draw_marker_centres(img)
        y = 28
        p = self.pose
        if H is not None and p is not None and self.tm is not None:
            Hi = np.linalg.inv(H)
            # local -> global -> pixels
            Hl2g = np.array([[np.cos(np.radians(p.angle)),
                              -np.sin(np.radians(p.angle)), p.ox],
                             [np.sin(np.radians(p.angle)),
                              np.cos(np.radians(p.angle)), p.oy],
                             [0, 0, 1]])
            _draw_frame(img, Hi @ Hl2g, self.tm)
            if p.white_center is not None:
                c = apply_h(Hi, [p.white_center])[0]
                cv2.drawMarker(img, tuple(int(v) for v in c), TARGET,
                               cv2.MARKER_CROSS, 24, 2)
            b = apply_h(Hi, [(0.0, 0.0)])[0]
            if 0 <= b[0] < img.shape[1] and 0 <= b[1] < img.shape[0]:
                self._draw_global_axes(img, Hi)
                cv2.circle(img, tuple(int(v) for v in b), 10, (255, 0, 255),
                           2)
                _txt(img, 'robot (0,0)', (int(b[0]) + 12, int(b[1])),
                     (255, 0, 255), 0.55)
            lines = [f'tray (0,0) at ({p.ox:.0f}, {p.oy:.0f}) mm   '
                     f'angle {p.angle:.1f} deg']
            if p.white_center is not None:
                lines.append(f'white area centre ({p.white_center[0]:.0f}, '
                             f'{p.white_center[1]:.0f}) mm')
            for line in lines:
                _txt(img, line, (10, y))
                y += 26
        elif H is not None:
            self._draw_global_axes(img, np.linalg.inv(H))
        if self.status != 'ok':
            _txt(img, self.status, (10, y), (0, 165, 255), 0.55)
        _txt(img, self.mapper.status, (10, img.shape[0] - 12), REF, 0.5, 1)

    def _draw_marker_centres(self, img):
        """Tray markers 0-3 in camera 2: their centres joined in order
        0 -> 3 -> 2 -> 1 (a perspective-warped rectangle), each labelled
        with its measured global mm."""
        try:
            a, b, c, d = parse_ids(self.param('tray_marker_ids'))
        except ValueError:
            return
        px = self._centres_px
        order = [i for i in (a, d, c, b) if i in px]
        if len(order) >= 2:
            pts = np.round([px[i] for i in order]).astype(np.int32)
            cv2.polylines(img, [pts.reshape(-1, 1, 2)], len(order) == 4,
                          FRAME, 2, cv2.LINE_AA)
        for i, p in px.items():
            q = tuple(int(round(v)) for v in p)
            cv2.drawMarker(img, q, FRAME, cv2.MARKER_CROSS, 18, 2)
            g = self.centres.get(i)
            label = f'{i}' if g is None else \
                f'{i}: ({g[0]:.0f}, {g[1]:.0f})'
            _txt(img, label, (q[0] + 8, q[1] - 8), FRAME, 0.55)

    @staticmethod
    def _draw_global_axes(img, Hi):
        """Global +x (red) and +y (green) arrows from the robot (0,0)."""
        o, ax, ay = apply_h(Hi, [(0.0, 0.0), (100.0, 0.0), (0.0, 100.0)])
        if not (0 <= o[0] < img.shape[1] and 0 <= o[1] < img.shape[0]):
            return
        _arrow(img, o, ax, AXIS_X, '+x')
        _arrow(img, o, ay, AXIS_Y, '+y')


class PartLocator:
    def __init__(self, param: Callable[[str], object],
                 tray_pose: Callable[[], Optional[TrayPose]],
                 hold_checks: int = 30):
        self.param = param
        self.tray_pose = tray_pose
        self.selector = TargetSelector()
        self.hold_checks = hold_checks     # camera 1 is fixed: parts may
        self._missed = 0                   # briefly cover a marker
        self.H = None
        self.tm = None
        self.target = None
        self.status = 'starting'

    def reset(self):
        self.selector.reset()
        self.H = None
        self.target = None
        self._missed = 0

    def update(self, frame, dets, markers) -> dict:
        tray = self.tray_pose()
        self.target = None
        out = {'target': None, 'remaining': None, 'pieces': [],
               'tray': tray.to_dict() if tray else None,
               'tray_age_s': round(time.time() - tray.stamp, 1)
               if tray is not None and tray.stamp else None}
        try:
            self.tm = tray_markers_from(
                self.param,
                (tray.length, tray.width) if tray is not None else None)
        except ValueError as e:
            self.tm, self.H = None, None
            self.status = str(e)
            out['status'] = self.status
            return out
        H, seen = local_h_from_markers(markers, self.tm)
        held = False
        if H is not None:
            self.H, self._missed = H, 0
        else:
            self._missed += 1
            if self._missed > self.hold_checks:
                self.H = None
            held = self.H is not None
        if self.H is None:
            need = 'all 4' if self.tm.size <= 0 else '1+'
            self.status = (f'tray markers {list(self.tm.ids)}: '
                           f'{seen or "none"} seen - need {need}'
                           + (' (or set tray_marker_size_mm)'
                              if self.tm.size <= 0 else ''))
        else:
            pieces = pieces_from_detections(dets, self.H, tray)
            # camera 1 position over the tray: the tray point at the
            # picture centre, and which way the picture's x axis points
            h_img, w_img = frame.shape[:2]
            c0, c1 = apply_h(self.H, [(w_img / 2, h_img / 2),
                                      (w_img / 2 + 50, h_img / 2)])
            out['camera1'] = {
                'xy_mm': [round(float(c0[0]), 1), round(float(c0[1]), 1)],
                'yaw_deg': round(float(np.degrees(np.arctan2(
                    c1[1] - c0[1], c1[0] - c0[0]))), 2),
                'mm_per_px': round(float(np.linalg.norm(c1 - c0) / 50), 4)}
            self.target = self.selector.select(pieces)
            out.update({
                'pieces': [p.to_dict() for p in pieces],
                'remaining': remaining_counts(pieces),
                'target': self.target.to_dict() if self.target else None,
                'tray_markers_seen': seen,
                'marker_spacing_mm': [self.tm.dx, self.tm.dy]})
            self.status = 'ok' if tray is not None else \
                'ok (tray mm only - no tray position from camera 2 yet)'
            if held:
                self.status += ' (markers covered: using last view)'
        out['status'] = self.status
        return out

    def draw(self, img):
        if self.H is None or self.tm is None:
            _txt(img, self.status, (10, img.shape[0] - 40), (0, 165, 255),
                 0.6)
            return
        _draw_frame(img, np.linalg.inv(self.H), self.tm)
        t = self.target
        if t is not None:
            c = tuple(int(round(v)) for v in t.px)
            cv2.circle(img, c, 26, (0, 0, 0), 6, cv2.LINE_AA)
            cv2.circle(img, c, 26, TARGET, 3, cv2.LINE_AA)
            cv2.drawMarker(img, c, TARGET, cv2.MARKER_CROSS, 60, 2)
            line = f'TARGET {t.label}  ({t.local[0]:.0f}, {t.local[1]:.0f})'
            if t.glob is not None:
                line += f'  global ({t.glob[0]:.0f}, {t.glob[1]:.0f})'
            _txt(img, line, (10, img.shape[0] - 14), TARGET, 0.65)
