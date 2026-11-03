"""The two coordinate windows: the ONE current target, in tray-local and in
global (robot) millimetres, plus a top-down map of the robot, reference
markers, tray and target."""
from __future__ import annotations

import math
from typing import Dict, Optional

try:
    from PyQt5 import QtCore, QtGui, QtWidgets
except ImportError:  # pragma: no cover
    from PySide6 import QtCore, QtGui, QtWidgets

from .coordinates import RefMarker, TrayPose

NAMES = {'hex_screw': 'Hex screw', 'hex_bolt': 'Hex bolt',
         'washer': 'Washer'}
COLOURS = {'hex_screw': '#1e90ff', 'hex_bolt': '#00b400',
           'washer': '#ff9900'}


def tray_from_dict(d) -> Optional[TrayPose]:
    return TrayPose.from_dict(d)


class TargetWindow(QtWidgets.QWidget):
    """mode 'local' or 'global'"""

    def __init__(self, mode: str, parent=None):
        super().__init__(parent, QtCore.Qt.Window)
        self.mode = mode
        self.setWindowTitle('Target - tray coordinates (camera 1)'
                            if mode == 'local' else
                            'Target - global coordinates (robot)')
        f = self.font()
        base = f.pointSizeF() if f.pointSizeF() > 0 else 10.0
        em = self.fontMetrics().height()

        head = self.head = QtWidgets.QLabel(
            'Next piece  -  tray frame: (0,0) = centre of marker 0, '
            'x towards marker 3, y towards marker 1' if mode == 'local' else
            'Next piece  -  robot frame: base = (0,0)')
        head.setWordWrap(True)
        head.setStyleSheet('color:#888;')
        self.kind = QtWidgets.QLabel('-')
        self.kind.setStyleSheet(f'font-size:{base * 2.2:.0f}pt;'
                                'font-weight:bold;')
        self.xy = QtWidgets.QLabel('')
        self.xy.setStyleSheet(f'font-size:{base * 2.0:.0f}pt;'
                              'font-family:monospace;font-weight:bold;')
        self.xy.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.angle = QtWidgets.QLabel('')
        self.angle.setStyleSheet(f'font-size:{base * 1.2:.0f}pt;'
                                 'font-family:monospace;')
        self.queue = QtWidgets.QLabel('')
        self.queue.setWordWrap(True)
        self.tray = QtWidgets.QLabel('')
        self.tray.setWordWrap(True)
        self.tray.setStyleSheet('font-family:monospace;')
        self.status = QtWidgets.QLabel('Waiting for camera 1...')
        self.status.setWordWrap(True)
        self.status.setStyleSheet('color:#c80;')

        lay = QtWidgets.QVBoxLayout(self)
        lay.addWidget(head)
        lay.addWidget(self.kind)
        lay.addWidget(self.xy)
        lay.addWidget(self.angle)
        lay.addWidget(self.queue)
        self.map = None
        if mode == 'global':
            lay.addWidget(self.tray)
            self.map = MapWidget()
            self.map.setMinimumSize(18 * em, 14 * em)
            lay.addWidget(self.map, 1)
        else:
            lay.addWidget(self.tray)
            lay.addStretch(1)
        lay.addWidget(self.status)
        self.resize(28 * em, (34 if mode == 'global' else 16) * em)

    # ------------------------------------------------------------------ #
    def update_coords(self, c: Dict):
        """c = the 'coords' result from camera 1 (PartLocator.update)."""
        t = c.get('target')
        rem = c.get('remaining')
        if rem:
            self.queue.setText(
                'Still on the tray:  ' + '   '.join(
                    f'{NAMES[k]}s {v}' for k, v in rem.items()))
        else:
            self.queue.setText('')
        status = c.get('status', '')
        if self.mode == 'local':
            sp = c.get('marker_spacing_mm')
            self.tray.setText(
                f'marker spacing {sp[0]:.0f} x {sp[1]:.0f} mm; markers seen '
                f'{c.get("tray_markers_seen")}' if sp else '')
        else:
            tray = c.get('tray')
            if self.map is not None:
                self.map.tray = tray_from_dict(tray)
            if tray is None:
                status = 'No tray position from camera 2 yet - start the ' \
                    '2nd webcam (global coordinates need it)'
            elif c.get('tray_age_s') and c['tray_age_s'] > 5:
                status += f'  (camera 2 last saw the tray ' \
                    f'{c["tray_age_s"]:.0f} s ago)'
            self._show_tray(tray)

        key = 'local_mm' if self.mode == 'local' else 'global_mm'
        akey = 'local_angle_deg' if self.mode == 'local' else \
            'global_angle_deg'
        if t is None or key not in t:
            self.kind.setText('No piece' if t is None and rem is not None
                              else '-')
            self.kind.setStyleSheet(self.kind.styleSheet().split('color')[0])
            self.xy.setText('')
            self.angle.setText('')
            if self.map is not None:
                self.map.target = None
        else:
            x, y = t[key]
            self.kind.setText(NAMES.get(t['label'], t['label']))
            self.kind.setStyleSheet(
                self.kind.styleSheet().split('color')[0] +
                f'color:{COLOURS.get(t["label"], "#000")};')
            self.xy.setText(f'X {x:8.1f} mm\nY {y:8.1f} mm')
            self.angle.setText(f'angle {t[akey]:6.1f} deg' if akey in t
                               else '')
            if self.map is not None:
                self.map.target = (x, y, t['label'])
        self.status.setText('' if status == 'ok' else status)
        self.status.setVisible(bool(status) and status != 'ok')
        if self.map is not None:
            self.map.update()

    def set_camera_view(self, on: bool):
        """Base-marker mode: draw the map as camera 2 sees it (x up,
        y left) instead of x right, y up."""
        if self.map is None or self.map.camera_view == on:
            return
        self.map.camera_view = on
        self.head.setText('Next piece  -  robot frame: base = (0,0)'
                          + ('  (base marker; map as camera 2 sees it: '
                             '+x up, +y left)' if on else ''))
        self.map.update()

    def update_tray(self, tray: Optional[dict], calibration: str,
                    status: str, refs: Dict[int, RefMarker]):
        """From camera 2 (global window only)."""
        if self.mode != 'global':
            return
        self._show_tray(tray, calibration, status)
        if self.map is not None:
            self.map.refs = refs
            if tray is not None:
                self.map.tray = tray_from_dict(tray)
            self.map.update()

    def _show_tray(self, tray, calibration=None, status=None):
        if calibration is not None:
            self._cal = calibration
            self._tray_status = status
        lines = []
        if tray:
            lines.append(
                f'tray (0,0) = marker 0 at ({tray["origin_mm"][0]:.1f}, '
                f'{tray["origin_mm"][1]:.1f}) mm   angle '
                f'{tray["angle_deg"]:.1f} deg')
            if tray.get('white_center_mm'):
                wc = tray['white_center_mm']
                lines.append(f'white area centre ({wc[0]:.1f}, '
                             f'{wc[1]:.1f}) mm')
            if tray.get('fit_error_mm') is not None:
                lines.append(f'markers seen {tray.get("markers_seen")}, '
                             f'fit {tray["fit_error_mm"]:.1f} mm')
        if getattr(self, '_cal', None):
            lines.append('camera 2: ' + self._cal)
        if getattr(self, '_tray_status', None) and \
                self._tray_status != 'ok':
            lines.append('tray: ' + self._tray_status)
        self.tray.setText('\n'.join(lines))


class MapWidget(QtWidgets.QWidget):
    """Top-down view of the global frame: x right, y up - or, with
    camera_view (base-marker mode), as camera 2 sees it: x up, y left."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.tray: Optional[TrayPose] = None
        self.target = None            # (x, y, label)
        self.refs: Dict[int, RefMarker] = {}
        self.camera_view = False
        self.setSizePolicy(QtWidgets.QSizePolicy.Expanding,
                           QtWidgets.QSizePolicy.Expanding)

    def _uv(self, x, y):
        """global mm -> (screen right, screen up) mm"""
        return (-y, x) if self.camera_view else (x, y)

    def paintEvent(self, _):  # noqa: N802 - Qt naming
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor('#1e1e1e'))
        pts = [(0.0, 0.0), (-100.0, -100.0)]
        if self.tray is not None:
            pts += [tuple(c) for c in self.tray.corners()]
        pts += [(r.x, r.y) for r in self.refs.values()]
        if self.target:
            pts.append(self.target[:2])
        uv = [self._uv(*q) for q in pts]
        us, vs = [q[0] for q in uv], [q[1] for q in uv]
        u0, u1, v0, v1 = min(us), max(us), min(vs), max(vs)
        pad = 0.12 * max(u1 - u0, v1 - v0, 200.0)
        u0, u1, v0, v1 = u0 - pad, u1 + pad, v0 - pad, v1 + pad
        w, h = self.width(), self.height()
        s = min(w / (u1 - u0), h / (v1 - v0))
        ou = (w - s * (u1 - u0)) / 2 - s * u0
        ov = (h - s * (v1 - v0)) / 2 + s * v1

        def muv(u, v):
            return QtCore.QPointF(ou + s * u, ov - s * v)

        def m(x, y):
            return muv(*self._uv(x, y))

        # global ranges shown (for the axis labels)
        if self.camera_view:
            x0, x1, y0, y1 = v0, v1, -u1, -u0
        else:
            x0, x1, y0, y1 = u0, u1, v0, v1

        # 100 mm grid
        p.setPen(QtGui.QPen(QtGui.QColor('#333'), 1))
        step = 100.0 if (u1 - u0) < 2500 else 500.0
        gu = math.floor(u0 / step) * step
        while gu <= u1:
            p.drawLine(muv(gu, v0), muv(gu, v1))
            gu += step
        gv = math.floor(v0 / step) * step
        while gv <= v1:
            p.drawLine(muv(u0, gv), muv(u1, gv))
            gv += step
        # global axes through the robot base
        p.setPen(QtGui.QPen(QtGui.QColor('#777'), 1, QtCore.Qt.DashLine))
        p.drawLine(m(x0, 0), m(x1, 0))
        p.drawLine(m(0, y0), m(0, y1))
        p.setPen(QtGui.QColor('#bbb'))
        p.drawText(m(x0, 0) + QtCore.QPointF(4, -4), f'x {x0:.0f}')
        p.drawText(m(0, y0) + QtCore.QPointF(4, -4), f'y {y0:.0f}')
        # +x / +y arrows at the robot base
        L = 0.15 * min(u1 - u0, v1 - v0)
        for (ex, ey), col, name in (((L, 0.0), '#ff4040', '+x'),
                                    ((0.0, L), '#40d040', '+y')):
            p.setPen(QtGui.QPen(QtGui.QColor(col), 2))
            p.drawLine(m(0, 0), m(ex, ey))
            p.drawText(m(ex, ey) + QtCore.QPointF(3, -3), name)
        # reference markers
        for r in self.refs.values():
            c = m(r.x, r.y)
            p.setPen(QtGui.QPen(QtGui.QColor('#3399ff'), 2))
            p.drawRect(QtCore.QRectF(c.x() - 6, c.y() - 6, 12, 12))
            p.drawText(c + QtCore.QPointF(9, 4), f'ref {r.id}')
        # tray
        if self.tray is not None:
            poly = QtGui.QPolygonF([m(*c) for c in self.tray.corners()])
            p.setPen(QtGui.QPen(QtGui.QColor('#e0e0e0'), 2))
            p.setBrush(QtGui.QColor(255, 255, 255, 40))
            p.drawPolygon(poly)
            p.setBrush(QtCore.Qt.NoBrush)
            o = self.tray.origin
            L = min(self.tray.length * 0.35, 120)
            ax = self.tray.to_global(L, 0)
            ay = self.tray.to_global(0, min(self.tray.width * 0.35, 120))
            p.setPen(QtGui.QPen(QtGui.QColor('#ff4040'), 3))
            p.drawLine(m(*o), m(*ax))
            p.setPen(QtGui.QPen(QtGui.QColor('#40d040'), 3))
            p.drawLine(m(*o), m(*ay))
            p.setPen(QtGui.QColor('#ddd'))
            p.drawText(m(*o) + QtCore.QPointF(4, 14), 'marker 0 (0,0)')
            # camera 2's measured marker centres
            p.setPen(QtGui.QPen(QtGui.QColor('#00ffff'), 2))
            for mid, (cx, cy) in (self.tray.marker_centres or {}).items():
                q = m(cx, cy)
                p.drawLine(q + QtCore.QPointF(-5, 0), q + QtCore.QPointF(5, 0))
                p.drawLine(q + QtCore.QPointF(0, -5), q + QtCore.QPointF(0, 5))
                if mid != 0:
                    p.drawText(q + QtCore.QPointF(6, -6), str(mid))
            if self.tray.white_center is not None:
                wc = m(*self.tray.white_center)
                p.setPen(QtGui.QPen(QtGui.QColor('#ffff66'), 2))
                p.drawLine(wc + QtCore.QPointF(-7, -7),
                           wc + QtCore.QPointF(7, 7))
                p.drawLine(wc + QtCore.QPointF(-7, 7),
                           wc + QtCore.QPointF(7, -7))
        # robot base
        p.setPen(QtGui.QPen(QtGui.QColor('#ff66ff'), 2))
        p.setBrush(QtGui.QColor(255, 102, 255, 60))
        p.drawEllipse(m(0, 0), 10, 10)
        p.setBrush(QtCore.Qt.NoBrush)
        rb = m(0, 0)
        fm = p.fontMetrics()
        tw = fm.horizontalAdvance('robot (0,0)') if hasattr(
            fm, 'horizontalAdvance') else fm.width('robot (0,0)')
        p.drawText(rb + QtCore.QPointF(-tw - 12 if rb.x() + tw + 14 > w
                                       else 12, -8), 'robot (0,0)')
        # target
        if self.target:
            x, y, label = self.target
            c = m(x, y)
            col = QtGui.QColor(COLOURS.get(label, '#ffff00'))
            p.setPen(QtGui.QPen(QtGui.QColor('#000'), 5))
            p.drawEllipse(c, 9, 9)
            p.setPen(QtGui.QPen(col, 3))
            p.drawEllipse(c, 9, 9)
            p.drawLine(c + QtCore.QPointF(-15, 0), c + QtCore.QPointF(15, 0))
            p.drawLine(c + QtCore.QPointF(0, -15), c + QtCore.QPointF(0, 15))
            p.setPen(QtGui.QColor('#fff'))
            p.drawText(c + QtCore.QPointF(14, -10), f'({x:.0f}, {y:.0f})')
        p.end()
