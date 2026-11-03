"""Save the tray pose and the chosen piece to two text files, and decide
when those numbers can be trusted (pure Python, no ROS / Qt - testable).

  tray_global_coord.txt   middle of the tray + orientation (camera 2)
  piece_global_coord.txt  global position of the ONE chosen piece

Both are plain "key: value" lines. A reader (e.g. the robot side) should
check the line  valid: true  before using the numbers.

Moving things
-------------
Tray moved (camera 2 sees it more than tray_move_mm / tray_move_deg away
from the saved pose):
  * tray file  -> valid: false, status: MOVING  (old numbers kept, so you
    can see where it was)
  * piece file -> valid: false, status: WAITING_FOR_TRAY, because the
    piece's global position depends on the tray's
  * once the tray has stayed still for settle_checks checks, the new pose
    (averaged over those checks) is saved, revision goes up, and the
    piece's global position is recalculated from its tray-local position.
    Camera 1 measures parts relative to the tray markers, so a piece
    lying still on a moved tray keeps its tray-local position.

Piece moved (camera 1 sees the chosen piece more than piece_move_mm from
its saved tray-local position):
  * piece file -> valid: false, status: PIECE_MOVING, then the new position
    once it has stayed still for settle_checks checks.
  * a different piece (other type, or more than new_piece_mm away - e.g.
    the old one was picked) gets a new piece_id.
  * piece gone for lost_checks checks -> status: NONE.

Brief dropouts (a hand or the robot arm covering a marker for a moment)
don't change anything until lost_checks checks in a row are missed.
"""
from __future__ import annotations

import math
import os
import threading
import time
from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

TRAY_FILE = 'tray_global_coord.txt'
PIECE_FILE = 'piece_global_coord.txt'


def _wrap180(a: float) -> float:
    a = (a + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


def _wrap90(a: float) -> float:
    a = (a + 90.0) % 180.0 - 90.0
    return 90.0 if a == -90.0 else a


@dataclass
class SettleParams:
    move_mm: float          # further than this from the saved value = moved
    move_deg: float         # (angle; ignored when the value has no angle)
    settle_mm: float        # 'still' = every check within this of the first
    settle_deg: float
    settle_checks: int      # still for this many checks -> saved
    lost_checks: int        # unseen for this many checks -> NOT_SEEN


class Settler:
    """Keeps a 'saved' value (x, y, angle) and only replaces it once a new
    value has stayed still for a few checks.

    state: NOT_SEEN   never seen, or unseen for > lost_checks
           SETTLING   seen, nothing saved yet, waiting for it to keep still
           MOVING     away from the saved value, waiting for it to keep still
           STABLE     at the saved value
    """

    def __init__(self, p: SettleParams):
        self.p = p
        self.state = 'NOT_SEEN'
        self.saved: Optional[Tuple[float, float, float]] = None
        self.revision = 0
        self._run: List[Tuple[float, float, float]] = []
        self._missed = 0

    def reset(self):
        self.__init__(self.p)

    def _close(self, a, b, mm, deg) -> bool:
        if math.hypot(a[0] - b[0], a[1] - b[1]) > mm:
            return False
        return abs(_wrap180(a[2] - b[2])) <= deg

    def update(self, value: Optional[Tuple[float, float, float]]) -> None:
        if value is None:
            self._missed += 1
            if self._missed > self.p.lost_checks:
                self.state, self._run = 'NOT_SEEN', []
            return
        self._missed = 0
        p = self.p
        if self.saved is not None and \
                self._close(value, self.saved, p.move_mm, p.move_deg):
            self.state, self._run = 'STABLE', []
            return
        # away from the saved value (or nothing saved): wait until still
        if self._run and self._close(value, self._run[0], p.settle_mm,
                                     p.settle_deg):
            self._run.append(value)
        else:
            self._run = [value]
        if len(self._run) >= p.settle_checks:
            n = len(self._run)
            ang = math.degrees(math.atan2(
                sum(math.sin(math.radians(v[2])) for v in self._run),
                sum(math.cos(math.radians(v[2])) for v in self._run)))
            self.saved = (sum(v[0] for v in self._run) / n,
                          sum(v[1] for v in self._run) / n, ang)
            self.revision += 1
            self.state, self._run = 'STABLE', []
        else:
            self.state = 'MOVING' if self.saved is not None else 'SETTLING'


@dataclass
class RecorderParams:
    tray_move_mm: float = 5.0
    tray_move_deg: float = 2.0
    piece_move_mm: float = 3.0
    settle_mm: float = 2.0
    settle_deg: float = 1.0
    settle_checks: int = 5
    lost_checks: int = 10
    new_piece_mm: float = 20.0


@dataclass
class _Piece:
    label: str
    local_angle: Optional[float] = None
    piece_id: int = 0


class CoordRecorder:
    """Feed it camera 2's tray pose and camera 1's target every check; it
    keeps the two files up to date. Thread-safe: camera 2's thread calls
    update_tray, camera 1's calls update_piece."""

    def __init__(self, out_dir: str, params: Optional[RecorderParams] = None,
                 clock: Callable[[], float] = time.time):
        self.p = params or RecorderParams()
        self.clock = clock
        self._written = {}                 # file -> body last written
        self.set_dir(out_dir)
        p = self.p
        self.tray = Settler(SettleParams(p.tray_move_mm, p.tray_move_deg,
                                         p.settle_mm, p.settle_deg,
                                         p.settle_checks, p.lost_checks))
        self.piece = Settler(SettleParams(p.piece_move_mm, 360.0,
                                          p.settle_mm, 360.0,
                                          p.settle_checks, p.lost_checks))
        self._tray_size = (0.0, 0.0)       # length, width of saved tray
        self._piece = None                 # what the saved piece is
        self._pending = None               # type of the piece now seen
        self._next_id = 1
        self.error = ''
        self.lock = threading.RLock()

    def set_dir(self, out_dir: str):
        new = os.path.abspath(os.path.expanduser(out_dir or '.'))
        if new != getattr(self, 'out_dir', None):
            self.out_dir = new
            self._written = {}          # write both files in the new place

    # ------------------------------------------------------------------ #
    # inputs
    # ------------------------------------------------------------------ #
    def update_tray(self, pose) -> None:
        """pose: coordinates.TrayPose seen THIS check, or None."""
        with self.lock:
            self._update_tray(pose)

    def _update_tray(self, pose) -> None:
        before = self.tray.revision
        if pose is None:
            self.tray.update(None)
        else:
            # track the middle of the tray (what the file reports)
            self.tray.update((pose.cx, pose.cy, pose.angle))
            if self.tray.revision != before or self._tray_size == (0, 0):
                self._tray_size = (pose.length, pose.width)
        self.write()

    def update_piece(self, target: Optional[dict]) -> None:
        """target: camera 1's chosen piece this check ('label', 'local_mm',
        optional 'local_angle_deg'), or None if none / camera 1 can't see
        the tray markers."""
        with self.lock:
            self._update_piece(target)

    def _update_piece(self, target: Optional[dict]) -> None:
        if target is None:
            self.piece.update(None)
            if self.piece.state == 'NOT_SEEN':
                self._piece = None
                self.piece.saved = None
            self.write()
            return
        lx, ly = (float(v) for v in target['local_mm'])
        label = target['label']
        saved = self.piece.saved
        if saved is not None and self._piece is not None and (
                label != self._piece.label or
                math.hypot(lx - saved[0], ly - saved[1]) >
                self.p.new_piece_mm):
            # a different piece: forget the old one, settle the new one
            self.piece.saved, self._piece = None, None
        self._pending = (label, target.get('local_angle_deg'))
        before = self.piece.revision
        self.piece.update((lx, ly, 0.0))
        if self.piece.revision != before:
            if self._piece is None:
                self._piece = _Piece(label, piece_id=self._next_id)
                self._next_id += 1
            self._piece.label = label
            self._piece.local_angle = target.get('local_angle_deg')
        self.write()

    # ------------------------------------------------------------------ #
    # results
    # ------------------------------------------------------------------ #
    def tray_info(self) -> dict:
        t = self.tray
        d = {'valid': t.state == 'STABLE', 'status': t.state,
             'revision': t.revision}
        if t.saved is not None:
            cx, cy, ang = t.saved
            L, W = self._tray_size
            # marker 0 (tray-local origin) from the middle and the angle
            c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
            ox = cx - (c * L / 2 - s * W / 2)
            oy = cy - (s * L / 2 + c * W / 2)
            d.update(centre_mm=(cx, cy), angle_deg=_wrap180(ang),
                     marker0_mm=(ox, oy), size_mm=(L, W))
        d['note'] = {
            'STABLE': 'ok',
            'SETTLING': 'tray found - waiting for it to keep still',
            'MOVING': 'tray moved - waiting for it to keep still '
                      '(numbers below are the OLD position)',
            'NOT_SEEN': 'camera 2 cannot see the tray'
                        + (' (numbers below are the last position)'
                           if t.saved is not None else ''),
        }[t.state]
        return d

    def piece_info(self) -> dict:
        tray = self.tray_info()
        pc, saved = self.piece, self.piece.saved
        d = {'valid': False, 'tray_revision': tray['revision']}
        if saved is None:
            if pc.state in ('SETTLING', 'MOVING'):
                d['status'] = 'NEW_PIECE_SETTLING'
                d['note'] = (f'new piece ({self._pending[0]}) - waiting '
                             'for it to keep still' if self._pending
                             else 'waiting for the piece to keep still')
            else:
                d['status'] = 'NONE'
                d['note'] = 'no piece to pick (none left, or camera 1 ' \
                            'cannot see the tray)'
            return d
        lx, ly, _ = saved
        d.update(piece_id=self._piece.piece_id, type=self._piece.label,
                 local_mm=(lx, ly), revision=pc.revision)
        la = self._piece.local_angle
        if 'centre_mm' in tray:
            ang = tray['angle_deg']
            c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
            ox, oy = tray['marker0_mm']
            d['global_mm'] = (ox + c * lx - s * ly, oy + s * lx + c * ly)
            d['global_angle_deg'] = _wrap90(la + ang) if la is not None \
                else 0.0
        if pc.state == 'MOVING':
            d['status'] = 'PIECE_MOVING'
            d['note'] = 'piece moved - waiting for it to keep still ' \
                        '(numbers below are the OLD position)'
        elif pc.state == 'NOT_SEEN':
            d['status'], d['note'] = 'NONE', 'piece no longer seen'
        elif tray['status'] != 'STABLE':
            d['status'] = 'WAITING_FOR_TRAY'
            d['note'] = 'tray ' + {'MOVING': 'moved', 'SETTLING':
                                   'not settled yet', 'NOT_SEEN':
                                   'not seen by camera 2'}[tray['status']] \
                + ' - global position will be recalculated'
        else:
            d['status'], d['note'], d['valid'] = 'READY', 'ok', True
        return d

    # ------------------------------------------------------------------ #
    # files
    # ------------------------------------------------------------------ #
    @staticmethod
    def _f(v, nd=1) -> str:
        return f'{v:.{nd}f}'

    def tray_text(self) -> str:
        d = self.tray_info()
        lines = [
            '# Tray in the GLOBAL (robot) frame - fastener_detector, camera 2',
            '# mm and degrees; robot base marker centre = (0, 0).',
            '# angle_deg = tray x axis (marker 0 -> 3) measured from global '
            '+x.',
            '# Only use the numbers when  valid: true',
            f'valid: {"true" if d["valid"] else "false"}',
            f'status: {d["status"]}',
        ]
        if 'centre_mm' in d:
            lines += [
                f'centre_x_mm: {self._f(d["centre_mm"][0])}',
                f'centre_y_mm: {self._f(d["centre_mm"][1])}',
                f'angle_deg: {self._f(d["angle_deg"], 2)}',
                f'marker0_x_mm: {self._f(d["marker0_mm"][0])}',
                f'marker0_y_mm: {self._f(d["marker0_mm"][1])}',
                f'length_mm: {self._f(d["size_mm"][0])}',
                f'width_mm: {self._f(d["size_mm"][1])}',
            ]
        lines += [f'revision: {d["revision"]}', f'note: {d["note"]}']
        return '\n'.join(lines) + '\n'

    def piece_text(self) -> str:
        d = self.piece_info()
        lines = [
            '# The ONE piece to pick next (screw -> bolt -> washer), GLOBAL '
            '(robot) frame',
            '# mm and degrees; robot base marker centre = (0, 0).',
            '# angle_deg: screws = direction of the screw, others = 0.',
            '# Only use the numbers when  valid: true',
            f'valid: {"true" if d["valid"] else "false"}',
            f'status: {d["status"]}',
        ]
        if 'type' in d:
            lines += [f'type: {d["type"]}', f'piece_id: {d["piece_id"]}']
        if 'global_mm' in d:
            lines += [f'x_mm: {self._f(d["global_mm"][0])}',
                      f'y_mm: {self._f(d["global_mm"][1])}',
                      f'angle_deg: {self._f(d["global_angle_deg"])}']
        if 'local_mm' in d:
            lines += [f'tray_x_mm: {self._f(d["local_mm"][0])}',
                      f'tray_y_mm: {self._f(d["local_mm"][1])}']
        lines += [f'tray_revision: {d["tray_revision"]}',
                  f'note: {d["note"]}']
        return '\n'.join(lines) + '\n'

    def _write(self, name: str, body: str):
        if self._written.get(name) == body:
            return                      # nothing changed: leave the file
        stamp = time.strftime('%Y-%m-%dT%H:%M:%S%z',
                              time.localtime(self.clock()))
        path = os.path.join(self.out_dir, name)
        tmp = path + '.tmp'
        try:
            os.makedirs(self.out_dir, exist_ok=True)
            with open(tmp, 'w') as f:
                f.write(body + f'updated: {stamp}\n')
            os.replace(tmp, path)       # readers never see half a file
            self._written[name] = body
            self.error = ''
        except OSError as e:
            self.error = f'cannot write {path}: {e}'

    def write(self):
        self._write(TRAY_FILE, self.tray_text())
        self._write(PIECE_FILE, self.piece_text())

    def summary(self) -> str:
        with self.lock:
            t, p = self.tray_info(), self.piece_info()
        s = f'tray {t["status"]} (rev {t["revision"]}), piece {p["status"]}'
        return s + (f'\n{self.error}' if self.error else '')
