#!/usr/bin/env python3
"""Replay a recorded webcam 2 video through the workspace guard.

Same algorithm and settings (config/camera_perception.yaml, workspace_guard:)
as the workspace_guard node, no ROS needed. Writes a video with the debug
overlay and prints when the guard saw an arm / said STOP, so a recording of
a false stop (or a missed arm) can be checked after every settings change.

  python3 tools/guard_replay.py recording.mp4
  python3 tools/guard_replay.py recording.mp4 -o checked.mp4 --every 2
  python3 tools/guard_replay.py recording.mp4 --set bg_diff_thresh=30 --set min_blob_frac=0.006

Overlay colours: blue = skin coloured but a table colour (ignored),
yellow = skin coloured but still / a shadow, red = arm pixels,
orange outline = arm blob that stops the robot, grey = too small.
"""
import argparse
import os
import sys

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..'))
from fastener_detector import settings  # noqa: E402
from fastener_detector.aruco import ArucoParams, draw_markers  # noqa: E402
from fastener_detector.workspace_guard import (  # noqa: E402
    GuardParams, WorkspaceGuard, draw_guard, parse_ids)


def segments(times, flags):
    out, start, last = [], None, None
    for t, f in zip(times, flags):
        if f and start is None:
            start = t
        if not f and start is not None:
            out.append((start, last))
            start = None
        last = t
    if start is not None:
        out.append((start, last))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('video')
    ap.add_argument('-o', '--out', help='annotated video (default: '
                    '<video>_guard.mp4)')
    ap.add_argument('--every', type=int, default=2,
                    help='use every Nth frame (2 = ~15 fps from 30 fps)')
    ap.add_argument('--width', type=int, default=None,
                    help='scale frames to this width (default: max_width '
                    'from the settings file)')
    ap.add_argument('--set', action='append', default=[], metavar='K=V',
                    help='override a guard setting, e.g. bg_diff_thresh=30')
    ap.add_argument('--no-debug', action='store_true',
                    help='plain overlay, as without debug_overlay')
    a = ap.parse_args()

    cfg = settings.node_params('workspace_guard')
    p = GuardParams()
    p.zone_marker_ids = parse_ids(cfg['zone_marker_ids'])
    p.table_model_file = ''     # learn from the video, don't touch the file
    for kv in a.set:
        k, v = kv.split('=', 1)
        cur = getattr(p, k)     # AttributeError = unknown setting
        setattr(p, k, parse_ids(v) if k == 'zone_marker_ids' else
                (v.lower() in ('1', 'true', 'yes') if isinstance(cur, bool)
                 else type(cur)(v)))
    guard = WorkspaceGuard(p, ArucoParams(
        dictionary=str(cfg['aruco_dictionary'])))
    width = a.width if a.width is not None else int(cfg['max_width'])

    cap = cv2.VideoCapture(a.video)
    if not cap.isOpened():
        sys.exit(f'cannot open {a.video}')
    fps = cap.get(cv2.CAP_PROP_FPS)
    fps = fps if 1 <= fps <= 240 else 30.0
    out_path = a.out or os.path.splitext(a.video)[0] + '_guard.mp4'
    writer = None
    times, arms, stops = [], [], []
    i = -1
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        i += 1
        if i % max(1, a.every):
            continue
        if width > 0 and frame.shape[1] > width:
            s = width / frame.shape[1]
            frame = cv2.resize(frame, None, fx=s, fy=s,
                               interpolation=cv2.INTER_AREA)
        t = i / fps
        markers = guard.aruco.detect(frame)
        res = guard.process(frame, now=t, markers=markers)
        img = draw_guard(draw_markers(frame.copy(), markers), res,
                         debug=not a.no_debug)
        cv2.putText(img, f'{t:6.1f}s', (img.shape[1] - 90, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2,
                    cv2.LINE_AA)
        if writer is None:
            writer = cv2.VideoWriter(
                out_path, cv2.VideoWriter_fourcc(*'mp4v'),
                fps / max(1, a.every), (img.shape[1], img.shape[0]))
        writer.write(img)
        times.append(t)
        arms.append(res.arm_present)
        stops.append(res.stop)
    if writer is not None:
        writer.release()
    if not times:
        sys.exit('no frames read')
    print(f'{len(times)} frames, STOP in {sum(stops) / len(stops):.0%}')
    print('arm seen (s):  ' + ', '.join(
        f'{s:.1f}-{e:.1f}' for s, e in segments(times, arms)))
    print('STOP (s):      ' + ', '.join(
        f'{s:.1f}-{e:.1f}' for s, e in segments(times, stops)))
    print(f'annotated video: {out_path}')


if __name__ == '__main__':
    main()
