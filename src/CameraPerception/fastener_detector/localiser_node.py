"""Fastener localiser node.

Turns the detector's pixel detections into positions in metres on the tray,
using the four ArUco markers on the tray's corners (ids 0-3) as a ruler.

Subscribes:  /fastener_detector/detections_json  std_msgs/String
Publishes:   ~/detections  vision_msgs/Detection3DArray  label, score, pose
                           (remapped to /fastener_detector/pieces, which
                           task_manager listens to)
             ~/poses       geometry_msgs/PoseArray       same poses, for RViz

How it works
  The four marker centres are seen in pixels and their real positions on
  the tray are known from the measured spacing. That gives a homography: a
  mapping from any pixel on the tray plane to metres on that plane. Each
  detection's centre pixel is pushed through it. No camera calibration is
  needed and the camera may move, as long as the markers stay in view.

Output frame (frame_id, default "tray_markers")
  Origin at the centre of tray marker 0, x towards marker 3, y towards
  marker 1, z up out of the tray. This is the frame tray_localiser (overhead
  camera) publishes as TF base -> tray_markers, so task_manager can turn
  every pose into the robot's base frame. Orientation: for screws, a turn
  about z so the pose's x axis lies along the screw (its long side, from the
  detector's rotated box; 180 deg either way is the same screw). Other parts
  get identity: only their position is measured.

Stamp
  The image's time, so task_manager can ignore frames taken before the arm
  stopped above the tray.

Assumptions
  Parts lie flat on the same plane as the markers. Parts outside the marker
  rectangle (plus margin_m) are dropped: they are on the table, not the tray.

Parameters
  tray_marker_ids  [origin, +y, far corner, +x] = [0, 1, 2, 3]
  spacing_x_m      centre spacing marker 0 -> 3 (and 1 -> 2), metres
  spacing_y_m      centre spacing marker 0 -> 1 (and 3 -> 2), metres
  marker_size_m    printed black-square side; when set, 1-3 markers in view
                   are enough (their corners are used). 0 = all 4 needed
  margin_m         how far outside the marker rectangle a part may be
  frame_id         frame of the output poses
  labels           classes to output
"""
import json
import math
from types import SimpleNamespace
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Header, String
from vision_msgs.msg import (Detection3D, Detection3DArray,
                             ObjectHypothesisWithPose)

from .coordinates import TrayMarkers, apply_h, local_h_from_markers, wrap90


def pieces_on_tray(detections, markers, tm: TrayMarkers, margin_mm: float,
                   labels) -> Tuple[Optional[List[tuple]], List[int]]:
    """Tray positions of the detections, from detections_json data.

    @param detections  detections_json 'detections' (label, score, bbox px)
    @param markers     detections_json 'aruco' (id, corners px)
    @param tm          tray marker ids and spacing, in mm
    @param margin_mm   parts further outside the marker rectangle are dropped
    @param labels      classes to keep
    @return ([(label, score, x_mm, y_mm, angle_deg)], marker ids seen), or
            (None, ids seen) if too few tray markers are in view.
            angle_deg = the screw's direction on the tray (from tray +x,
            -90..90), None for other parts or a screw without a rotated box
    """
    seen = [SimpleNamespace(id=m['id'], corners=m['corners']) for m in markers]
    H, ids = local_h_from_markers(seen, tm)
    if H is None:
        return None, ids
    out = []
    for d in detections:
        if d['label'] not in labels:
            continue
        x, y, w, h = d['bbox']
        lx, ly = apply_h(H, [(x + w / 2.0, y + h / 2.0)])[0]
        if -margin_mm <= lx <= tm.dx + margin_mm and \
                -margin_mm <= ly <= tm.dy + margin_mm:
            out.append((d['label'], float(d['score']), float(lx), float(ly),
                        screw_angle_on_tray(H, d)))
    return out, ids


def screw_angle_on_tray(H, d) -> Optional[float]:
    """Direction of a screw on the tray in degrees from tray +x (-90..90),
    from its rotated box pushed through the pixel -> tray homography (so a
    camera looking at a slant still gives the true angle). None if the
    detection is not a screw or has no rotated box."""
    box = d.get('rotated_box')
    if d.get('label') != 'hex_screw' or not box or len(box) != 4:
        return None
    b = apply_h(H, [tuple(p) for p in box])
    e1 = (b[1][0] - b[0][0], b[1][1] - b[0][1])
    e2 = (b[2][0] - b[1][0], b[2][1] - b[1][1])
    ax = e1 if math.hypot(*e1) >= math.hypot(*e2) else e2
    return wrap90(math.degrees(math.atan2(ax[1], ax[0])))


class LocaliserNode(Node):
    def __init__(self):
        super().__init__('fastener_localiser')
        self.declare_parameter('tray_marker_ids', [0, 1, 2, 3])
        self.declare_parameter('spacing_x_m', 0.270)
        self.declare_parameter('spacing_y_m', 0.180)
        self.declare_parameter('marker_size_m', 0.0)
        self.declare_parameter('margin_m', 0.03)
        self.declare_parameter('frame_id', 'tray_markers')
        self.declare_parameter('labels', ['hex_screw', 'hex_bolt', 'washer'])

        self.sub = self.create_subscription(
            String, '/fastener_detector/detections_json', self._on_detections, 10)
        self.pub_det = self.create_publisher(Detection3DArray, '~/detections', 10)
        self.pub_poses = self.create_publisher(PoseArray, '~/poses', 10)
        self.get_logger().info(
            f'Fastener localiser started: tray markers '
            f'{list(self.get_parameter("tray_marker_ids").value)}, '
            f'poses in {self.get_parameter("frame_id").value}')

    # -------------------------------------------------------------- #
    def _tray_markers(self) -> TrayMarkers:
        """Tray marker layout from the parameters, in mm (coordinates.py)."""
        ids = tuple(int(i) for i in self.get_parameter('tray_marker_ids').value)
        return TrayMarkers(
            ids,
            1000.0 * float(self.get_parameter('spacing_x_m').value),
            1000.0 * float(self.get_parameter('spacing_y_m').value),
            1000.0 * float(self.get_parameter('marker_size_m').value))

    def _on_detections(self, msg: String):
        data = json.loads(msg.data)
        tm = self._tray_markers()
        pieces, ids = pieces_on_tray(
            data.get('detections', []), data.get('aruco', []), tm,
            1000.0 * float(self.get_parameter('margin_m').value),
            set(self.get_parameter('labels').value))
        if pieces is None:
            self.get_logger().warn(
                f'Tray markers {list(tm.ids)} not all in view (saw {ids}), '
                'cannot localise', throttle_duration_sec=5.0)
            return

        header = Header(
            stamp=Time(seconds=data['stamp']).to_msg(),
            frame_id=self.get_parameter('frame_id').value)
        detections = Detection3DArray(header=header)
        poses = PoseArray(header=header)
        for label, score, x_mm, y_mm, angle_deg in pieces:
            pose = Pose()
            pose.position.x = x_mm / 1000.0
            pose.position.y = y_mm / 1000.0
            if angle_deg is None:
                pose.orientation.w = 1.0
            else:
                # x axis along the screw; task_manager lines the wrist
                # camera's long side up with it
                h = math.radians(angle_deg) / 2.0
                pose.orientation.z = math.sin(h)
                pose.orientation.w = math.cos(h)

            det = Detection3D(header=header, id=label)
            det.bbox.center = pose
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = label
            hyp.hypothesis.score = score
            hyp.pose.pose = pose
            det.results.append(hyp)

            detections.detections.append(det)
            poses.poses.append(pose)

        self.pub_det.publish(detections)
        self.pub_poses.publish(poses)


def main(args=None):
    rclpy.init(args=args)
    node = LocaliserNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
