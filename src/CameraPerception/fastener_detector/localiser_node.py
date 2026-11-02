"""Fastener localiser node.

Turns the detector's pixel detections into positions in metres on the tray,
using one ArUco marker lying flat on the tray as a ruler.

Subscribes:  /fastener_detector/detections_json  std_msgs/String
Publishes:   ~/detections  vision_msgs/Detection3DArray  label, score, pose
             ~/poses       geometry_msgs/PoseArray       same poses, for RViz

How it works
  The marker's 4 corners are seen in pixels and their real positions are
  known from marker_length_m. That gives a homography: a mapping from any
  pixel on the tray plane to metres on that plane. Each detection's centre
  pixel is pushed through it. No camera calibration is needed and the camera
  may move, as long as the marker stays in view.

Output frame (frame_id, default "tray")
  Origin at the centre of the reference marker. x along the marker's top
  edge (left to right), y towards its top edge, z up out of the tray.
  Orientation is identity: only the position is measured.

Assumptions
  Parts lie flat on the same plane as the marker. Accuracy drops further
  from the marker, so use a big marker (5 cm or more) close to the parts.

Parameters
  marker_length_m  printed black-square side in metres (must be set, > 0)
  marker_id        id of the reference marker; -1 = first one seen
  frame_id         frame of the output poses
  labels           classes to output
"""
import json

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Header, String
from vision_msgs.msg import (Detection3D, Detection3DArray,
                             ObjectHypothesisWithPose)


class LocaliserNode(Node):
    def __init__(self):
        super().__init__('fastener_localiser')
        self.declare_parameter('marker_length_m', 0.0)
        self.declare_parameter('marker_id', -1)
        self.declare_parameter('frame_id', 'tray')
        self.declare_parameter('labels', ['hex_screw', 'hex_bolt', 'washer'])

        self.sub = self.create_subscription(
            String, '/fastener_detector/detections_json', self._on_detections, 10)
        self.pub_det = self.create_publisher(Detection3DArray, '~/detections', 10)
        self.pub_poses = self.create_publisher(PoseArray, '~/poses', 10)
        self.get_logger().info('Fastener localiser started')

    # -------------------------------------------------------------- #
    def _on_detections(self, msg: String):
        data = json.loads(msg.data)

        length = float(self.get_parameter('marker_length_m').value)
        if length <= 0.0:
            self.get_logger().warn(
                'Set marker_length_m to the printed marker size in metres',
                throttle_duration_sec=5.0)
            return

        marker = self._reference_marker(data.get('aruco', []))
        if marker is None:
            self.get_logger().warn(
                'Reference ArUco marker not in view, cannot localise',
                throttle_duration_sec=5.0)
            return

        to_tray = self._pixel_to_tray(marker['corners'], length)
        labels = set(self.get_parameter('labels').value)
        header = Header(
            stamp=Time(seconds=data['stamp']).to_msg(),
            frame_id=self.get_parameter('frame_id').value)

        detections = Detection3DArray(header=header)
        poses = PoseArray(header=header)
        for d in data.get('detections', []):
            if d['label'] not in labels:
                continue
            x, y, w, h = d['bbox']
            pose = self._tray_pose(to_tray, x + w / 2.0, y + h / 2.0)

            det = Detection3D(header=header, id=d['label'])
            det.bbox.center = pose
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = d['label']
            hyp.hypothesis.score = float(d['score'])
            hyp.pose.pose = pose
            det.results.append(hyp)

            detections.detections.append(det)
            poses.poses.append(pose)

        self.pub_det.publish(detections)
        self.pub_poses.publish(poses)

    def _reference_marker(self, markers):
        """Returns the marker to measure from, or None if it is not in view."""
        wanted = int(self.get_parameter('marker_id').value)
        for m in markers:
            if wanted < 0 or m['id'] == wanted:
                return m
        return None

    @staticmethod
    def _pixel_to_tray(corners_px, length):
        """Homography from image pixels to metres in the marker's frame.

        ArUco corners are clockwise from the marker's top-left, so they map to
        (-h, h), (h, h), (h, -h), (-h, -h) with h = half the marker length.
        """
        h = length / 2.0
        src = np.float32(corners_px)
        dst = np.float32([[-h, h], [h, h], [h, -h], [-h, -h]])
        return cv2.getPerspectiveTransform(src, dst)

    @staticmethod
    def _tray_pose(to_tray, u, v) -> Pose:
        """Pose on the tray (z = 0, identity orientation) under pixel (u, v)."""
        x, y = cv2.perspectiveTransform(np.float32([[[u, v]]]), to_tray)[0][0]
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.orientation.w = 1.0
        return pose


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
