"""Tray localiser node (overhead camera).

On request, takes a fresh picture with the overhead camera, warps it to a
top-down view of the table and finds the tray centre and yaw in the robot's
base frame, so the task manager can move the TCP above the tray.

Subscribes:  image_topic   sensor_msgs/Image  overhead camera frames
Service:     /locate_tray  custom_interfaces/srv/LocateTray
Publishes:   ~/tray_pose   geometry_msgs/PoseStamped  each result, for checking

How it works (locate_tray_in_photo)
  1. Reference markers lie on the table at measured positions in base_frame.
     Their centres in the photo and on the table give a homography: a mapping
     from any pixel on the table plane to x, y in base_frame. It handles the
     camera looking at the table at an angle and needs no camera calibration.
  2. The whole photo is warped with it into a top-down image at a fixed scale
     (px_per_m), +x right and +y up, like looking down on base_frame.
  3. The tray markers are detected again in the top-down image. Distances
     there are true to scale, so the mean of their centres is the tray centre.
  4. That pixel is converted back to metres in base_frame.

Tray pose
  Centre of the tray on the table (z = table_z). Orientation is the tray's
  yaw: x along the tray (given by tray_x_axis_pairs), z up.

Parameters
  reference_ids      ids of the reference markers on the table (4 or more)
  reference_xy       their measured [x, y] in base_frame, flattened, same order
  tray_ids           ids of the 4 tray corner markers
  tray_x_axis_pairs  [from, to, from, to]: the tray x axis is the mean
                     direction of these marker pairs (e.g. both long edges)
  table_z            height of the table surface in base_frame, in m
  reference_dictionary  ArUco dictionary of the reference markers
  tray_dictionary       ArUco dictionary of the tray markers (may differ)
  image_topic        overhead camera images
  frame_timeout      how long to wait for a fresh picture, in s
  debug_image        if set, each top-down result is saved to this path
  base_frame

Offline test on a photo (prints the result, saves the top-down image):
  ros2 run fastener_detector locate_tray photo.jpg [--params file.yaml]
"""
import argparse
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from custom_interfaces.srv import LocateTray
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from .aruco import ArucoDetector, ArucoParams
from .image_utils import imgmsg_to_bgr

# Defaults, overridden by config/detector_params.yaml (tray_localiser).
# reference_xy: lab ground-truth table marker positions in the UR 'base' frame
DEFAULTS = {
    'reference_ids': [7, 8, 9, 10],
    'reference_xy': [-0.990, 0.060,    # id 7
                     -0.230, 0.060,    # id 8
                     -0.990, -0.520,   # id 9
                     -0.230, -0.520],  # id 10
    'tray_ids': [0, 1, 2, 3],
    'tray_x_axis_pairs': [2, 0, 3, 1],   # 2 -> 0 and 3 -> 1
    'table_z': 0.0,
    'reference_dictionary': 'DICT_4X4_50',          # markers 7-10
    'tray_dictionary': 'DICT_ARUCO_ORIGINAL',      # markers 0-3 (5x5)
}


def pixel_to_table_homography(markers, reference_ids, reference_xy):
    """Homography from image pixels to x, y on the table in base_frame, or raises.

    Built from the reference markers' centres (pixels) and their measured
    positions (metres); least squares if more than 4 are in view.
    """
    centres = {m.id: m.center for m in markers}
    ref_known = dict(zip(reference_ids, np.reshape(reference_xy, (-1, 2))))
    refs = [i for i in reference_ids if i in centres]
    if len(refs) < 4:
        raise ValueError(f'need 4 reference markers, saw {refs} of {list(reference_ids)}')

    src = np.float32([centres[i] for i in refs])
    dst = np.float32([ref_known[i] for i in refs])
    to_table, _ = cv2.findHomography(src, dst)
    if to_table is None:
        raise ValueError('reference markers are degenerate (e.g. in a line)')
    return to_table


def tray_from_corners(corners, x_axis_pairs):
    """Centre and yaw of the tray from its corner positions {id: (x, y)} on the table.

    The positions must be metric (true to scale), so a plain mean is the centre.
    """
    centre = np.mean(list(corners.values()), axis=0)
    pairs = np.reshape(x_axis_pairs, (-1, 2))
    direction = sum(np.subtract(corners[b], corners[a]) for a, b in pairs)
    return {'centre': (float(centre[0]), float(centre[1])),
            'yaw': math.atan2(direction[1], direction[0]), 'corners': corners}


def locate_tray_in_photo(photo, params, detectors, px_per_m=1000.0, margin=0.10):
    """Warps a photo to a top-down view of the table and finds the tray in it.

    detectors is (reference_detector, tray_detector) from make_detectors(), as
    the reference and tray markers can be from different ArUco dictionaries.
    Returns (tray, topdown) where tray has 'centre' (x, y), 'yaw' and 'corners'
    in base_frame, and topdown is the annotated top-down image. Raises
    ValueError if the reference or tray markers are not all found.
    """
    reference_detector, tray_detector = detectors

    # 1. Homography from the reference markers in the photo
    to_table = pixel_to_table_homography(
        reference_detector.detect(photo), params['reference_ids'], params['reference_xy'])

    # 2. Warp to a top-down image. table_to_px places the table area covered by
    #    the reference markers (plus margin) on the canvas: x right, y up
    ref_xy = np.reshape(params['reference_xy'], (-1, 2))
    x_min, y_min = ref_xy.min(axis=0) - margin
    x_max, y_max = ref_xy.max(axis=0) + margin
    s = px_per_m
    table_to_px = np.array([[s, 0.0, -x_min * s],
                            [0.0, -s, y_max * s],
                            [0.0, 0.0, 1.0]])
    size = (int(round((x_max - x_min) * s)), int(round((y_max - y_min) * s)))
    topdown = cv2.warpPerspective(photo, table_to_px @ to_table, size)

    # 3. Detect the tray markers again in the top-down image
    seen = {m.id: m for m in tray_detector.detect(topdown) if m.id in params['tray_ids']}
    missing = [i for i in params['tray_ids'] if i not in seen]
    if missing:
        raise ValueError(f'tray markers not found in the top-down image: {missing}')

    # 4. Top-down pixels -> metres (undo table_to_px), then centre and yaw
    px_to_table = np.linalg.inv(table_to_px)
    corners = {}
    for i in params['tray_ids']:
        x, y = cv2.perspectiveTransform(np.float32([[seen[i].center]]), px_to_table)[0][0]
        corners[i] = (float(x), float(y))
    tray = tray_from_corners(corners, params['tray_x_axis_pairs'])

    # Draw the reference markers too (found with their own dictionary)
    drawn = dict(seen)
    drawn.update({m.id: m for m in reference_detector.detect(topdown)
                  if m.id in params['reference_ids']})
    _draw_topdown(topdown, table_to_px, (x_min, y_min, x_max, y_max), drawn, tray, params)
    return tray, topdown


def _draw_topdown(img, table_to_px, bounds, seen, tray, params):
    """Draws a 10 cm grid in base_frame, the markers, tray outline and centre."""
    x_min, y_min, x_max, y_max = bounds
    to_px = lambda p: tuple(int(v) for v in table_to_px.dot([p[0], p[1], 1.0])[:2])  # noqa: E731
    for gx in np.arange(math.ceil(x_min * 10) / 10, x_max, 0.1):
        cv2.line(img, to_px((gx, y_min)), to_px((gx, y_max)), (200, 200, 200), 1)
        cv2.putText(img, f'x={gx:.1f}', to_px((gx + 0.005, y_min + 0.01)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    for gy in np.arange(math.ceil(y_min * 10) / 10, y_max, 0.1):
        cv2.line(img, to_px((x_min, gy)), to_px((x_max, gy)), (200, 200, 200), 1)
        cv2.putText(img, f'y={gy:.1f}', to_px((x_min + 0.005, gy + 0.005)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    for m in seen.values():
        colour = (0, 200, 0) if m.id in params['tray_ids'] else (255, 150, 0)
        cv2.polylines(img, [np.int32(m.corners)], True, colour, 2)
        cv2.putText(img, str(m.id), tuple(np.int32(m.center)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
    pairs = np.reshape(params['tray_x_axis_pairs'], (-1, 2))
    outline = [pairs[0][0], pairs[0][1], pairs[1][1], pairs[1][0]]   # e.g. 2, 0, 1, 3
    cv2.polylines(img, [np.int32([seen[i].center for i in outline])], True, (0, 0, 255), 2)
    x, y = tray['centre']
    cv2.drawMarker(img, to_px((x, y)), (0, 0, 255), cv2.MARKER_CROSS, 40, 3)
    cv2.putText(img, f'centre ({x:.3f}, {y:.3f})', to_px((x + 0.015, y + 0.015)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)


def make_detectors(params):
    """ArUco detectors for the reference markers and the tray markers, each fixed
    to its printed dictionary (they may differ, e.g. 4x4 reference markers and
    original 5x5 tray markers)."""
    return (ArucoDetector(ArucoParams(dictionary=params['reference_dictionary'])),
            ArucoDetector(ArucoParams(dictionary=params['tray_dictionary'])))


class TrayLocaliserNode(Node):
    def __init__(self):
        super().__init__('tray_localiser')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.declare_parameter('base_frame', 'base')
        self.declare_parameter('image_topic', '/overhead_camera/image_raw')
        self.declare_parameter('frame_timeout', 3.0)
        self.declare_parameter('debug_image', '')

        # The service waits for a new frame while the image callback keeps
        # receiving them, so both run in a reentrant group on several threads
        group = ReentrantCallbackGroup()
        self._frame_ready = threading.Condition()
        self._frame = None            # latest Image message
        self._frame_arrived = 0.0     # when it arrived (time.monotonic)

        self.sub = self.create_subscription(
            Image, self.get_parameter('image_topic').value, self._on_image,
            qos_profile_sensor_data, callback_group=group)
        self.srv = self.create_service(
            LocateTray, '/locate_tray', self._on_locate, callback_group=group)
        self.pub_pose = self.create_publisher(PoseStamped, '~/tray_pose', 10)
        self.get_logger().info('Tray localiser ready on /locate_tray')

    def _on_image(self, msg: Image):
        with self._frame_ready:
            self._frame = msg
            self._frame_arrived = time.monotonic()
            self._frame_ready.notify_all()

    def _take_picture(self):
        """Waits for a frame that arrives after this call (so not one taken
        while the arm was still moving), or returns None after frame_timeout."""
        asked = time.monotonic()
        deadline = asked + float(self.get_parameter('frame_timeout').value)
        with self._frame_ready:
            while self._frame is None or self._frame_arrived <= asked:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0 or not self._frame_ready.wait(remaining):
                    return None
            return self._frame

    def _on_locate(self, request, response):
        params = {name: self.get_parameter(name).value for name in DEFAULTS}

        msg = self._take_picture()
        if msg is None:
            response.success = False
            response.message = (f'no image on {self.get_parameter("image_topic").value} '
                                f'within {self.get_parameter("frame_timeout").value} s')
            self.get_logger().error(response.message)
            return response

        try:
            tray, topdown = locate_tray_in_photo(imgmsg_to_bgr(msg), params,
                                                 make_detectors(params))
        except ValueError as e:
            response.success = False
            response.message = f'tray not located: {e}'
            self.get_logger().warn(response.message)
            return response

        debug_image = self.get_parameter('debug_image').value
        if debug_image:
            cv2.imwrite(debug_image, topdown)

        x, y = tray['centre']
        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = self.get_parameter('base_frame').value
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.position.z = float(params['table_z'])
        pose.pose.orientation.z = math.sin(tray['yaw'] / 2.0)
        pose.pose.orientation.w = math.cos(tray['yaw'] / 2.0)
        self.pub_pose.publish(pose)

        response.success = True
        response.tray_pose = pose
        response.message = (f'tray centre ({x:.3f}, {y:.3f}) m, '
                            f'yaw {math.degrees(tray["yaw"]):.1f} deg')
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = TrayLocaliserNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# ---------------------------------------------------------------------- #
def _params_from_yaml(path):
    """tray_localiser parameters from a ROS params file, over DEFAULTS."""
    params = dict(DEFAULTS)
    if path:
        with open(path) as f:
            params.update(yaml.safe_load(f).get('tray_localiser', {})
                          .get('ros__parameters', {}))
    return params


def image_main():
    """Runs the same steps as the service on a photo file and saves the top-down image."""
    ap = argparse.ArgumentParser(description=image_main.__doc__)
    ap.add_argument('image')
    ap.add_argument('--params', help='ROS params yaml with a tray_localiser section')
    ap.add_argument('--px-per-m', type=float, default=1000.0,
                    help='scale of the top-down image (default 1000: 1 px = 1 mm)')
    ap.add_argument('--margin', type=float, default=0.10,
                    help='extra table shown around the reference markers, in m')
    ap.add_argument('--out', help='top-down image path (default: <image>_topdown.png)')
    args = ap.parse_args()
    params = _params_from_yaml(args.params)

    photo = cv2.imread(args.image)
    if photo is None:
        raise SystemExit(f'cannot read {args.image}')
    try:
        tray, topdown = locate_tray_in_photo(photo, params, make_detectors(params),
                                             args.px_per_m, args.margin)
    except ValueError as e:
        raise SystemExit(str(e))

    x, y = tray['centre']
    print('tray corners in base frame (m):')
    for i, (cx, cy) in tray['corners'].items():
        print(f'  id {i}: ({cx:+.3f}, {cy:+.3f})')
    print(f'tray centre: ({x:+.3f}, {y:+.3f}, {params["table_z"]:+.3f}) m, '
          f'{math.hypot(x, y):.3f} m from the base')
    print(f'tray yaw:    {math.degrees(tray["yaw"]):+.1f} deg')
    out = args.out or os.path.splitext(args.image)[0] + '_topdown.png'
    cv2.imwrite(out, topdown)
    print(f'top-down image ({topdown.shape[1]} x {topdown.shape[0]} px):', out)


if __name__ == '__main__':
    main()
