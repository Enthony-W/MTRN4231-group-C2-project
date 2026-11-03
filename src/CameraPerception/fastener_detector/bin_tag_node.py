"""Reads the ArUco tag on each storage bin and works out what is stored where.

Every bin has a tag on its front face (below its slot). The tag ID says
which fastener type the bin holds (tag_types, e.g. 20 = hex_screw). The
wrist camera sees the tags from the scan pose; each tag's 3D position is
moved into the robot's base frame with TF and matched to the nearest bin
frame (bin_0 ... bin_8, from scene_visualiser): each bin's tag is expected
at tag_offset_m in its bin frame (30 mm below the slot, on the front face),
and the tag is given to the bin whose expected spot is closest.

Subscribes:  image_topic           sensor_msgs/Image (wrist camera)
             camera_info_topic     sensor_msgs/CameraInfo (optional: calibration)
Publishes:   /cell/bin_tags        std_msgs/String, JSON {"bin_0": "hex_screw", ...}
                                   (latched; only bins with a tag seen are listed)
             ~/annotated_image     sensor_msgs/Image (tags + matched bin drawn)

A bin keeps its type until a different tag is seen on it. One bin per type:
if a type's tag turns up on another bin (bins swapped), the newest wins.
To avoid false matches, tags are only used while the camera is still
(the arm is not moving), the match must be clear (the next-nearest bin at
least twice as far) and the same bin must be seen confirm_checks times.
"""
import json
from typing import Dict, Optional

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException

from .aruco import ArucoDetector, ArucoParams, draw_markers
from .image_utils import cv2_to_imgmsg, imgmsg_to_bgr


def parse_tag_types(text: str) -> Dict[int, str]:
    """'20:hex_screw, 21:hex_bolt' -> {20: 'hex_screw', 21: 'hex_bolt'}"""
    out = {}
    for part in text.replace(';', ',').split(','):
        if ':' in part:
            k, v = part.split(':', 1)
            out[int(k.strip())] = v.strip()
    return out


def quat_to_matrix(x, y, z, w) -> np.ndarray:
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class BinTagNode(Node):
    def __init__(self):
        super().__init__('bin_tag_detector')
        p = self.declare_parameter
        p('image_topic', '/wrist/color/image_raw')
        p('camera_info_topic', '/wrist/color/camera_info')
        p('camera_frame', 'wrist_camera_optical')
        p('base_frame', 'base')
        p('bin_frame_prefix', 'bin_')
        p('num_bins', 9)
        p('tag_types', '20:hex_screw, 21:hex_bolt, 22:washer')
        p('tag_size_m', 0.020)           # printed black square side
        p('dictionary', 'DICT_4X4_50')
        # where the tag sits in its bin's frame (x points down, z into the
        # bin): 30 mm below the slot on the front face. Rows are 61 mm apart.
        p('tag_offset_m', [0.030, 0.0, -0.012])
        p('match_dist_m', 0.03)          # tag must be this close to that spot
        p('confirm_checks', 3)           # same bin this many images in a row
        p('still_mm', 1.0)               # camera moved less than this between images = still
        # calibration if there is no camera_info (0 = rough guess from image size)
        p('fx', 0.0)
        p('fy', 0.0)
        p('cx', 0.0)
        p('cy', 0.0)

        self.tag_types = parse_tag_types(self.get_parameter('tag_types').value)
        self.aruco = ArucoDetector(ArucoParams(
            dictionary=self.get_parameter('dictionary').value,
            marker_length_m=float(self.get_parameter('tag_size_m').value),
            fx=float(self.get_parameter('fx').value),
            fy=float(self.get_parameter('fy').value),
            cx=float(self.get_parameter('cx').value),
            cy=float(self.get_parameter('cy').value)))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.bins: Dict[str, str] = {}      # bin frame -> fastener type
        self.pending: Dict[int, list] = {}   # tag id -> [bin, count]
        self.last_cam: Optional[np.ndarray] = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_tags = self.create_publisher(String, '/cell/bin_tags', latched)
        self.pub_img = self.create_publisher(Image, '~/annotated_image',
                                             qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo,
                                 self.get_parameter('camera_info_topic').value,
                                 self.on_info, qos_profile_sensor_data)
        self.get_logger().info(
            f'bin tag detector ready: tags {self.tag_types}, '
            f'image {self.get_parameter("image_topic").value}')

    # ------------------------------------------------------------------ #
    def on_info(self, msg: CameraInfo):
        a = self.aruco.params
        if msg.k[0] > 0 and a.fx <= 0:
            a.fx, a.fy, a.cx, a.cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
            self.get_logger().info('using camera_info calibration')

    def lookup(self, target: str, source: str, stamp) -> Optional[np.ndarray]:
        """4x4 transform taking points in `source` to `target`."""
        try:
            t = self.tf_buffer.lookup_transform(target, source, stamp)
        except TransformException:
            try:
                t = self.tf_buffer.lookup_transform(target, source, Time())
            except TransformException:
                return None
        q = t.transform.rotation
        T = np.eye(4)
        T[:3, :3] = quat_to_matrix(q.x, q.y, q.z, q.w)
        tr = t.transform.translation
        T[:3, 3] = [tr.x, tr.y, tr.z]
        return T

    def nearest_bin(self, p_base: np.ndarray, base: str):
        """Bin whose expected tag spot is nearest, if near enough and clearly
        nearer than the next one. Returns (bin or None, distance)."""
        prefix = self.get_parameter('bin_frame_prefix').value
        off = np.array(self.get_parameter('tag_offset_m').value, float)
        dists = []
        for i in range(int(self.get_parameter('num_bins').value)):
            T = self.lookup(base, f'{prefix}{i}', Time())
            if T is None:
                continue
            expected = T[:3, :3] @ off + T[:3, 3]
            dists.append((float(np.linalg.norm(expected - p_base)), f'{prefix}{i}'))
        if not dists:
            return None, float('inf')
        dists.sort()
        d, name = dists[0]
        if d > float(self.get_parameter('match_dist_m').value):
            return None, d
        if len(dists) > 1 and dists[1][0] < 2.0 * d:
            return None, d              # ambiguous between two bins
        return name, d

    def on_image(self, msg: Image):
        try:
            img = imgmsg_to_bgr(msg)
        except ValueError as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            return
        markers = [m for m in self.aruco.detect(img) if m.id in self.tag_types]
        base = self.get_parameter('base_frame').value
        # our URDF frame for the camera (the driver's own frame names, e.g.
        # camera_color_optical_frame, are not attached to the robot)
        cam = self.get_parameter('camera_frame').value or msg.header.frame_id
        T_bc = self.lookup(base, cam, Time.from_msg(msg.header.stamp))
        changed = False
        still = False
        if T_bc is not None:
            if self.last_cam is not None:
                moved = np.linalg.norm(T_bc[:3, 3] - self.last_cam) * 1000.0
                still = moved < float(self.get_parameter('still_mm').value)
            self.last_cam = T_bc[:3, 3].copy()
        out = draw_markers(img.copy(), markers)
        for m in markers:
            if m.tvec is None:
                continue
            label = self.tag_types[m.id]
            text = f'{m.id}:{label}'
            if T_bc is not None:
                p_base = T_bc[:3, :3] @ m.tvec + T_bc[:3, 3]
                bin_name, d = self.nearest_bin(p_base, base)
                if bin_name is not None and not still:
                    text += f' -> {bin_name}? (camera moving)'
                    self.pending.pop(m.id, None)
                elif bin_name is not None:
                    text += f' -> {bin_name}'
                    pend = self.pending.get(m.id)
                    if pend is None or pend[0] != bin_name:
                        pend = self.pending[m.id] = [bin_name, 0]
                    pend[1] += 1
                    confirmed = pend[1] >= int(self.get_parameter('confirm_checks').value)
                    if confirmed and self.bins.get(bin_name) != label:
                        # one bin per type: drop it from wherever it was
                        for b in [b for b, t in self.bins.items() if t == label]:
                            del self.bins[b]
                        self.bins[bin_name] = label
                        changed = True
                        self.get_logger().info(
                            f'tag {m.id} ({label}) on {bin_name} ({d * 1000:.0f} mm)')
                else:
                    text += ' (no bin near)'
            c = tuple(int(v) for v in m.corners[0])
            cv2.putText(out, text, (c[0], c[1] - 6), cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, (0, 255, 0), 1, cv2.LINE_AA)
        if T_bc is None:
            self.get_logger().warn(
                f'no TF {base} -> {cam}: tags seen but not placed',
                throttle_duration_sec=5.0)
        if changed:
            self.pub_tags.publish(String(data=json.dumps(dict(sorted(self.bins.items())))))
        if self.pub_img.get_subscription_count() > 0:
            self.pub_img.publish(cv2_to_imgmsg(out, msg.header.stamp, cam))


def main(args=None):
    rclpy.init(args=args)
    node = BinTagNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
