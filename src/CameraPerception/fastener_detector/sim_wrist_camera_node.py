"""Simulated wrist camera for testing bin_tag_detector without hardware.

Draws the ArUco marker of each bin (sim_tags: 'bin index:marker id') where
the real camera would see it, using TF for the camera and bin poses, and
publishes it as the wrist camera image + camera_info. The markers sit
upright on the bins' front faces (rack front), hung from each slot's bottom
lip (centre 34.2 mm below the slot centre).

Default layout: markers 20-28, with 22 (washer by default) on bin_0 and 20
(hex_screw) on bin_2 - swapped from cell_layout.yaml, so the robot should
follow the markers.
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener, TransformException

from .bin_tag_node import quat_to_matrix
from .image_utils import cv2_to_imgmsg


def parse_sim_tags(text):
    out = {}
    for part in text.replace(';', ',').split(','):
        if ':' in part:
            k, v = part.split(':', 1)
            out[int(k)] = int(v)
    return out


class SimWristCamera(Node):
    def __init__(self):
        super().__init__('sim_wrist_camera')
        p = self.declare_parameter
        p('image_topic', '/wrist/color/image_raw')
        p('camera_info_topic', '/wrist/color/camera_info')
        p('camera_frame', 'wrist_camera_optical')
        p('bin_frame_prefix', 'bin_')
        p('sim_tags', '0:22, 1:21, 2:20, 3:23, 4:24, 5:25, 6:26, 7:27, 8:28')  # bin : marker id
        p('tag_size_m', 0.025)
        # marker centre in the bin frame (as bin_tag_detector's tag_offset_m)
        p('tag_offset_m', [0.0337, 0.0, -0.0060])
        p('rack_frame', 'bin_rack')   # markers stand upright in this frame's x-z plane
        p('dictionary', 'DICT_4X4_50')
        p('width', 640)
        p('height', 480)
        p('fx', 460.0)      # ~70 deg wide at 640 px, like a RealSense D435 colour camera
        p('fy', 460.0)
        p('rate', 5.0)

        self.w = int(self.get_parameter('width').value)
        self.h = int(self.get_parameter('height').value)
        self.K = np.array([[self.get_parameter('fx').value, 0, self.w / 2],
                           [0, self.get_parameter('fy').value, self.h / 2],
                           [0, 0, 1]], float)
        ar = cv2.aruco
        self.dict = ar.getPredefinedDictionary(
            getattr(ar, self.get_parameter('dictionary').value))
        self.tags = parse_sim_tags(self.get_parameter('sim_tags').value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(
            Image, self.get_parameter('image_topic').value, qos_profile_sensor_data)
        self.pub_info = self.create_publisher(
            CameraInfo, self.get_parameter('camera_info_topic').value,
            qos_profile_sensor_data)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.tick)
        self.get_logger().warn(f'[sim] wrist camera with bin tags {self.tags}')

    def marker_image(self, tag_id, px=120):
        gen = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
        m = gen(self.dict, tag_id, px)
        border = px // 4
        return cv2.copyMakeBorder(m, border, border, border, border,
                                  cv2.BORDER_CONSTANT, value=255), border / px

    def transform(self, target, source):
        try:
            t = self.tf_buffer.lookup_transform(target, source, Time())
        except TransformException:
            return None
        T = np.eye(4)
        q = t.transform.rotation
        T[:3, :3] = quat_to_matrix(q.x, q.y, q.z, q.w)
        tr = t.transform.translation
        T[:3, 3] = [tr.x, tr.y, tr.z]
        return T

    def tick(self):
        cam = self.get_parameter('camera_frame').value
        img = np.full((self.h, self.w, 3), 200, np.uint8)
        s = float(self.get_parameter('tag_size_m').value) / 2.0
        off = np.array(self.get_parameter('tag_offset_m').value, float)
        prefix = self.get_parameter('bin_frame_prefix').value
        R_rack = self.transform(cam, self.get_parameter('rack_frame').value)
        if R_rack is None:
            R_rack = np.eye(4)
        up, left = R_rack[:3, 2], R_rack[:3, 0]   # rack +z, rack +x (viewer's left)
        for bin_i, tag_id in self.tags.items():
            T = self.transform(cam, f'{prefix}{bin_i}')     # bin -> camera
            if T is None:
                continue
            marker, bfrac = self.marker_image(tag_id)
            sb = s * (1 + 2 * bfrac)                       # incl. white border
            c = T[:3, :3] @ off + T[:3, 3]
            # printed upright on the front face, seen from in front of the rack
            pts_cam = [c + sb * up + sb * left, c + sb * up - sb * left,
                       c - sb * up - sb * left, c - sb * up + sb * left]   # TL TR BR BL
            if min(p[2] for p in pts_cam) < 0.05:
                continue                                   # behind / too close
            uv = np.array([(self.K @ (p / p[2]))[:2] for p in pts_cam], np.float32)
            hm, wm = marker.shape[:2]
            src = np.array([[0, 0], [wm, 0], [wm, hm], [0, hm]], np.float32)
            H = cv2.getPerspectiveTransform(src, uv)
            warped = cv2.warpPerspective(marker, H, (self.w, self.h), borderValue=0)
            mask = cv2.warpPerspective(np.full_like(marker, 255), H, (self.w, self.h))
            img[mask > 0] = cv2.cvtColor(warped, cv2.COLOR_GRAY2BGR)[mask > 0]
        now = self.get_clock().now().to_msg()
        self.pub.publish(cv2_to_imgmsg(img, now, cam))
        info = CameraInfo()
        info.header.stamp, info.header.frame_id = now, cam
        info.width, info.height = self.w, self.h
        info.k = [float(v) for v in self.K.reshape(-1)]
        self.pub_info.publish(info)


def main(args=None):
    rclpy.init(args=args)
    node = SimWristCamera()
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
