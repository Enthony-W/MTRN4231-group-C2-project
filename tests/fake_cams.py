"""MVP sim: a synthetic overhead photo (reference, tray and rack ArUco markers)
for tray_localiser, and Tony's GUI output (/fastener_detector/pieces in the
tray_markers frame). A piece disappears when the magnet switches on.

Fault options (environment variables, for run_error_tests.sh):
  FC_NO_IMAGE=1      no overhead photo at all
  FC_HIDE=tray|rack  leave those markers out of the photo
  FC_SWAP_TRAY=1     tray markers stuck in the wrong order (1 and 3 swapped)
  FC_NO_PIECES=1     the GUI publishes nothing
  FC_N=<n>           number of pieces (default 3, max 12)
  FC_DROP_EVERY=<k>  every k-th lift drops the piece back (0 = never)
  FC_NEVER_LIFT=1    the magnet never picks anything up
  FC_RACK=x,y,yaw    where the rack really is (default -0.76,-0.09,-1.53:
                     20 cm further from the robot than the lab's -0.56, with
                     more room around the bins for the arm in sim)"""
import json, math, os, sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Float32
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
sys.path.insert(0, sys.argv[1])          # CameraPerception/test
from test_tray_rack_localiser import make_scene, rot
from fastener_detector.image_utils import cv2_to_imgmsg

E = os.environ.get
TRAY_C, TRAY_YAW = (-0.48, -0.45), 0.3
RACK = tuple(float(v) for v in E('FC_RACK', '-0.76,-0.09,-1.53').split(','))
TYPES = ['hex_screw', 'hex_bolt', 'washer']
SPOTS = [(0.06, 0.05), (0.13, 0.11), (0.20, 0.06), (0.06, 0.13), (0.20, 0.13),
         (0.10, 0.08), (0.17, 0.09), (0.04, 0.09), (0.23, 0.10), (0.13, 0.04),
         (0.09, 0.14), (0.16, 0.14)]
N = min(int(E('FC_N', '3')), len(SPOTS))
PIECES = [(TYPES[i % 3], SPOTS[i][0], SPOTS[i][1], 0.9 - 0.05 * i) for i in range(N)]
DROP_EVERY = int(E('FC_DROP_EVERY', '0'))


class Fake(Node):
    def __init__(self):
        super().__init__('fake_cams')
        self.img, _, self.tray_xy = make_scene(
            TRAY_C, TRAY_YAW, RACK, hide=E('FC_HIDE', ''), swap=E('FC_SWAP_TRAY') == '1')
        self.lifts = 0
        # ~900 px wide, like video_source's max_width: full-size frames get
        # dropped between nodes with best-effort camera QoS
        import cv2
        self.img = cv2.resize(self.img, None, fx=0.7, fy=0.7, interpolation=cv2.INTER_AREA)
        self.pieces = list(PIECES)
        self.mag = 0.0
        self.pub_img = self.create_publisher(Image, '/overhead_camera/image_raw',
                                             qos_profile_sensor_data)
        self.pub = self.create_publisher(Detection3DArray, '/fastener_detector/pieces', 10)
        # what Tony's GUI shows for camera 1 (annotated JPEG)
        self.pub_cam1 = self.create_publisher(
            CompressedImage, '/fastener_detector/annotated_image/compressed', qos_profile_sensor_data)
        self.create_subscription(Float32, '/magnet_strength', self.on_mag, 10)
        self.create_timer(0.5, self.tick)
        o = np.asarray(self.tray_xy[0]); R = rot(TRAY_YAW)
        for lab, x, y, _ in PIECES:
            b = o + R @ (x, y)
            self.get_logger().info(f'EXPECT {lab} at base ({b[0]:.3f}, {b[1]:.3f})')
        self.get_logger().info(f'EXPECT rack at ({RACK[0]:.3f}, {RACK[1]:.3f}) yaw '
                               f'{math.degrees(RACK[2]):.1f} deg')

    def on_mag(self, m):
        if m.data > 0.0 and self.mag <= 0.0 and self.pieces and E('FC_NEVER_LIFT') != '1':
            self.lifts += 1
            if DROP_EVERY and self.lifts % DROP_EVERY == 0:
                self.get_logger().info('magnet on: piece dropped straight back')
            else:
                gone = self.pieces.pop(0)
                self.get_logger().info(f'magnet on: {gone[0]} lifted')
        self.mag = m.data

    def tick(self):
        now = self.get_clock().now().to_msg()
        if E('FC_NO_IMAGE') != '1':
            self.pub_img.publish(cv2_to_imgmsg(self.img, now, 'overhead_camera'))
        if E('FC_NO_PIECES') == '1':
            return
        self.publish_cam1(now)
        msg = Detection3DArray()
        msg.header.stamp = now
        msg.header.frame_id = 'tray_markers'
        for lab, x, y, sc in self.pieces:
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id, h.hypothesis.score = lab, sc
            h.pose.pose.position.x, h.pose.pose.position.y = x, y
            h.pose.pose.orientation.w = 1.0
            d = Detection3D(); d.header = msg.header; d.id = lab
            d.bbox.center = h.pose.pose; d.results.append(h)
            msg.detections.append(d)
        self.pub.publish(msg)


def _cam1_image(pieces):
    import cv2
    img = np.full((360, 540, 3), 235, np.uint8)
    cv2.rectangle(img, (20, 20), (520, 340), (60, 60, 60), 2)
    colours = {'hex_screw': (0, 120, 255), 'hex_bolt': (200, 80, 0), 'washer': (0, 160, 0)}
    for lab, x, y, sc in pieces:
        u, v = int(20 + x / 0.27 * 500), int(340 - y / 0.18 * 320)
        cv2.circle(img, (u, v), 14, colours[lab], 3)
        cv2.putText(img, f'{lab} {sc:.2f}', (u - 40, v - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    colours[lab], 1, cv2.LINE_AA)
    cv2.putText(img, f'[sim] camera 1: {len(pieces)} pieces', (30, 50),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 1, cv2.LINE_AA)
    return cv2.imencode('.jpg', img)[1].tobytes()


def _publish_cam1(self, now):
    m = CompressedImage()
    m.header.stamp = now
    m.format = 'jpeg'
    m.data = _cam1_image(self.pieces)
    self.pub_cam1.publish(m)


Fake.publish_cam1 = _publish_cam1
rclpy.init(); rclpy.spin(Fake())
