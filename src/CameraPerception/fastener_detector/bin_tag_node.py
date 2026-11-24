"""Reads the ArUco marker on each storage bin: which marker is in which bin slot.

Every bin carries one marker (IDs 20-28, DICT_4X4_50, 25 mm) on a 46 x 33 mm
card hooked over the bottom lip of its slot, hanging flat on the front face
(marker centre 34.2 mm below the slot centre). The operator gives
each fastener type a marker in the control panel (scene_visualiser keeps
that list), so a bin can be moved to any slot and its parts still follow it.

task_manager moves the wrist camera to the bin scan pose (all 9 bins in
view) and calls ~/scan. For scan_time_s this node takes the pictures in
which the camera is still, turns each marker into a point in the robot's
base frame with TF and gives it to the bin slot (bin_0 ... bin_8, from
scene_visualiser) whose marker spot (tag_offset_m in the bin frame) is
nearest.

The wrist camera's focal length is not known exactly, and a wrong focal
length puts every marker too near or too far along its line of sight (the
sideways position does not depend on it). So for each picture one scale
along the line of sight is fitted that puts the markers best onto the bin
spots - the markers all sit on the rack's front face, so only one scale
fits - and the fitted focal length is logged.

Service:     /bin_tags/scan        std_srvs/Trigger
             message = JSON {"bin_0": 20, "bin_4": 23, ...} (slots with a
             marker seen); success false if no picture could be used
Publishes:   /cell/bin_markers     std_msgs/String, the same JSON (latched)
             ~/annotated_image     sensor_msgs/Image (markers + their bin)
Subscribes:  image_topic           sensor_msgs/Image (wrist camera)
             camera_info_topic     sensor_msgs/CameraInfo (optional)
"""
import json
import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .aruco import ArucoDetector, ArucoParams, draw_markers
from .image_utils import cv2_to_imgmsg, imgmsg_to_bgr


def parse_ids(text: str) -> List[int]:
    """'20-28' or '20, 21, 25' (or a mix) -> sorted list of ids."""
    out = set()
    for part in str(text).replace(';', ',').split(','):
        part = part.strip()
        if not part:
            continue
        if '-' in part:
            a, b = part.split('-', 1)
            out.update(range(int(a), int(b) + 1))
        else:
            out.add(int(part))
    return sorted(out)


def quat_to_matrix(x, y, z, w) -> np.ndarray:
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def match_markers(points_cam: Dict[int, np.ndarray], T_base_cam: np.ndarray,
                  spots: Dict[int, np.ndarray], match_dist: float,
                  scales: Sequence[float] = np.linspace(0.5, 2.0, 301)
                  ) -> Tuple[Dict[int, int], float, Dict[int, float]]:
    """Gives each marker a bin slot.

    points_cam: marker id -> marker centre in the camera frame (m), from
        solvePnP with a possibly wrong focal length
    T_base_cam: 4x4, camera frame -> base
    spots: bin index -> where that bin's marker should be, in base
    Returns ({marker id: bin index}, fitted depth scale, {marker id: error m}).
    A marker is only given a bin if it is within match_dist of its spot,
    clearly nearer to it than to any other spot, and no other marker claims
    the same bin.
    """
    if not points_cam or not spots:
        return {}, 1.0, {}
    ids = list(points_cam)
    P = np.array([points_cam[i] for i in ids], float)        # N x 3
    bins = list(spots)
    S = np.array([spots[b] for b in bins], float)              # M x 3
    R, t = T_base_cam[:3, :3], T_base_cam[:3, 3]
    cap = 3.0 * match_dist

    def place(c):
        Q = P.copy()
        Q[:, 2] *= c                    # only the depth depends on the focal length
        return Q @ R.T + t

    best_c, best_cost = 1.0, None
    for c in scales:
        d = np.linalg.norm(place(c)[:, None, :] - S[None, :, :], axis=2)
        cost = float(np.minimum(d.min(axis=1), cap).sum())
        if best_cost is None or cost < best_cost - 1e-9:
            best_c, best_cost = float(c), cost
    d = np.linalg.norm(place(best_c)[:, None, :] - S[None, :, :], axis=2)
    out: Dict[int, int] = {}
    errors: Dict[int, float] = {}
    claimed: Dict[int, List[int]] = {}
    for k, mid in enumerate(ids):
        order = np.argsort(d[k])
        near = float(d[k, order[0]])
        errors[mid] = near
        if near > match_dist:
            continue
        if len(order) > 1 and float(d[k, order[1]]) < 1.5 * near:
            continue                    # between two bins
        claimed.setdefault(bins[order[0]], []).append(mid)
    for b, mids in claimed.items():
        if len(mids) == 1:
            out[mids[0]] = b
    return out, best_c, errors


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
        p('marker_ids', '20-28')         # the bin markers; others are ignored
        p('tag_size_m', 0.025)           # printed black square side
        p('dictionary', 'DICT_4X4_50')
        # Marker centre in its bin's frame (bin_N: x down, z into the bin
        # 10 deg below horizontal, origin 12 mm inside the slot): centred
        # 34.2 mm below the slot centre (card hung from the slot's bottom lip:
        # 17.7 mm half-slot + 16.5 mm half-card), on the front face (bin_targets.yaml)
        p('tag_offset_m', [0.0337, 0.0, -0.0060])
        p('match_dist_m', 0.03)          # marker must be this close to its spot
        p('still_mm', 1.0)               # camera moved less than this between images = still
        p('scan_time_s', 2.0)            # how long ~/scan looks
        p('scan_extra_s', 4.0)           # longest extra wait for still pictures
        p('min_votes', 2)                # still pictures a bin's marker must be seen in
        # calibration if there is no camera_info (0 = rough guess; the depth
        # fit above copes with a wrong focal length)
        p('fx', 0.0)
        p('fy', 0.0)
        p('cx', 0.0)
        p('cy', 0.0)

        self.ids = set(parse_ids(self.get_parameter('marker_ids').value))
        self.aruco = ArucoDetector(ArucoParams(
            enabled=True,
            dictionary=self.get_parameter('dictionary').value,
            marker_length_m=float(self.get_parameter('tag_size_m').value),
            fx=float(self.get_parameter('fx').value),
            fy=float(self.get_parameter('fy').value),
            cx=float(self.get_parameter('cx').value),
            cy=float(self.get_parameter('cy').value),
            mask_margin=0.0))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.last_cam: Optional[np.ndarray] = None
        self.lock = threading.Lock()
        self.collecting = False
        self.votes: Dict[int, Dict[int, int]] = {}   # bin -> {marker id: pictures}
        self.used_images = 0
        self.scales: List[float] = []
        self.last_image_t = 0.0
        self.stats = {}

        group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_markers = self.create_publisher(String, '/cell/bin_markers', latched)
        self.pub_img = self.create_publisher(Image, '~/annotated_image',
                                             qos_profile_sensor_data)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.on_image, qos_profile_sensor_data,
                                 callback_group=group)
        self.create_subscription(CameraInfo,
                                 self.get_parameter('camera_info_topic').value,
                                 self.on_info, qos_profile_sensor_data,
                                 callback_group=group)
        self.create_service(Trigger, '/bin_tags/scan', self.on_scan,
                            callback_group=group)
        self.get_logger().info(
            f'bin marker reader ready: ids {sorted(self.ids)}, '
            f'image {self.get_parameter("image_topic").value}, service /bin_tags/scan')

    # ------------------------------------------------------------------ #
    def on_info(self, msg: CameraInfo):
        a = self.aruco.params
        if msg.k[0] > 0 and a.fx <= 0:
            a.fx, a.fy, a.cx, a.cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
            self.get_logger().info('using camera_info calibration')

    def lookup(self, target: str, source: str, stamp=None) -> Optional[np.ndarray]:
        """4x4 transform taking points in `source` to `target`."""
        t = None
        for when in ([stamp] if stamp is not None else []) + [Time()]:
            try:
                t = self.tf_buffer.lookup_transform(target, source, when)
                break
            except TransformException:
                continue
        if t is None:
            return None
        q = t.transform.rotation
        T = np.eye(4)
        T[:3, :3] = quat_to_matrix(q.x, q.y, q.z, q.w)
        tr = t.transform.translation
        T[:3, 3] = [tr.x, tr.y, tr.z]
        return T

    def spots(self, base: str) -> Dict[int, np.ndarray]:
        """Bin index -> where its marker should be, in base."""
        prefix = self.get_parameter('bin_frame_prefix').value
        off = np.array(self.get_parameter('tag_offset_m').value, float)
        out = {}
        for i in range(int(self.get_parameter('num_bins').value)):
            T = self.lookup(base, f'{prefix}{i}')
            if T is not None:
                out[i] = T[:3, :3] @ off + T[:3, 3]
        return out

    # ------------------------------------------------------------------ #
    def on_scan(self, request, response):
        with self.lock:
            self.votes, self.used_images, self.scales = {}, 0, []
            self.stats = {'images': 0, 'still': 0, 'no_tf': 0, 'no_bins': 0,
                          'other_ids': set(), 'bin_ids': set(), 'unmatched': {}}
            self.collecting = True
        t0 = time.monotonic()
        t_end = t0 + float(self.get_parameter('scan_time_s').value)
        # up to scan_extra_s longer if too few still pictures came in yet
        # (just started, camera still settling)
        t_max = t_end + float(self.get_parameter('scan_extra_s').value)
        need_used = int(self.get_parameter('min_votes').value)
        while rclpy.ok():
            now = time.monotonic()
            with self.lock:
                used = self.used_images
            if now >= t_max or (now >= t_end and used >= need_used):
                break
            time.sleep(0.05)
        with self.lock:
            self.collecting = False
            votes, used, scales = self.votes, self.used_images, self.scales
            st = self.stats
        if used == 0:
            response.success = False
            response.message = self.explain_failure(st)
            self.get_logger().error('Bin scan: ' + response.message)
            return response
        need = min(int(self.get_parameter('min_votes').value), used)
        result: Dict[str, int] = {}
        taken = set()
        for b in sorted(votes):
            mid, n = max(votes[b].items(), key=lambda kv: kv[1])
            if n >= need and mid not in taken:
                result[f'{self.get_parameter("bin_frame_prefix").value}{b}'] = mid
                taken.add(mid)
        text = json.dumps(result)
        self.pub_markers.publish(String(data=text))
        fx_note = ''
        if scales and self.aruco.params.fx <= 0:
            fx_note = (f', fitted wrist camera fx ~{np.median(scales):.2f} x '
                       'the guess (set fx to make it exact)')
        self.get_logger().info(f'Bin scan ({used} pictures{fx_note}): {text}')
        response.success = True
        response.message = text
        return response

    def explain_failure(self, st) -> str:
        """Why no picture could be used, from what the scan saw."""
        topic = self.get_parameter('image_topic').value
        if st['images'] == 0:
            return (f'no images on {topic} - is the wrist camera stream running '
                    '(start_detector.sh / fastenercam :8082) and the wrist_video_source '
                    'node (bin_tags.launch.py)?')
        if st['no_tf'] >= st['images']:
            return (f"{st['images']} images but no TF base -> "
                    f"{self.get_parameter('camera_frame').value} (robot_state_publisher?)")
        if st['no_bins'] >= st['images']:
            return (f"{st['images']} images but no bin frames "
                    f"({self.get_parameter('bin_frame_prefix').value}0..8) - rack not located?")
        if st['still'] == 0:
            return f"{st['images']} images, but the camera was never still (arm moving?)"
        if not st['bin_ids']:
            other = sorted(st['other_ids'])
            return (f"{st['still']} still images, but no bin marker "
                    f"({min(self.ids)}-{max(self.ids)}) detected"
                    + (f'; other markers seen: {other}' if other else '; no markers at all')
                    + ' - are the bins in view (Cameras tab, Wrist - bin markers)? '
                    'Markers too small/blurred, or wrong tag_size_m/dictionary?')
        um = ', '.join(f'{k}: {v * 1000:.0f} mm off' for k, v in sorted(st['unmatched'].items()))
        return (f"bin markers {sorted(st['bin_ids'])} seen but none matched a bin slot"
                f" ({um}) - rack pose wrong, or tag_offset_m / tag_size_m not right?")

    def on_image(self, msg: Image):
        self.last_image_t = time.monotonic()
        try:
            img = imgmsg_to_bgr(msg)
        except ValueError as e:
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            return
        all_markers = self.aruco.detect(img)
        markers = [m for m in all_markers if m.id in self.ids]
        base = self.get_parameter('base_frame').value
        # our URDF frame for the camera (the driver's own frame names are not
        # attached to the robot)
        cam = self.get_parameter('camera_frame').value or msg.header.frame_id
        T_bc = self.lookup(base, cam, Time.from_msg(msg.header.stamp))
        still = False
        if T_bc is not None:
            if self.last_cam is not None:
                moved = np.linalg.norm(T_bc[:3, 3] - self.last_cam) * 1000.0
                still = moved < float(self.get_parameter('still_mm').value)
            self.last_cam = T_bc[:3, 3].copy()
        else:
            self.get_logger().warn(f'no TF {base} -> {cam}: markers not placed',
                                   throttle_duration_sec=5.0)

        found: Dict[int, int] = {}
        errors: Dict[int, float] = {}
        spots = self.spots(base) if T_bc is not None else {}
        if T_bc is not None and markers and spots:
            pts = {m.id: m.tvec for m in markers if m.tvec is not None}
            found, scale, errors = match_markers(
                pts, T_bc, spots, float(self.get_parameter('match_dist_m').value))
            with self.lock:
                if self.collecting and still:
                    self.used_images += 1
                    self.scales.append(scale)
                    for mid, b in found.items():
                        self.votes.setdefault(b, {})
                        self.votes[b][mid] = self.votes[b].get(mid, 0) + 1
        with self.lock:
            if self.collecting:
                st = self.stats
                st['images'] += 1
                st['no_tf'] += T_bc is None
                st['no_bins'] += T_bc is not None and not spots
                st['still'] += bool(still)
                st['other_ids'].update(m.id for m in all_markers if m.id not in self.ids)
                st['bin_ids'].update(m.id for m in markers)
                for mid, err in errors.items():
                    if mid not in found:
                        st['unmatched'][mid] = min(err, st['unmatched'].get(mid, err))

        if self.pub_img.get_subscription_count() > 0:
            out = draw_markers(img.copy(), markers)
            for m in markers:
                if m.id in found:
                    text = f'{m.id} -> bin_{found[m.id]}'
                    colour = (0, 200, 0)
                else:
                    err = errors.get(m.id)
                    text = f'{m.id}: no bin' + (f' ({err * 1000:.0f} mm)' if err else '')
                    colour = (0, 0, 255)
                c = tuple(int(v) for v in m.corners[0])
                cv2.putText(out, text, (c[0], c[1] - 6), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, colour, 1, cv2.LINE_AA)
            if not still:
                cv2.putText(out, 'camera moving', (10, 24), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, (0, 0, 255), 2, cv2.LINE_AA)
            self.pub_img.publish(cv2_to_imgmsg(out, msg.header.stamp, cam))


def main(args=None):
    rclpy.init(args=args)
    node = BinTagNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
