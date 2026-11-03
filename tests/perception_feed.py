# Drives Tony's FastenerRosNode with a fixed tray pose and two pieces (no cameras)
import time, threading, rclpy
from rclpy.executors import SingleThreadedExecutor
from fastener_detector.gui_node import FastenerRosNode
from fastener_detector.coordinates import TrayPose
rclpy.init(); node = FastenerRosNode()
ex = SingleThreadedExecutor(); ex.add_node(node); threading.Thread(target=ex.spin, daemon=True).start()
res = {'pieces': [{'label': 'hex_screw', 'score': 0.9, 'local_mm': [100.0, 50.0], 'local_angle_deg': 0.0},
                  {'label': 'washer', 'score': 0.7, 'local_mm': [200.0, 120.0]}],
       'target': None, 'remaining': {}, 'tray_markers_seen': [0, 1, 2, 3], 'status': 'ok'}
class P: pass
t0 = time.time()
while time.time() - t0 < 25:
    p = P(); p.ox, p.oy, p.angle = -615.0, -570.0, 0.0
    node.publish_tray(p)
    node.publish_target(res)
    time.sleep(0.2)
rclpy.shutdown()
