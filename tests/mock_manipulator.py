"""Mock /manipulate action server: logs every goal the task manager sends, succeeds after 0.3 s.
Applies the same frame check as the real manipulator (frame_id must be 'base')."""
import sys, time, json
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse
from custom_interfaces.action import Manipulate

STRICT = '--strict' in sys.argv

class Mock(Node):
    def __init__(self):
        super().__init__('mock_manipulator')
        self.srv = ActionServer(self, Manipulate, 'manipulate', self.execute,
                                goal_callback=lambda g: GoalResponse.ACCEPT)
    def execute(self, gh):
        g = gh.request
        p = g.target_pose.pose.position
        rec = dict(op=int(g.operation), frame=g.target_pose.header.frame_id,
                   x=round(p.x, 3), y=round(p.y, 3), z=round(p.z, 3),
                   retract=round(g.retract_dist, 3), strength=round(g.strength_percent, 1))
        print('GOAL ' + json.dumps(rec), flush=True)
        time.sleep(0.3)
        res = Manipulate.Result()
        if STRICT and rec['frame'] != 'base':
            res.success = False
            res.message = f"Invalid target frame: expected 'base', received '{rec['frame']}'"
            gh.abort()
            return res
        res.success = True; res.message = 'mock ok'
        gh.succeed()
        return res

rclpy.init(); n = Mock()
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
