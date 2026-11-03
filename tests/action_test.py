"""Sends Manipulate goals and records the /gripper/state values seen during each goal."""
import sys, time, json, threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import Float32
from custom_interfaces.action import Manipulate

class T(Node):
    def __init__(self):
        super().__init__('action_tester')
        self.cli = ActionClient(self, Manipulate, 'manipulate')
        self.states = []
        self.create_subscription(Float32, '/gripper/state', lambda m: self.states.append((time.time(), m.data)), 50)

    def run(self, op, x, y, z, strength, retract=0.05, frame='base', q=(1.0, 0.0, 0.0, 0.0), label=''):
        g = Manipulate.Goal()
        g.operation = op; g.retract_dist = retract; g.strength_percent = strength
        g.target_pose.header.frame_id = frame
        p = g.target_pose.pose
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
        self.cli.wait_for_server(timeout_sec=10)
        stages = []
        t0 = time.time(); self.states.clear()
        fut = self.cli.send_goal_async(g, feedback_callback=lambda f: stages.append(f.feedback.current_stage))
        while not fut.done(): time.sleep(0.02)
        gh = fut.result()
        if not gh.accepted:
            return dict(label=label, accepted=False, dt=round(time.time()-t0, 2))
        rf = gh.get_result_async()
        while not rf.done(): time.sleep(0.05)
        r = rf.result().result
        seq = []
        for _, v in self.states:
            if not seq or seq[-1] != v: seq.append(v)
        dedup = []
        for s in stages:
            if not dedup or dedup[-1] != s: dedup.append(s)
        return dict(label=label, accepted=True, success=r.success, msg=r.message,
                    magnet_seq=seq, stages=dedup, dt=round(time.time()-t0, 2))

def main():
    rclpy.init(); n = T()
    th = threading.Thread(target=rclpy.spin, args=(n,), daemon=True); th.start()
    plan = json.load(open(sys.argv[1]))
    out = []
    for step in plan:
        res = n.run(**step)
        print(json.dumps(res), flush=True)
        out.append(res)
    rclpy.shutdown()

main()
