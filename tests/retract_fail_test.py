#!/usr/bin/env python3
"""A place whose retract fails (magnet already off, part in the bin) must count
the part once, not place it again, and back out via home with the magnet OFF.

Stands in for the manipulator: a fake `manipulate` action server that fails
the first MOVE_PLACE with "Linear retract failed: ...". Run with task_manager
(use_sim:=true, 3 fasteners) and scene_visualiser (bin frames):
    python3 tests/retract_fail_test.py
"""
import json
import sys
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from custom_interfaces.action import Manipulate

NAMES = {0: 'PURE_MOVE', 1: 'MOVE_PICK', 2: 'MOVE_PLACE'}


class FakeManipulator(Node):
    def __init__(self):
        super().__init__('fake_manipulator')
        self.goals = []          # (operation, strength, x, y, z)
        self.failed_once = False
        self.state = ''
        self.sorted = {}
        self.server = ActionServer(self, Manipulate, 'manipulate', self.execute,
                     goal_callback=lambda g: GoalResponse.ACCEPT,
                     cancel_callback=lambda g: CancelResponse.ACCEPT)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/task_manager/state',
                                 lambda m: setattr(self, 'state', m.data), latched)
        self.create_subscription(String, '/task_manager/sorted',
                                 lambda m: setattr(self, 'sorted', json.loads(m.data)), latched)

    def execute(self, handle):
        g = handle.request
        p = g.target_pose.pose.position
        self.goals.append((NAMES[g.operation], round(g.strength_percent), p.x, p.y, p.z))
        time.sleep(0.3)
        res = Manipulate.Result()
        if g.operation == Manipulate.Goal.MOVE_PLACE and not self.failed_once:
            self.failed_once = True
            res.success = False
            res.message = 'Linear retract failed: Cartesian path incomplete; fraction = 0.6'
            handle.abort()
            return res
        res.success = True
        res.message = 'ok'
        handle.succeed()
        return res


def main():
    rclpy.init()
    n = FakeManipulator()
    ex = MultiThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    t0 = time.time()
    while time.time() - t0 < 180 and not n.state.startswith(('DONE', 'ERROR')):
        time.sleep(0.5)

    ops = [g[0] for g in n.goals]
    places = ops.count('MOVE_PLACE')
    i = next((k for k, g in enumerate(n.goals) if g[0] == 'MOVE_PLACE'), None)
    after = n.goals[i + 1] if i is not None and i + 1 < len(n.goals) else None
    checks = [
        ('run ends DONE', n.state.startswith('DONE'), n.state),
        ('3 parts sorted (the failed-retract one counted once)',
         sum(n.sorted.values()) == 3, n.sorted),
        ('3 places: the failed one is not placed again', places == 3, ops),
        ('next move after it is home (PURE_MOVE)', after is not None and after[0] == 'PURE_MOVE',
         after),
        ('...with the magnet OFF (part stays in the bin)', after is not None and after[1] == 0,
         after),
    ]
    ok = 0
    for name, passed, detail in checks:
        ok += passed
        print(f"{'PASS' if passed else 'FAIL'}  {name}  {detail}", flush=True)
    print(f'retract-fail tests: {ok}/{len(checks)} passed')
    rclpy.shutdown()
    sys.exit(0 if ok == len(checks) else 1)


if __name__ == '__main__':
    main()
