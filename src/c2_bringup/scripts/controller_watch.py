#!/usr/bin/env python3
"""controller_watch: finds out what switches the UR5e's trajectory controller.

Asks the controller manager for every controller's state once a second
(/controller_manager/list_controllers). The first answer is written down in
full; after that every change ("scaled_joint_trajectory_controller: active ->
inactive") is written with a snapshot of what could have caused it:

  * which trajectory controller is active now
  * robot program running on the pendant, speed scaling (UR driver topics)
  * every node that has a client for /controller_manager/switch_controller
    (the only way to switch a controller), and anything running twice
  * the last 30 s of /rosout lines about controllers / switching (controller
    manager, controller_stopper, spawners, move_group, ...)

Also written: robot program start / stop and controller manager up / gone.

Log file: <workspace>/logs/controllers.txt (appended; a header line each
start), else ~/.ros/c2_controllers.txt. Status for the control panel's
Health tab: /controller_watch/status (latched JSON).

    ros2 run c2_bringup controller_watch.py      (lab.launch.py starts it)
"""
import json
import os
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from controller_manager_msgs.srv import ListControllers
from rcl_interfaces.msg import Log
from std_msgs.msg import Bool, Float64, String

TRAJECTORY = ('scaled_joint_trajectory_controller', 'joint_trajectory_controller',
              'passthrough_trajectory_controller')
KEYWORDS = ('switch', 'activat', 'deactivat', 'controller', 'spawn', 'program',
            'protective', 'stopped', 'started')
LEVELS = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}


def default_log_file() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        ws = Path(get_package_share_directory('c2_bringup')).parents[3]
        logs = ws / 'logs'
        logs.mkdir(exist_ok=True)
        return str(logs / 'controllers.txt')
    except Exception:
        d = Path.home() / '.ros'
        d.mkdir(exist_ok=True)
        return str(d / 'c2_controllers.txt')


def stamp() -> str:
    return datetime.now().strftime('%H:%M:%S.%f')[:-3]


class ControllerWatch(Node):
    def __init__(self):
        super().__init__('controller_watch')
        self.cm = self.declare_parameter('controller_manager', '/controller_manager').value
        period = float(self.declare_parameter('period', 1.0).value)
        path = str(self.declare_parameter('log_file', '').value) or default_log_file()
        self.file = open(os.path.expanduser(path), 'a', buffering=1)   # line buffered
        self.write(f'\n===== controller_watch started '
                   f'{datetime.now():%Y-%m-%d %H:%M:%S} (watching {self.cm}) =====')
        self.get_logger().info(f'logging controller changes to {path}')

        self.client = self.create_client(ListControllers, self.cm + '/list_controllers')
        self.pending = None
        self.states = None            # name -> state, from the last answer
        self.cm_up = None
        self.changes = 0
        self.last_change = ''
        self.program = None           # robot program running (pendant)
        self.speed = None
        self.rosout = deque()         # (monotonic, text) of the last 30 s

        self.create_subscription(Bool, '/io_and_status_controller/robot_program_running',
                                 self.on_program, 10)
        self.create_subscription(Float64, '/speed_scaling_state_broadcaster/speed_scaling',
                                 self.on_speed, 10)
        self.create_subscription(Log, '/rosout', self.on_rosout, 200)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '~/status', latched)
        self.create_timer(period, self.tick)

    # ------------------------------------------------------------------
    def write(self, line: str):
        self.file.write(line + '\n')

    def on_program(self, msg: Bool):
        if self.program is not None and msg.data != self.program:
            self.write(f'{stamp()}  robot program {"RUNNING" if msg.data else "STOPPED"} '
                       '(pendant; controller_stopper turns the trajectory controller '
                       f'{"back on" if msg.data else "off"})')
        self.program = msg.data

    def on_speed(self, msg: Float64):
        self.speed = msg.data

    def on_rosout(self, msg: Log):
        text = msg.msg.lower()
        name = msg.name.lower()
        if msg.name == 'controller_watch':
            return
        if any(k in text for k in KEYWORDS) or 'controller' in name or 'spawner' in name:
            self.rosout.append((time.monotonic(),
                                f'{stamp()} [{LEVELS.get(msg.level, msg.level)}] '
                                f'{msg.name}: {msg.msg[:300]}'))
        while self.rosout and time.monotonic() - self.rosout[0][0] > 30.0:
            self.rosout.popleft()

    # ------------------------------------------------------------------
    def tick(self):
        if not self.client.service_is_ready():
            self.pending = None         # a request to a vanished server never ends
            if self.cm_up is not False:
                self.write(f'{stamp()}  {self.cm} not answering (driver not running '
                           'or restarting)')
                self.cm_up = False
                self.publish_status()
            return
        if self.pending is not None and not self.pending.done():
            return
        if self.pending is not None:
            try:
                self.on_list(self.pending.result())
            except Exception as e:      # noqa: BLE001 - keep watching
                self.get_logger().warn(f'list_controllers failed: {e}')
        self.pending = self.client.call_async(ListControllers.Request())

    def on_list(self, res):
        now = {c.name: c.state for c in res.controller}
        if self.cm_up is not True:
            self.write(f'{stamp()}  {self.cm} answering')
            self.cm_up = True
        if self.states is None:
            self.write(f'{stamp()}  controllers at start: ' + ', '.join(
                f'{n}={s}' for n, s in sorted(now.items())))
            self.write(f'{stamp()}  active trajectory controller: {self.active(now)}')
        else:
            diffs = []
            for name in sorted(set(now) | set(self.states)):
                a, b = self.states.get(name, '(not loaded)'), now.get(name, '(not loaded)')
                if a != b:
                    diffs.append(f'{name}: {a} -> {b}')
            if diffs:
                self.changes += 1
                traj = any(d.split(':')[0] in TRAJECTORY for d in diffs)
                self.last_change = f'{stamp()} ' + '; '.join(diffs)
                self.write(f'{stamp()}  CHANGE {"(TRAJECTORY CONTROLLER) " if traj else ""}'
                           + '; '.join(diffs))
                self.snapshot(now)
                log = self.get_logger().warn if traj else self.get_logger().info
                log('controller change: ' + '; '.join(diffs))
        self.states = now
        self.publish_status()

    @staticmethod
    def active(states) -> str:
        act = [n for n in TRAJECTORY if states.get(n) == 'active']
        return ', '.join(act) if act else 'NONE'

    def snapshot(self, now):
        w = self.write
        w(f'    active trajectory controller now: {self.active(now)}')
        w(f'    robot program running: {self.program}   speed scaling: '
          + (f'{self.speed:.2f}' if self.speed is not None else 'unknown'))
        names = self.get_node_names_and_namespaces()
        full = [(ns.rstrip('/') + '/' + n) for n, ns in names]
        dup = sorted({f for f in full if full.count(f) > 1})
        w('    running twice: ' + (', '.join(dup) if dup else 'nothing'))
        switchers = []
        for n, ns in names:
            try:
                clients = self.get_client_names_and_types_by_node(n, ns)
            except Exception:           # noqa: BLE001 - node gone meanwhile
                continue
            if any(c.endswith('/switch_controller') for c, _ in clients):
                switchers.append(ns.rstrip('/') + '/' + n)
        w('    nodes able to switch controllers (have a switch_controller client): '
          + (', '.join(sorted(set(switchers))) if switchers else 'none seen'))
        interesting = [f for f in full if any(
            k in f for k in ('move_group', 'rqt', 'controller_manager', 'spawner',
                             'controller_stopper', 'ur_ros2_control', 'dashboard'))]
        w('    related nodes: ' + ', '.join(sorted(set(interesting))))
        lines = [t for _, t in self.rosout]
        w('    /rosout, last 30 s about controllers:' + ('' if lines else ' nothing'))
        for t in lines[-40:]:
            w('      ' + t)

    def publish_status(self):
        s = self.states or {}
        self.status_pub.publish(String(data=json.dumps({
            'controller_manager_up': bool(self.cm_up),
            'active_trajectory': self.active(s) if s else 'unknown',
            'changes': self.changes,
            'last_change': self.last_change,
            'program_running': self.program,
        })))


def main():
    rclpy.init()
    node = ControllerWatch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
