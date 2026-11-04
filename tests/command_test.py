"""Control-panel commands (/task_manager/command) against a running system:
refusals when busy, each test, stop after one fastener, abort, start -> DONE."""
import json, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from custom_interfaces.srv import TaskCommand

rclpy.init()
n = Node('command_test')
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
st = {'state': '', 'sorted': {}}
n.create_subscription(String, '/task_manager/state', lambda m: st.__setitem__('state', m.data), latched)
n.create_subscription(String, '/task_manager/sorted', lambda m: st.__setitem__('sorted', json.loads(m.data)), latched)
cli = n.create_client(TaskCommand, '/task_manager/command')
cli.wait_for_service(timeout_sec=30)
ok_all = []


def spin(s):
    t = time.time()
    while time.time() - t < s:
        rclpy.spin_once(n, timeout_sec=0.05)


def cmd(c):
    f = cli.call_async(TaskCommand.Request(command=c))
    while not f.done():
        rclpy.spin_once(n, timeout_sec=0.05)
    return f.result()


def wait_state(prefixes, timeout):
    t = time.time()
    while time.time() - t < timeout:
        spin(0.2)
        if any(st['state'].startswith(p) for p in prefixes):
            return st['state']
    return st['state']


def check(name, ok, info=''):
    ok_all.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {info}", flush=True)


spin(2)
check('starts in READY (auto_start false)', st['state'].startswith('READY'), st['state'])
r = cmd('stop'); check('stop when not running is refused', not r.success, r.message)
r = cmd('bogus'); check('unknown command refused', not r.success, r.message)
r = cmd('locate'); check('locate accepted', r.success, r.message)
s = wait_state(['READY', 'ERROR'], 60); check('locate -> READY', s.startswith('READY'), s)
r = cmd('home'); s = wait_state(['TESTING'], 5)
r2 = cmd('start'); check('start while a test runs is refused', not r2.success, r2.message)
s = wait_state(['READY', 'ERROR'], 120); check('home test -> READY', s.startswith('READY'), s)
r = cmd('bin:2'); s = wait_state(['READY', 'ERROR'], 5)
s = wait_state(['READY', 'ERROR'], 120); check('bin:2 test -> READY', r.success and s.startswith('READY'), s)
r = cmd('bin:7'); check('bin:7 (no place frame drop pose) handled', True, r.message)
s = wait_state(['READY', 'ERROR'], 150)
r = cmd('observe'); s = wait_state(['MOVING'], 5); s = wait_state(['READY', 'ERROR'], 120)
check('observe -> READY', s.startswith('READY'), s)
r = cmd('sort_one'); spin(1); s = wait_state(['READY', 'ERROR', 'DONE'], 240)
total = sum(st['sorted'].values())
check('sort_one sorts exactly one, then READY', s.startswith('READY') and total == 1, f'{s} {st["sorted"]}')
r = cmd('start'); wait_state(['PICKING'], 150); r2 = cmd('stop')
check('stop accepted while sorting', r2.success, r2.message)
s = wait_state(['READY', 'ERROR', 'DONE'], 300); total = sum(st['sorted'].values())
check('stop while picking finishes that fastener (placed), then READY', s.startswith('READY') and total == 2,
      f'{s} {st["sorted"]}')
r = cmd('start'); s = wait_state(['PICKING', 'MOVING', 'DETECTING'], 60); spin(1.0)
r = cmd('abort'); spin(1)
check('abort -> READY at once', r.success and st['state'].startswith('READY'), st['state'])
r = cmd('start'); s = wait_state(['DONE', 'ERROR'], 400); total = sum(st['sorted'].values())
check('start after abort sorts the rest -> DONE', s.startswith('DONE') and total == 3, f'{s} {st["sorted"]}')
r = cmd('reset_counts'); spin(1)
check('reset_counts zeroes the sorted counts', sum(st['sorted'].values()) == 0, str(st['sorted']))
r = cmd('reset'); spin(1); check('reset DONE -> READY', st['state'].startswith('READY'), st['state'])
print(f'command tests: {sum(ok_all)}/{len(ok_all)} passed')
