"""Every bin: send a fastener type to bin N (/cell/set_bin_labels, as the
control panel's Bins tab does), sort one fastener, check it was placed in
bin N. Needs fake_cams.py with FC_N=9 and task_manager auto_start:=false."""
import json, re, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from rcl_interfaces.msg import Log
from custom_interfaces.srv import TaskCommand

TYPES = ['hex_screw', 'hex_bolt', 'washer']   # fake_cams order: piece k is TYPES[k % 3]
rclpy.init()
n = Node('bin_test')
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
st = {'state': '', 'labels': {}}
logs = []
n.create_subscription(String, '/task_manager/state', lambda m: st.__setitem__('state', m.data), latched)
n.create_subscription(String, '/cell/bin_labels',
                      lambda m: st.__setitem__('labels', json.loads(m.data)), latched)
n.create_subscription(Log, '/rosout', lambda m: logs.append((m.name, m.msg)) if m.name == 'task_manager' else None, 100)
pub = n.create_publisher(String, '/cell/set_bin_labels', 10)
cli = n.create_client(TaskCommand, '/task_manager/command')
cli.wait_for_service(timeout_sec=30)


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


spin(3)
results = []
for k, b in enumerate(range(9)):
    typ = TYPES[k % 3]
    pub.publish(String(data=json.dumps({typ: b})))
    t0 = time.time()
    while time.time() - t0 < 10 and st['labels'].get(f'bin_{b}') != typ:
        spin(0.2)
    if st['labels'].get(f'bin_{b}') != typ:
        print(f"FAIL  bin {b}: label not applied ({st['labels']})", flush=True)
        results.append(False)
        continue
    logs.clear()
    t0 = time.time()
    r = cmd('sort_one')
    spin(1)
    s = wait_state(['READY', 'ERROR', 'DONE'], 400)
    spin(2)   # /rosout can arrive after the state topic
    placed = [m for _, m in logs if m.startswith('Placing ')]
    fails = [m for _, m in logs if 'place request failed' in m or 'pick request failed' in m]
    ok = s.startswith('READY') and any(m == f'Placing {typ} in bin_{b}' for m in placed) \
        and any('Sorted one' in m for _, m in logs)
    results.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  bin {b} (row {b // 3}, col {b % 3}): {typ} -> "
          f"{s} in {time.time() - t0:.0f}s{'' if not fails else '  retries: ' + str(len(fails))}"
          f"{'' if ok else '  ' + (fails[-1] if fails else str(placed))}", flush=True)
    if not s.startswith('READY'):
        cmd('reset')
        spin(1)
print(f'bin tests: {sum(results)}/{len(results)} passed')
