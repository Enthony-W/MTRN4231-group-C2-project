"""Gripper path with the REAL firmware (gripper_driver.ino compiled for Linux,
on a pseudo-terminal) and the real gripper_bridge in serial mode.
Run by run_error_tests.sh. Prints PASS/FAIL lines."""
import os, subprocess, sys, time, signal
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from custom_interfaces.srv import SetMagnet

EMU = sys.argv[1]
LINK = '/tmp/fake_arduino'
results = []


def check(name, ok, info=''):
    results.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {info}", flush=True)


def start_emu():
    log = open('/tmp/fake_arduino.log', 'a')
    p = subprocess.Popen([EMU, LINK], stdout=log, stderr=log)
    time.sleep(0.5)
    return p


def pwm_log():
    return open('/tmp/fake_arduino.log').read()


def raw_firmware_tests():
    """Talk to the firmware directly: parser and replies."""
    import termios, tty
    fd = os.open(LINK, os.O_RDWR | os.O_NOCTTY)
    tty.setraw(fd)
    def ask(cmd):
        os.write(fd, (cmd + '\n').encode())
        time.sleep(0.15)
        out = b''
        while True:
            import select
            r, _, _ = select.select([fd], [], [], 0.05)
            if not r:
                break
            out += os.read(fd, 256)
        return out.decode().strip().splitlines()
    ask('?')   # flush READY
    check('firmware: M65 -> OK M65', ask('M65') == ['OK M65'])
    check('firmware: ? -> STATE M65', ask('?') == ['STATE M65'])
    check('firmware: m0 (lower case) -> OK M0', ask('m0') == ['OK M0'])
    check('firmware: M101 -> ERR range', ask('M101') == ['ERR range 0-100'])
    check('firmware: M-5 -> ERR bad value', ask('M-5') == ['ERR bad value'])
    check('firmware: M -> ERR missing value', ask('M') == ['ERR missing value'])
    check('firmware: X -> ERR unknown', ask('X')[0].startswith('ERR unknown'))
    check('firmware: 40-char line -> ERR line too long', ask('M' + '1' * 40) == ['ERR line too long'])
    check('firmware: still works after errors', ask('M20') == ['OK M20'])
    t0 = time.time()
    while time.time() - t0 < 4.5 and 'TIMEOUT' not in ''.join(ask('')):
        time.sleep(0.2)
    lines = pwm_log().strip().splitlines()
    check('firmware: watchdog turns magnet off ~3 s after the last command',
          lines[-1].endswith('= 0/255'), lines[-1])
    ask('M0')
    os.close(fd)


class T(Node):
    def __init__(self):
        super().__init__('gripper_hw_test')
        self.cli = self.create_client(SetMagnet, '/set_magnet')
        self.state = []
        self.create_subscription(Float32, '/gripper/state', lambda m: self.state.append(m.data), 10)

    def call(self, pct, timeout=8.0):
        if not self.cli.wait_for_service(timeout_sec=10.0):
            return None
        f = self.cli.call_async(SetMagnet.Request(strength_percent=float(pct)))
        t0 = time.time()
        while not f.done() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
        return f.result()

    def spin(self, s):
        t0 = time.time()
        while time.time() - t0 < s:
            rclpy.spin_once(self, timeout_sec=0.05)


def bridge(port=LINK):
    log = open('/tmp/gripper_bridge_hw.log', 'a')
    return subprocess.Popen(['ros2', 'run', 'actuation', 'gripper_bridge', '--ros-args',
                             '-p', f'port:={port}', '-p', 'boot_wait_ms:=1500'],
                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop(p):
    try:
        os.killpg(p.pid, signal.SIGINT); p.wait(5)
    except Exception:
        os.killpg(p.pid, signal.SIGKILL)


for f in ('/tmp/fake_arduino.log', '/tmp/gripper_bridge_hw.log', '/tmp/ardu_freeze'):
    if os.path.exists(f):
        os.remove(f)
emu = start_emu()
raw_firmware_tests()

rclpy.init()
n = T()
br = bridge()
time.sleep(3)
r = n.call(65)
check('bridge: set 65% over serial', r is not None and r.success, r.message if r else 'no service')
n.spin(2.5)
check('bridge: heartbeat publishes /gripper/state = 65', 65.0 in n.state[-3:], str(n.state[-3:]))
check('bridge: magnet held while heartbeats run (no watchdog off)',
      pwm_log().strip().splitlines()[-1].endswith('= 165/255'))
r = n.call(150)
check('bridge: 150% clamped to 100%', r is not None and r.success and '100' in r.message,
      r.message if r else '')
# Arduino hangs
open('/tmp/ardu_freeze', 'w').close()
r = n.call(30)
check('bridge: hung Arduino -> clear failure, no crash', r is not None and not r.success,
      r.message if r else 'no reply')
os.remove('/tmp/ardu_freeze')
n.spin(1.5)
r = n.call(0)
check('bridge: works again after the Arduino recovers (stale replies skipped)',
      r is not None and r.success, r.message if r else '')
check('bridge: magnet really off after recovery',
      pwm_log().strip().splitlines()[-1].endswith('= 0/255'), pwm_log().strip().splitlines()[-1])
# unplug + replug
n.call(50)
emu.kill(); emu.wait()
r = n.call(40)
check('bridge: unplugged Arduino -> failure reported', r is not None and not r.success,
      r.message if r else '')
emu = start_emu()
time.sleep(0.5)
r = n.call(45)
check('bridge: reconnects after replug', r is not None and r.success, r.message if r else '')
# clean shutdown with the magnet on -> bridge switches it off
n.call(80)
stop(br)
time.sleep(0.5)
check('safety: bridge Ctrl+C with magnet on -> magnet off at once',
      pwm_log().strip().splitlines()[-1].endswith('= 0/255'), pwm_log().strip().splitlines()[-1])
# bridge crashes (kill -9) with the magnet on -> firmware watchdog
br = bridge()
time.sleep(3)
for _ in range(10):                 # the new bridge may take a moment to be found
    r = n.call(80)
    if r is not None and r.success:
        break
    time.sleep(1)
time.sleep(0.5)
before = pwm_log().strip().splitlines()[-1]
os.killpg(br.pid, signal.SIGKILL)
time.sleep(1.5)
still_on = pwm_log().strip().splitlines()[-1].endswith('= 204/255')
time.sleep(3.0)
check('safety: bridge crash with magnet on -> Arduino watchdog switches it off after ~3 s',
      before.endswith('= 204/255') and still_on and
      pwm_log().strip().splitlines()[-1].endswith('= 0/255'), pwm_log().strip().splitlines()[-1])
# wrong port at start-up
br = bridge('/dev/does_not_exist')
time.sleep(3)
r = n.call(10)
check('bridge: missing port -> service answers with an error (no crash)',
      r is not None and not r.success, r.message if r else 'no service')
stop(br)
emu.kill()
print(f'gripper tests: {sum(results)}/{len(results)} passed')
