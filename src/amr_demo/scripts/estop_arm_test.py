#!/usr/bin/env python3
"""Does the emergency stop reach an arm that is already moving? Run it while the demo is up and
the robot stands idle. The arm is sent from `look` to `tuck` and stopped half-way."""
import os
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from amr_interfaces.srv import SetArmPose


def main():
    rclpy.init()
    n = Node('estop_arm_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
    js = []                              # (time s, [arm joint positions])
    n.create_subscription(JointState, '/joint_states', lambda m: js.append((
        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
        [p for k, p in sorted(zip(m.name, m.position)) if k.startswith('arm_')])), 50)
    pub = n.create_publisher(Bool, '/estop', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    cli = n.create_client(SetArmPose, '/manipulation/arm_pose')
    ex = MultiThreadedExecutor(2)
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    cli.wait_for_service(timeout_sec=30)

    def go(name):
        return cli.call_async(SetArmPose.Request(name=name))

    def result(f):
        t = time.monotonic()
        while not f.done() and time.monotonic() - t < 200:
            time.sleep(0.02)
        return f.result()

    def moved(a, b):
        return max(abs(p - q) for p, q in zip(a[1], b[1]))
    result(go('look'))
    time.sleep(1)
    start, f = js[-1], go('tuck')
    while moved(start, js[-1]) < 0.4:    # rad: in full motion
        time.sleep(0.005)
    pub.publish(Bool(data=True))
    cut = js[-1]
    r = result(f)
    time.sleep(3)
    last = next(s for s in js if s[0] >= cut[0] and moved(s, js[-1]) < 0.002)
    print(f'stopped in the middle: {not r.success}, "{r.message}"\n'
          f'  at rest {1000 * (last[0] - cut[0]):.0f} ms after the stop, '
          f'{57.3 * moved(cut, js[-1]):.1f} deg further')
    r2, before = result(go('tuck')), js[-1]
    time.sleep(2)
    print(f'new command while stopped: refused={not r2.success}, arm moved {57.3 * moved(before, js[-1]):.1f} deg')
    pub.publish(Bool(data=False))
    time.sleep(2)
    r3 = result(go('tuck'))
    print(f'after "resume": reached={r3.success}')
    ok = not r.success and not r2.success and r3.success and last[0] - cut[0] < 0.5
    print('PASS' if ok else 'FAIL', flush=True)
    os._exit(0 if ok else 1)


if __name__ == '__main__':
    sys.exit(main())
