#!/usr/bin/env python3
"""Ground-truth drive verification for the AMR.

Drives a sequence of body-frame velocity commands and, for each one, compares the TRUE
displacement (Gazebo model pose via `gz model -p`) with what /odom reports. Wheel odometry
cannot detect slip, so this is the only way to know the base really moved.

Usage: python3 verify_drive.py [--model amr] [--duration 4.0] [--tag name]
Requires: simulation running with /odom and /cmd_vel bridged, use_sim_time.
"""
import argparse
import json
import math
import os
import re
import subprocess

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

OUT = os.environ.get('AMR_OUT') or os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'test_output'))


def gz_truth(model):
    out = subprocess.run(['gz', 'model', '-m', model, '-p'], capture_output=True,
                         text=True, timeout=15).stdout
    groups = [g.split() for g in re.findall(r'\[([-0-9.e+ ]+)\]', out)]
    vals = [list(map(float, g)) for g in groups if len(g) == 3]
    if len(vals) < 2:
        raise RuntimeError('could not parse gz model output:\n' + out)
    (x, y, z), (_, _, yaw) = vals[-2], vals[-1]
    return x, y, z, yaw


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def body_delta(p0, p1):
    """Displacement p0->p1 expressed in the body frame at p0 (x fwd, y left)."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    c, s = math.cos(p0[2]), math.sin(p0[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(p1[2] - p0[2])


class Tester(Node):
    def __init__(self):
        super().__init__('verify_drive',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    def spin_for(self, sim_seconds, cmd=None):
        start = self.get_clock().now()
        while (self.get_clock().now() - start).nanoseconds * 1e-9 < sim_seconds:
            if cmd is not None:
                self.pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.05)

    def run_case(self, name, vx, vy, wz, duration, model):
        self.spin_for(0.5)
        t0 = gz_truth(model)
        self.spin_for(0.1)      # /clock was not read during the gz call: refresh it, or the
        o0 = self.odom          # command runs short by the length of that call
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = float(vx), float(vy), float(wz)
        self.spin_for(duration, cmd)
        self.pub.publish(Twist())
        self.spin_for(1.0, Twist())
        t1 = gz_truth(model)
        o1 = self.odom
        tb = body_delta((t0[0], t0[1], t0[3]), (t1[0], t1[1], t1[3]))
        ob = body_delta(o0, o1)
        return {'case': name, 'cmd': [vx, vy, wz], 'expected': [vx * duration, vy * duration,
                wz * duration], 'truth_body': [round(v, 3) for v in tb],
                'odom_body': [round(v, 3) for v in ob], 'truth_z': round(t1[2], 4)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='amr')
    ap.add_argument('--duration', type=float, default=4.0)
    ap.add_argument('--tag', default='run')
    a = ap.parse_args()
    rclpy.init()
    n = Tester()
    while n.odom is None:
        rclpy.spin_once(n, timeout_sec=0.2)
    v, w = 0.2, 0.5
    cases = [('forward', v, 0, 0), ('reverse', -v, 0, 0), ('strafe_left', 0, v, 0),
             ('strafe_right', 0, -v, 0), ('rotate_ccw', 0, 0, w), ('rotate_cw', 0, 0, -w),
             ('combined', 0.15, 0.15, 0.3)]
    results = []
    print(f'{"case":13s} {"expected (x,y,yaw)":>22s} {"TRUTH body dx,dy,dyaw":>24s} '
          f'{"ODOM body dx,dy,dyaw":>24s}  z')
    for c in cases:
        r = n.run_case(*c, duration=a.duration, model=a.model)
        results.append(r)
        e, t, o = r['expected'], r['truth_body'], r['odom_body']
        print(f'{r["case"]:13s} {e[0]:6.2f},{e[1]:6.2f},{e[2]:6.2f}   '
              f'{t[0]:7.3f},{t[1]:7.3f},{t[2]:7.3f}   {o[0]:7.3f},{o[1]:7.3f},{o[2]:7.3f}  '
              f'{r["truth_z"]}', flush=True)
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, f'drive_{a.tag}.json'), 'w') as fh:
        json.dump(results, fh, indent=1)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
