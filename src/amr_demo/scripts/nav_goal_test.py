#!/usr/bin/env python3
"""Nav2 goal test with ground truth.

Sends NavigateToPose goals one after another and records, per goal: result status,
recoveries, sim time taken, the TRUE final pose (Gazebo), the AMCL estimate, and how
much lateral velocity (vy) the controller actually commanded.

Usage: python3 nav_goal_test.py --goals "0,2,0;2,1,0" [--timeout 150] [--tag name]
"""
import argparse
import json
import math
import os
import re
import subprocess

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy

OUT = os.environ.get('AMR_OUT') or os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'test_output'))
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


def gz_truth(model='amr'):
    out = subprocess.run(['gz', 'model', '-m', model, '-p'], capture_output=True,
                         text=True, timeout=15).stdout
    vals = [list(map(float, g.split())) for g in re.findall(r'\[([-0-9.e+ ]+)\]', out)
            if len(g.split()) == 3]
    (x, y, _), (_, _, yaw) = vals[-2], vals[-1]
    return x, y, yaw


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class NavTest(Node):
    def __init__(self):
        super().__init__('nav_goal_test',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.amcl = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, qos)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.max_vy = 0.0
        self.vy_time = 0.0
        self.feedback = None

    def on_amcl(self, m):
        p = m.pose.pose
        self.amcl = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_cmd(self, m):
        self.max_vy = max(self.max_vy, abs(m.linear.y))
        if abs(m.linear.y) > 0.05:
            self.vy_time += 0.05

    def go(self, x, y, yaw, timeout):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = x, y
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.max_vy, self.vy_time, self.feedback = 0.0, 0.0, None
        t0 = self.get_clock().now()
        fut = self.client.send_goal_async(g, feedback_callback=self.on_fb)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=30)
        h = fut.result()
        if h is None or not h.accepted:
            return {'goal': [x, y, yaw], 'status': 'REJECTED'}
        rf = h.get_result_async()
        while not rf.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if (self.get_clock().now() - t0).nanoseconds * 1e-9 > timeout:
                h.cancel_goal_async()
                rclpy.spin_once(self, timeout_sec=1.0)
                break
        status = STATUS.get(rf.result().status, str(rf.result().status)) if rf.done() else 'TIMEOUT'
        t = gz_truth()
        rclpy.spin_once(self, timeout_sec=0.5)
        err = math.hypot(t[0] - x, t[1] - y)
        a = self.amcl or (float('nan'),) * 3
        return {'goal': [x, y, yaw], 'status': status,
                'sim_s': round((self.get_clock().now() - t0).nanoseconds * 1e-9, 1),
                'recoveries': self.feedback.number_of_recoveries if self.feedback else None,
                'truth': [round(v, 3) for v in t], 'amcl': [round(v, 3) for v in a],
                'truth_err_m': round(err, 3),
                'amcl_vs_truth_m': round(math.hypot(a[0] - t[0], a[1] - t[1]), 3),
                'max_vy': round(self.max_vy, 3), 'vy_active_s': round(self.vy_time, 1)}

    def on_fb(self, fb):
        self.feedback = fb.feedback


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goals', required=True)
    ap.add_argument('--timeout', type=float, default=150)
    ap.add_argument('--tag', default='nav')
    a = ap.parse_args()
    rclpy.init()
    n = NavTest()
    if not n.client.wait_for_server(timeout_sec=60):
        print('navigate_to_pose server not available')
        return
    res = []
    for g in a.goals.split(';'):
        x, y, yaw = map(float, g.split(','))
        r = n.go(x, y, yaw, a.timeout)
        res.append(r)
        print(json.dumps(r), flush=True)
    ok = sum(r['status'] == 'SUCCEEDED' for r in res)
    print(f'SUMMARY {a.tag}: {ok}/{len(res)} SUCCEEDED', flush=True)
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, f'nav_{a.tag}.json'), 'w') as fh:
        json.dump(res, fh, indent=1)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
