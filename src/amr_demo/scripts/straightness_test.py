#!/usr/bin/env python3
"""Does the robot drive where its nose points?  Nav2 driving-quality test with ground truth.

Drives a list of legs (the same door-to-door legs the mission executive uses) and compares
the direction the robot really MOVES in with the direction its chassis POINTS in.

    crab angle  beta = atan2(vy_body, vx_body)     0 deg = straight ahead, 90 = pure strafe

The velocity comes from the simulator's true pose (gz OdometryPublisher added at run time,
bridged to /ground_truth/odom), not from wheel odometry, so slip and wrong odometry cannot
hide anything. Also recorded: what the controller ASKED for (/cmd_vel), the localisation
error (map->base_footprint against the truth) and the heading drift of /odom.

Usage (simulation + Nav2 running, started by straightness_test.sh):
    python3 straightness_test.py --tag baseline --loops 3
    ... --obstacle=-3.0,-0.3,0.3     also put a 0.3 m box (not on the map) at (-3.0, -0.3) and
                                     report the smallest true gap between the robot and it
Output: $AMR_OUT/straight_<tag>.json (metrics per leg) and .csv (every sample)
"""
import argparse
import csv
import json
import math
import os
import subprocess

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

OUT = os.environ.get('AMR_OUT') or os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'test_output'))
H = math.pi / 2
# (x, y, yaw, name, is_corridor): Room A round trip and Room E table, as mission_executive.go()
FIRST = [(-6.0, 0.0, H, 'corridor to A door', True), (-6.0, 2.2, H, 'into Room A', False)]
LOOP = [(-6.0, 0.0, -H, 'out of Room A', False), (0.0, 0.0, -H, 'corridor to E door', True),
        (0.0, -3.575, -H, 'into Room E', False), (0.0, 0.0, H, 'out of Room E', False),
        (-6.0, 0.0, H, 'corridor to A door', True), (-6.0, 2.2, H, 'into Room A', False)]
MOVING = 0.05            # m/s: slower than this the direction of travel is undefined
WINDOW = 0.20            # s:   differentiation window on the true pose


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


HALF_L, HALF_W = 0.23, 0.1725     # true outline of the robot: chassis length, width over wheels


def add_obstacle(world, x, y, size):
    """A static box that is on no map: the robot can only find it with the lidar."""
    geom = f'<geometry><box><size>{size} {size} 0.4</size></box></geometry>'
    sdf = (f"<?xml version='1.0'?><sdf version='1.9'><model name='surprise_box'><static>true"
           f"</static><link name='link'><collision name='c'>{geom}</collision><visual name='v'>"
           f"{geom}</visual></link></model></sdf>")
    req = (f'sdf: "{sdf}", name: "surprise_box", pose: {{position: {{x: {x}, y: {y}, z: 0.2}}}}')
    r = subprocess.run(['gz', 'service', '-s', f'/world/{world}/create', '--reqtype',
                        'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean', '--timeout',
                        '5000', '--req', req], capture_output=True, text=True, timeout=20)
    return 'data: true' in r.stdout


def gap_to_box(px, py, yaw, bx, by, size):
    """Smallest distance between the robot rectangle and an axis-aligned square (0 = touching)."""
    c, s = math.cos(yaw), math.sin(yaw)
    best = float('inf')
    n = 24
    for i in range(n + 1):
        f = -1 + 2 * i / n
        for u, v in ((f * HALF_L, HALF_W), (f * HALF_L, -HALF_W), (HALF_L, f * HALF_W),
                     (-HALF_L, f * HALF_W)):
            wx, wy = px + c * u - s * v, py + s * u + c * v
            best = min(best, math.hypot(max(abs(wx - bx) - size / 2, 0.0),
                                        max(abs(wy - by) - size / 2, 0.0)))
    return best


def add_truth_publisher(world, model):
    """Attach a gz OdometryPublisher to the running robot: its odometry is the true pose."""
    out = subprocess.run(['gz', 'model', '-m', model], capture_output=True, text=True,
                         timeout=20).stdout
    mid = out.split('Model: [')[1].split(']')[0]
    inner = ('<odom_topic>/ground_truth/odom</odom_topic><odom_frame>world</odom_frame>'
             '<robot_base_frame>base_true</robot_base_frame><tf_topic>/ground_truth/tf</tf_topic>'
             '<odom_publish_frequency>50</odom_publish_frequency><dimensions>2</dimensions>')
    req = (f'entity: {{id: {mid} type: MODEL}} plugins: {{name: '
           f'"gz::sim::systems::OdometryPublisher" filename: '
           f'"gz-sim-odometry-publisher-system" innerxml: "{inner}"}}')
    r = subprocess.run(['gz', 'service', '-s', f'/world/{world}/entity/system/add', '--reqtype',
                        'gz.msgs.EntityPlugin_V', '--reptype', 'gz.msgs.Boolean', '--timeout',
                        '5000', '--req', req], capture_output=True, text=True, timeout=20)
    return 'data: true' in r.stdout


class Straightness(Node):
    def __init__(self):
        super().__init__('straightness_test',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.cmd = (0.0, 0.0, 0.0)
        self.odom = None
        self.rows = []
        self.leg = None
        self.fb = None
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 50)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 20)
        self.truth = None

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z)

    def on_odom(self, m):
        p = m.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.odom_t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_truth(self, m):
        p = m.pose.pose
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.leg is None or self.odom is None:
            return
        est, est_t = (float('nan'),) * 3, float('nan')
        try:
            q = self.tf.lookup_transform('map', 'base_footprint', Time())
            est = (q.transform.translation.x, q.transform.translation.y,
                   yaw_of(q.transform.rotation))
            est_t = q.header.stamp.sec + q.header.stamp.nanosec * 1e-9
        except Exception:  # noqa: BLE001 - no localisation yet
            pass
        self.rows.append([self.leg, t, *self.truth, *self.cmd, *est, *self.odom, est_t,
                          self.odom_t])

    def go(self, x, y, yaw, timeout):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = x, y
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        t0 = self.get_clock().now()
        fut = self.client.send_goal_async(g, feedback_callback=lambda f: setattr(
            self, 'fb', f.feedback))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=30)
        h = fut.result()
        if h is None or not h.accepted:
            return 'REJECTED', 0.0
        rf = h.get_result_async()
        while not rf.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if (self.get_clock().now() - t0).nanoseconds * 1e-9 > timeout:
                h.cancel_goal_async()
                rclpy.spin_once(self, timeout_sec=1.0)
                return 'TIMEOUT', timeout
        dt = (self.get_clock().now() - t0).nanoseconds * 1e-9
        ok = rf.result().status == GoalStatus.STATUS_SUCCEEDED
        return ('SUCCEEDED' if ok else 'ABORTED'), dt


def pct(v, p):
    s = sorted(v)
    return s[min(len(s) - 1, int(p / 100 * len(s)))] if s else float('nan')


def analyse(rows):
    """Metrics for one leg from its samples (distance-weighted, so standing still or slow
    creeping does not dilute the result)."""
    if len(rows) < 20:
        return {}
    seg, j = [], 0
    for i in range(len(rows)):
        while rows[i][1] - rows[j][1] > WINDOW:
            j += 1
        dt = rows[i][1] - rows[j][1]
        if dt < WINDOW * 0.5:
            continue
        dx, dy = rows[i][2] - rows[j][2], rows[i][3] - rows[j][3]
        ym = rows[j][4] + wrap(rows[i][4] - rows[j][4]) / 2     # heading in mid-window
        vf = (math.cos(ym) * dx + math.sin(ym) * dy) / dt
        vl = (-math.sin(ym) * dx + math.cos(ym) * dy) / dt
        step = rows[i][1] - rows[i - 1][1]
        seg.append((math.hypot(vf, vl), vf, vl, step, rows[i]))
    mv = [s for s in seg if s[0] > MOVING]
    if not mv:
        return {}
    dist = sum(s[0] * s[3] for s in mv)
    crab = [(abs(math.degrees(math.atan2(s[2], s[1]))), s[0] * s[3]) for s in mv]
    side = sum(abs(s[2]) * s[3] for s in mv)
    # localisation error at the estimate's OWN time stamp: pairing it with the newest truth
    # sample instead showed false errors of up to 18 deg while turning (0.3 s of delay)
    a = np.array(rows, float)
    ok = ~np.isnan(a[:, 14]) & (a[:, 14] >= a[0, 1]) & (a[:, 14] <= a[-1, 1])
    at = a[ok, 14]
    yaw_err = np.abs(np.degrees(np.angle(np.exp(1j * (
        a[ok, 10] - np.interp(at, a[:, 1], np.unwrap(a[:, 4])))))))
    pos_err = np.hypot(a[ok, 8] - np.interp(at, a[:, 1], a[:, 2]),
                       a[ok, 9] - np.interp(at, a[:, 1], a[:, 3]))
    return {'distance_m': round(dist, 2),
            'crab_mean_deg': round(sum(c * w for c, w in crab) / dist, 1),
            'crab_p95_deg': round(pct([c for c, _ in crab], 95), 1),
            'share_over_5deg': round(sum(w for c, w in crab if c > 5) / dist, 3),
            'sideways_m': round(side, 2),
            'sideways_share': round(side / dist, 3),
            'cmd_vy_max': round(max(abs(s[4][6]) for s in seg), 3),
            'cmd_vy_mean': round(sum(abs(s[4][6]) for s in mv) / len(mv), 3),
            'loc_yaw_err_mean_deg': round(float(yaw_err.mean()), 2) if len(at) else None,
            'loc_yaw_err_max_deg': round(float(yaw_err.max()), 1) if len(at) else None,
            'loc_pos_err_max_m': round(float(pos_err.max()), 3) if len(at) else None}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tag', default='run')
    ap.add_argument('--loops', type=int, default=3)
    ap.add_argument('--timeout', type=float, default=120)
    ap.add_argument('--world', default='amr_building')
    ap.add_argument('--model', default='amr')
    ap.add_argument('--obstacle', default='', help='x,y,size of a box that is not on the map')
    a = ap.parse_args()
    print('ground-truth publisher:', add_truth_publisher(a.world, a.model), flush=True)
    bridge = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                               '/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rclpy.init()
    n = Straightness()
    try:
        if not n.client.wait_for_server(timeout_sec=60):
            print('navigate_to_pose server not available')
            return
        t0 = n.get_clock().now()
        while n.truth is None or n.odom is None:
            rclpy.spin_once(n, timeout_sec=0.2)
        legs = FIRST + LOOP * a.loops
        box = tuple(float(v) for v in a.obstacle.split(',')) if a.obstacle else None
        if box:
            print(f'unmapped obstacle {box}:', add_obstacle(a.world, *box), flush=True)
        res = []
        for k, (x, y, yaw, name, corr) in enumerate(legs):
            n.leg = k
            status, dt = n.go(x, y, yaw, a.timeout)
            n.leg = None
            rows = [r for r in n.rows if r[0] == k]
            m = analyse(rows)
            t = n.truth
            r = {'leg': k, 'name': name, 'corridor': corr, 'status': status,
                 'sim_s': round(dt, 1), 'recoveries': n.fb.number_of_recoveries if n.fb else None,
                 'end_err_m': round(math.hypot(t[0] - x, t[1] - y), 3),
                 'end_yaw_err_deg': round(abs(math.degrees(wrap(t[2] - yaw))), 1), **m}
            if box:
                r['obstacle_gap_m'] = round(min(gap_to_box(q[2], q[3], q[4], *box)
                                                for q in rows[::5]), 3)
                print(f'     smallest true gap to the unmapped box: {r["obstacle_gap_m"]} m')
            res.append(r)
            print(f'{k:2d} {name:19s} {status:9s} {dt:5.1f}s  crab mean {m.get("crab_mean_deg")} '
                  f'p95 {m.get("crab_p95_deg")} deg, sideways {m.get("sideways_m")} of '
                  f'{m.get("distance_m")} m, cmd vy max {m.get("cmd_vy_max")}, loc yaw err max '
                  f'{m.get("loc_yaw_err_max_deg")} deg, end err {r["end_err_m"]} m', flush=True)
        # heading drift of wheel odometry against the truth, over the whole run
        tot_t = tot_o = 0.0
        for p, q in zip(n.rows, n.rows[1:]):
            if q[1] - p[1] < 0.2:
                tot_t += abs(wrap(q[4] - p[4]))
                tot_o += abs(wrap(q[13] - p[13]))

        def summ(sel):
            d = sum(r['distance_m'] for r in sel)
            return {'legs': len(sel), 'distance_m': round(d, 1),
                    'crab_mean_deg': round(sum(r['crab_mean_deg'] * r['distance_m']
                                               for r in sel) / d, 1),
                    'crab_p95_deg_worst': max(r['crab_p95_deg'] for r in sel),
                    'share_over_5deg': round(sum(r['share_over_5deg'] * r['distance_m']
                                                 for r in sel) / d, 3),
                    'sideways_share': round(sum(r['sideways_m'] for r in sel) / d, 3),
                    'time_s': round(sum(r['sim_s'] for r in sel), 1)}
        good = [r for r in res if 'crab_mean_deg' in r]
        out = {'tag': a.tag, 'succeeded': sum(r['status'] == 'SUCCEEDED' for r in res),
               'total': len(res), 'corridor': summ([r for r in good if r['corridor']]),
               'all': summ(good), 'recoveries': sum(r['recoveries'] or 0 for r in res),
               'odom_yaw_scale': round(tot_o / tot_t, 4) if tot_t else None,
               'total_rotation_rad': round(tot_t, 1),
               'sim_time_s': round((n.get_clock().now() - t0).nanoseconds * 1e-9, 1), 'legs': res}
        print('SUMMARY', json.dumps({k: v for k, v in out.items() if k != 'legs'}), flush=True)
        os.makedirs(OUT, exist_ok=True)
        with open(os.path.join(OUT, f'straight_{a.tag}.json'), 'w') as fh:
            json.dump(out, fh, indent=1)
        with open(os.path.join(OUT, f'straight_{a.tag}.csv'), 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow('leg t x y yaw cmd_vx cmd_vy cmd_wz est_x est_y est_yaw odom_x odom_y '
                       'odom_yaw est_t odom_t'.split())
            w.writerows([[r[0]] + [round(v, 4) for v in r[1:]] for r in n.rows])
    finally:
        bridge.terminate()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
