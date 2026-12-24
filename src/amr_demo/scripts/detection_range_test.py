#!/usr/bin/env python3
"""At what distance does the colour detector still see a 4 cm box? (sensor model)

The robot stands still in the corridor with the arm in the survey pose. A box is put at a
grid of distances and bearings in front of the camera, with a random yaw, and the share of
camera frames that report its colour is counted. Floor coverage may only credit floor at
distances where this share is close to 1.

    ros2 run / demo.launch.py must be running, robot at the origin, heading +x.
    python3 detection_range_test.py [out.csv]
"""
import csv
import json
import math
import random
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from amr_interfaces.srv import SetArmPose

BOX = {'red': 'red_box_b', 'green': 'green_box_b', 'blue': 'blue_box_b'}
DEPTHS = [0.7, 1.0, 1.4, 1.8, 2.0, 2.2, 2.4, 2.6, 2.8, 3.0, 3.2, 3.4, 3.6, 3.8, 4.0, 4.2, 4.5]
BEARINGS = [0.0, 15.0, -25.0, 31.0]             # deg from the optical axis (half view 34.5)
FRAMES = 6


def set_pose(name, x, y, yaw, z=0.0205):
    req = (f'name: "{name}", position: {{x: {x:.4f}, y: {y:.4f}, z: {z}}}, orientation: '
           f'{{z: {math.sin(yaw / 2):.5f}, w: {math.cos(yaw / 2):.5f}}}')
    r = subprocess.run(['gz', 'service', '-s', '/world/amr_building/set_pose', '--reqtype',
                        'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '4000',
                        '--req', req], capture_output=True, text=True).stdout
    return 'true' in r


class Probe(Node):
    def __init__(self):
        super().__init__('detection_range_test',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.frames = []
        self.create_subscription(String, '/perception/objects', self.on_objects, 20)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.arm = self.create_client(SetArmPose, '/manipulation/arm_pose')

    def on_objects(self, m):
        self.frames.append(json.loads(m.data))

    def spin_for(self, cond, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout and not cond():
            rclpy.spin_once(self, timeout_sec=0.05)
        return cond()

    def pose(self, name):
        self.arm.wait_for_service(timeout_sec=20.0)
        f = self.arm.call_async(SetArmPose.Request(name=name))
        self.spin_for(f.done, 90.0)
        return f.result()


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'detection_range.csv'
    rclpy.init()
    n = Probe()
    r = n.pose('survey')
    print('arm pose survey:', r.success, r.message, flush=True)
    time.sleep(1.0)
    n.spin_for(lambda: n.tf.can_transform('base_footprint', 'camera_optical_frame', Time()), 20)
    t = n.tf.lookup_transform('base_footprint', 'camera_optical_frame', Time()).transform
    q = t.rotation
    down = math.asin(2 * (q.x * q.x + q.y * q.y) - 1)     # optical axis (z) below the horizon
    cx, cy, cz = t.translation.x, t.translation.y, t.translation.z
    print(f'camera at ({cx:.3f}, {cy:.3f}, {cz:.3f}) in base_footprint, optical axis '
          f'{math.degrees(down):.1f} deg down', flush=True)
    rng = random.Random(1)
    rows = []
    for colour, model in BOX.items():
        for d in DEPTHS:
            for b in BEARINGS:
                # d is the depth along the optical axis of the box centre on the floor
                h = (d - cz * math.sin(down) + 0.02 * math.sin(down)) / math.cos(down)
                x, y = cx + h, cy + d * math.tan(math.radians(b))
                if abs(y) > 0.85 or not set_pose(model, x, y, rng.uniform(-math.pi, math.pi)):
                    continue
                t0 = n.get_clock().now().nanoseconds * 1e-9 + 0.35
                n.frames = []
                n.spin_for(lambda: sum(f['stamp'] > t0 for f in n.frames) >= FRAMES, 15.0)
                fr = [f for f in n.frames if f['stamp'] > t0][:FRAMES]
                hits = [o for f in fr for o in f['objects'] if o['colour'] == colour]
                rows.append([colour, d, b, len(fr), len(hits),
                             round(sum(o['range_m'] for o in hits) / len(hits), 3) if hits else ''])
        set_pose(model, 8.0, 0.45, 0.0)             # out of the way
    with open(out, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['colour', 'depth_m', 'bearing_deg', 'frames', 'hits', 'measured_depth_m'])
        w.writerows(rows)
    print('share of frames in which the box was reported, by depth along the optical axis')
    print('depth   ' + '  '.join(f'{c:>6s}' for c in BOX) + '     all   by bearing '
          + str(BEARINGS))
    for d in DEPTHS:
        def share(sel):
            s = [r for r in rows if r[1] == d and sel(r)]
            f = sum(r[3] for r in s)
            return f'{sum(r[4] for r in s) / f:6.2f}' if f else '   -  '
        print(f'{d:4.2f} m  ' + '  '.join(share(lambda r, c=c: r[0] == c) for c in BOX)
              + '  ' + share(lambda r: True) + '   '
              + ' '.join(share(lambda r, b=b: r[2] == b) for b in BEARINGS))
    n.pose('tuck')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
