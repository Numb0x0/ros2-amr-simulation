#!/usr/bin/env python3
"""Compare the robot's report of a sorting mission with the simulator's truth.

    python3 sorting_check.py [out.json]      after "Sort the waste in Room F"

The robot's claim is the last message on /waste/report. The truth is where every waste model
lies now and what it is made of (rooms.yaml, section waste_items). Verification only: nothing
on the robot reads this. Exit code 1 if an item lies in a wrong compartment.
"""
import json
import math
import os
import sys
import time

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from amr_demo import gz_truth

HERE = os.path.dirname(os.path.abspath(__file__))
SEM = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'rooms.yaml')))


def place(p):
    """'compartment paper', 'Room F', 'corridor' or 'in the air'."""
    st = SEM['station']
    x, y = p[0] - st['front_x'], p[1] - st['centre_y']
    if 0 <= x <= st['depth'] and abs(y) <= st['width'] / 2:
        c = min(st['compartments'], key=lambda k: abs(st['compartments'][k] - y))
        return f'compartment {c}' if p[2] < st['rim_height'] else 'above the station'
    if p[2] > 0.08:
        return 'in the air'
    for r, i in SEM['rooms'].items():
        x0, x1, y0, y1 = i['bounds']
        if x0 <= p[0] <= x1 and y0 <= p[1] <= y1:
            return f'Room {r}'
    return 'corridor'


def last_report():
    rclpy.init()
    n = Node('sorting_check')
    got = []
    n.create_subscription(String, '/waste/report', lambda m: got.append(json.loads(m.data)),
                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    t = time.monotonic()
    while not got and time.monotonic() - t < 10:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_node()
    rclpy.shutdown()
    return got[-1] if got else []


def main():
    claim, poses = last_report(), gz_truth.poses()
    rows, wrong = [], 0
    for name, t in SEM['waste_items'].items():
        p = poses.get(name)
        if p is None:
            continue
        ix, iy, _ = t['initial_pose']
        c = min(claim, key=lambda k: math.hypot(k['x'] - ix, k['y'] - iy), default=None)
        if c is not None and math.hypot(c['x'] - ix, c['y'] - iy) > 0.35:
            c = None
        where = place(p)
        ok = where == f'compartment {t["compartment"]}'
        bad = where.startswith('compartment') and not ok
        wrong += bad
        rows.append({'item': name, 'material': t['material'], 'room': t['room'],
                     'true_place': where, 'right_compartment': ok, 'wrong_compartment': bad,
                     'moved_m': round(math.hypot(p[0] - ix, p[1] - iy), 2),
                     'claim': c and {k: c.get(k) for k in ('status', 'material', 'note', 'p', 'views',
                                                           'attempts', 'confirmed', 'size')},
                     'position_error_m': c and round(math.hypot(c['x'] - ix, c['y'] - iy), 3)})
        print(f'{name:14s} {t["material"]:9s} true: {where:20s} '
              f'{"RIGHT" if ok else "WRONG" if bad else "-":5s} robot: '
              + (f'{c["status"]:6s} {c["note"][:90]}' if c else 'not in the report'))
    extra = [c for c in claim if all(math.hypot(c['x'] - t['initial_pose'][0], c['y'] - t['initial_pose'][1]) > 0.35
                                     for t in SEM['waste_items'].values())]
    for c in extra:
        near = min(SEM['objects'].values(), key=lambda o: math.hypot(o['initial_pose'][0] - c['x'],
                                                                     o['initial_pose'][1] - c['y']))
        d = math.hypot(near['initial_pose'][0] - c['x'], near['initial_pose'][1] - c['y'])
        print(f'also reported at ({c["x"]}, {c["y"]}): {c["status"]}: {c["note"][:90]}'
              + (f'   [truth: {near["gz_name"]}]' if d < 0.35 else '   [nothing known there]'))
    n = sum(r['right_compartment'] for r in rows)
    print(f'{n} items in the right compartment, {wrong} in a wrong one')
    if len(sys.argv) > 1:
        json.dump({'items': rows, 'extra': extra}, open(sys.argv[1], 'w'), indent=1)
    sys.exit(1 if wrong else 0)


if __name__ == '__main__':
    main()
