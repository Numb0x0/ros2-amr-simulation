#!/usr/bin/env python3
"""Print Gazebo ground-truth poses of the robot and every graspable object, with the room
each one is in. Test verification only: nothing on the robot reads this."""
import os
import re
import subprocess

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sem = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'rooms.yaml')))


def pose(model):
    try:
        out = subprocess.run(['gz', 'model', '-m', model, '-p'], capture_output=True,
                             text=True, timeout=10).stdout
    except subprocess.TimeoutExpired:
        return None
    nums = re.findall(r'\[([-\d.e ]+)\]', out)
    return [float(v) for v in nums[-2].split()] if len(nums) >= 2 else None


def room(x, y):
    for r, info in sem['rooms'].items():
        x0, x1, y0, y1 = info['bounds']
        if x0 <= x <= x1 and y0 <= y <= y1:
            return f'Room {r}'
    return 'corridor'


for name in ['amr'] + [o['gz_name'] for o in sem['objects'].values()]:
    p = pose(name)
    if p is None:
        print(f'  {name:12s} (no pose)')
        continue
    start = next((o for o in sem['objects'].values() if o['gz_name'] == name), None)
    moved = ''
    if start:
        ix, iy, _ = start['initial_pose']
        d = ((p[0] - ix) ** 2 + (p[1] - iy) ** 2) ** 0.5
        moved = f'  moved {d:.2f} m from its start' if d > 0.05 else '  (at its start)'
    print(f'  {name:12s} ({p[0]:7.3f}, {p[1]:7.3f}, {p[2]:6.3f})  {room(p[0], p[1])}{moved}')
