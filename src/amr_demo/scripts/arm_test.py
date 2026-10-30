#!/usr/bin/env python3
"""MoveIt arm test on the CAD robot: stow, top-down floor pre-grasp/grasp, gripper, lift,
low-table place pose, back to stow. Prints commanded vs measured TCP (TF) for each step."""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from amr_demo.arm_client import ArmClient, make_pose, start_spinning, top_down_quat

STOW = [0.0, -0.35, 2.2, 1.2, 0.0, 0.0]


def main():
    rclpy.init()
    node = Node('arm_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
    arm = ArmClient(node)
    tfb = Buffer()
    TransformListener(tfb, node)
    start_spinning(node)
    if not arm.wait_ready(90):
        print('MoveIt / joint states not ready'); return 1

    def tcp():
        t = tfb.lookup_transform('base_footprint', 'tcp', Time())
        p = t.transform.translation
        return round(p.x, 3), round(p.y, 3), round(p.z, 3)

    def cam():
        t = tfb.lookup_transform('base_footprint', 'camera_optical_frame', Time())
        p, r = t.transform.translation, t.transform.rotation
        # optical z axis (viewing direction) in base_footprint
        x, y, z, w = r.x, r.y, r.z, r.w
        d = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
        pitch = math.degrees(math.atan2(-d[2], math.hypot(d[0], d[1])))
        return f'cam=({p.x:.3f},{p.y:.3f},{p.z:.3f}) looking {pitch:.0f} deg below horizontal'

    results = []

    def step(name, fn):
        t0 = time.monotonic()
        out = fn()
        time.sleep(0.5)
        try:
            pos = tcp()
        except Exception as e:  # noqa: BLE001
            pos = f'tf error {e}'
        results.append((name, out, pos))
        print(f'{name:28s} -> {out}  tcp={pos}  ({time.monotonic()-t0:.1f}s)', flush=True)
        return out

    q = top_down_quat(0.0)
    R = float(sys.argv[1]) if len(sys.argv) > 1 else 0.22       # radius from J1 axis
    gx = 0.125 + R
    # top-down poses are limited to TCP z <= ~0.23 by the J4 limit, so the carry/tuck pose
    # holds the gripper top-down beside J1 (arm swung 90 deg left, inside the footprint)
    carry = make_pose(0.125, 0.16, 0.22, top_down_quat(math.pi / 2))
    LOOK = [0.0, 0.0, 0.3, 1.445, 0.0, 0.0]   # tool 10 deg below horizontal; camera ~35 deg down
    step('tuck (side, top-down)', lambda: arm.move_pose(carry))
    step('look pose (joints)', lambda: arm.move_joints(LOOK))
    print(cam(), flush=True)
    step('pregrasp floor (z 0.12)', lambda: arm.move_pose(make_pose(gx, 0, 0.12, q)))
    step('open gripper 64 mm', lambda: arm.gripper(0.012))
    step('descend to z 0.028', lambda: arm.move_line([make_pose(gx, 0, 0.028, q)]))
    step('close (no object)', lambda: arm.gripper(-0.008))
    step('lift to z 0.12', lambda: arm.move_line([make_pose(gx, 0, 0.12, q)]))
    step('carry (side, top-down)', lambda: arm.move_pose(carry))
    px = 0.125 + 0.20      # place point on a 0.15 m table: box centre z 0.175
    step('preplace (z 0.215)', lambda: arm.move_pose(make_pose(px, 0, 0.215, q)))
    step('place height (z 0.177)', lambda: arm.move_line([make_pose(px, 0, 0.177, q)]))
    step('open to release', lambda: arm.gripper(0.012))
    step('retreat up (z 0.21)', lambda: arm.move_line([make_pose(px, 0, 0.21, q)]))
    step('tuck (side, top-down)', lambda: arm.move_pose(carry))
    ok = sum(1 for r in results if (r[1][0] if isinstance(r[1], tuple) and isinstance(r[1][0], bool) else True))
    print(f'ARM_TEST {ok}/{len(results)} steps OK; final joints {[round(v, 3) for v in arm.arm_positions()]}')
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
