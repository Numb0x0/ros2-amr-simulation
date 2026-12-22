#!/usr/bin/env python3
"""Look-pose perception check: arm to 'look', save the wrist-camera image and the detector
debug image, count detections per output topic and print the last ones."""
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

from amr_interfaces.srv import SetArmPose

OUT = os.environ.get('AMR_OUT') or os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'test_output'))
os.makedirs(OUT, exist_ok=True)


def main():
    rclpy.init()
    n = Node('look_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
    cli = n.create_client(SetArmPose, '/manipulation/arm_pose')
    if not cli.wait_for_service(timeout_sec=60):
        print('arm_pose service missing'); return 1
    f = cli.call_async(SetArmPose.Request(name='look'))
    rclpy.spin_until_future_complete(n, f, timeout_sec=60)
    print('look pose:', f.result().success, f.result().message, flush=True)
    got = {'/detected_object': [], '/detected_object_odom': [], '/detected_object_base': []}
    for t in got:
        n.create_subscription(PoseStamped, t, lambda m, t=t: got[t].append(m), 10)
    imgs = {}
    n.create_subscription(Image, '/camera/image', lambda m: imgs.__setitem__('rgb', m), 2)
    n.create_subscription(Image, '/detector/debug_image', lambda m: imgs.__setitem__('dbg', m), 2)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 8.0:
        rclpy.spin_once(n, timeout_sec=0.1)
    br = CvBridge()
    for k in ('rgb', 'dbg'):
        if k in imgs:
            cv2.imwrite(f'{OUT}/look_{k}.png', br.imgmsg_to_cv2(imgs[k], 'bgr8'))
    if 'rgb' in imgs:
        bgr = br.imgmsg_to_cv2(imgs['rgb'], 'bgr8')
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        m = cv2.inRange(hsv, (0, 150, 60), (5, 255, 255)) | cv2.inRange(hsv, (175, 150, 60), (180, 255, 255))
        print(f'look image: strict red px {int((m > 0).sum())}', flush=True)
        if (m > 0).any():
            ys, xs = np.nonzero(m)
            print(f'  red bbox x {xs.min()}-{xs.max()} y {ys.min()}-{ys.max()}', flush=True)
    for t, v in got.items():
        last = v[-1].pose.position if v else None
        print(f'{t}: {len(v)} msgs' + (f', last ({last.x:.3f}, {last.y:.3f}, {last.z:.3f}) {v[-1].header.frame_id}' if last else ''), flush=True)
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
