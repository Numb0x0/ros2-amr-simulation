#!/usr/bin/env python3
"""Client for manip_test.sh: look pose, camera check, pick (estimate off by ~1.4 cm),
carry, place on the floor 0.33 m ahead, tuck. Prints gz ground truth after each step."""
import subprocess
import sys
import time
import rclpy.duration

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3
from rclpy.node import Node
from rclpy.parameter import Parameter

from amr_interfaces.srv import PickObject, PlaceObject, SetArmPose
from amr_demo.arm_client import ArmClient, make_pose, top_down_quat
import os
import threading
import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import Image
OUT = os.environ.get('AMR_OUT') or os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'test_output'))
os.makedirs(OUT, exist_ok=True)


def truth(m='red_box'):
    out = subprocess.run(['gz', 'model', '-m', m, '-p'], capture_output=True, text=True).stdout
    return ' '.join(out.split('\n')[-3:-1]).replace('  ', ' ').strip()


def pose(frame, x, y, z):
    p = PoseStamped()
    p.header.frame_id = frame
    p.pose.position.x, p.pose.position.y, p.pose.position.z = x, y, z
    p.pose.orientation.w = 1.0
    return p


def main():
    rclpy.init()
    n = Node('manip_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
    cli = {'pose': n.create_client(SetArmPose, '/manipulation/arm_pose'),
           'pick': n.create_client(PickObject, '/manipulation/pick'),
           'place': n.create_client(PlaceObject, '/manipulation/place')}
    for c in cli.values():
        if not c.wait_for_service(timeout_sec=60):
            print('service missing', c.srv_name); return 1
    dets = []
    n.create_subscription(PoseStamped, '/detected_object_base', lambda m: dets.append(m), 10)

    def call(name, req, timeout=240):
        t0 = time.monotonic()
        f = cli[name].call_async(req)
        rclpy.spin_until_future_complete(n, f, timeout_sec=timeout)
        r = f.result()
        print(f'{name:6s} -> {r.success}: {r.message}  ({time.monotonic()-t0:.0f}s)', flush=True)
        print(f'        box truth {truth()}', flush=True)
        return r.success

    ok = [call('pose', SetArmPose.Request(name='look'))]
    t0 = time.monotonic()
    while time.monotonic() - t0 < 4:
        rclpy.spin_once(n, timeout_sec=0.1)
    if dets:
        p = dets[-1].pose.position
        print(f'look-pose camera: {len(dets)} detections, last ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) base_link')
    else:
        print('look-pose camera: no detection (box may be below the view at 0.345 m)')
    # camera view from the pre-grasp pose (diagnostic): move there directly with MoveIt
    arm = ArmClient(n)
    imgs = {}
    n.create_subscription(Image, '/camera/image', lambda m: imgs.__setitem__('rgb', m), 2)
    n.create_subscription(Image, '/camera/depth_image', lambda m: imgs.__setitem__('depth', m), 2)
    ex = MultiThreadedExecutor(num_threads=4); ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True); th.start()
    arm.wait_ready(30)
    print('pregrasp move', arm.move_pose(make_pose(0.345, 0.0, 0.12, top_down_quat(0.0))), flush=True)
    time.sleep(3.0)
    br = CvBridge()
    if 'rgb' in imgs:
        bgr = br.imgmsg_to_cv2(imgs['rgb'], 'bgr8')
        cv2.imwrite(f'{OUT}/pregrasp_rgb.png', bgr)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        m = cv2.inRange(hsv, (0, 150, 60), (5, 255, 255)) | cv2.inRange(hsv, (175, 150, 60), (180, 255, 255))
        loose = cv2.inRange(hsv, (0, 80, 30), (10, 255, 255)) | cv2.inRange(hsv, (170, 80, 30), (180, 255, 255))
        print(f'pregrasp image {bgr.shape}: strict red px {int((m > 0).sum())}, loose red px {int((loose > 0).sum())}', flush=True)
        if (loose > 0).any():
            ys, xs = np.nonzero(loose)
            sel = hsv[ys, xs]
            print(f'  loose-red HSV median {np.median(sel, axis=0)}, bbox x {xs.min()}-{xs.max()} y {ys.min()}-{ys.max()}', flush=True)
    else:
        print('pregrasp: no RGB image received', flush=True)
    if 'depth' in imgs:
        d = br.imgmsg_to_cv2(imgs['depth'], 'passthrough').astype(np.float32)
        fin = d[np.isfinite(d)]
        print(f'  depth: finite {fin.size}/{d.size}, min {fin.min() if fin.size else 0:.3f}, median {np.median(fin) if fin.size else 0:.3f}', flush=True)
    print(f'  detections so far: {len(dets)}', flush=True)
    if 'rgb' in imgs:
        from tf2_ros import Buffer, TransformListener
        from rclpy.time import Time as RTime
        h = imgs['rgb'].header
        print(f'  image frame {h.frame_id} stamp {h.stamp.sec}.{h.stamp.nanosec:09d}; node now {n.get_clock().now().nanoseconds/1e9:.3f}', flush=True)
        tfb = Buffer(); TransformListener(tfb, n)
        time.sleep(2.0)
        for tgt in ('base_link', 'odom'):
            try:
                tfb.lookup_transform(tgt, h.frame_id, RTime.from_msg(h.stamp), timeout=rclpy.duration.Duration(seconds=1.0))
                print(f'  TF {tgt} <- {h.frame_id} at image stamp: OK', flush=True)
            except Exception as e:  # noqa: BLE001
                print(f'  TF {tgt} <- {h.frame_id} at image stamp FAILED: {str(e)[:300]}', flush=True)
            try:
                t = tfb.lookup_transform(tgt, h.frame_id, RTime())
                print(f'  TF latest stamp {t.header.stamp.sec}.{t.header.stamp.nanosec:09d}', flush=True)
            except Exception as e:  # noqa: BLE001
                print(f'  TF latest FAILED {str(e)[:200]}', flush=True)
    ex.remove_node(n)
    req = PickObject.Request(object_id='red_box', object_pose=pose('base_footprint', 0.355, 0.010, 0.02),
                             object_size=Vector3(x=0.04, y=0.04, z=0.04))
    ok.append(call('pick', req))
    if ok[-1]:
        ok.append(call('place', PlaceObject.Request(object_id='red_box',
                                                    place_pose=pose('base_footprint', 0.33, 0.0, 0.02))))
    ok.append(call('pose', SetArmPose.Request(name='tuck')))
    print(f'MANIP_TEST {sum(ok)}/{len(ok)} calls OK')
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
