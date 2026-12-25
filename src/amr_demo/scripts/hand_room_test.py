#!/usr/bin/env python3
"""What does the hand do when something stands beside the object? Run it while the demo is up and
the robot stands idle with 0.6 m of free floor in front of it.

The food tin is moved in front of the robot, and grey posts, 60 mm high, are put beside it:
  1 one post where a finger would land: the hand has to turn and take the tin from the other side
  2 posts on both sides: the robot has to leave the tin alone, without touching anything
  3 one post, but the camera is not allowed to help: a finger comes down on it. The hand has to
    stop and go up again. Measured: largest force, and how far the hand went on after contact
At the end the tin goes back to where it was."""
import math
import os
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, Vector3
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from amr_demo import gz_truth
from amr_interfaces.srv import PickObject, SetArmPose

TIN, SIZE = 'waste_tin', (0.054, 0.054, 0.035)
AHEAD, SIDE = 0.35, 0.046              # m: tin in front of the robot, posts beside the tin
WORLD = '/world/amr_building'


def gz(service, kind, request):
    r = subprocess.run(['gz', 'service', '-s', f'{WORLD}/{service}', '--reqtype', f'gz.msgs.{kind}',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '20000', '--req', request],
                       capture_output=True, text=True)
    return 'true' in r.stdout


def post(name, x, y, yaw):
    """12 x 30 mm, 60 mm tall, fixed to the floor."""
    box = '<geometry><box><size>0.03 0.012 0.06</size></box></geometry>'
    return gz('create', 'EntityFactory', 'sdf: "<?xml version=\'1.0\'?><sdf version=\'1.9\'>'
              f"<model name='{name}'><static>true</static><pose>{x} {y} 0.03 0 0 {yaw}</pose>"
              f"<link name='link'><collision name='c'>{box}</collision><visual name='v'>{box}</visual>"
              '</link></model></sdf>"')


class Test(Node):
    def __init__(self):
        super().__init__('hand_room_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.aim = self.create_publisher(PointStamped, '/perception/target_item', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cli = {k: self.create_client(t, f'/manipulation/{k}') for k, t in (
            ('arm_pose', SetArmPose), ('pick', PickObject), ('release', Trigger))}
        self.log, self.watch = [], False
        self.create_subscription(Float32MultiArray, '/gripper/force', self.on_force, 50)

    def on_force(self, m):
        if self.watch:
            try:
                z = self.tf.lookup_transform('base_footprint', 'tcp', Time()).transform.translation.z
                self.log.append((max(m.data), z))
            except Exception:  # noqa: BLE001
                pass

    def call(self, name, req):
        self.cli[name].wait_for_service(timeout_sec=30)
        f, t = self.cli[name].call_async(req), time.monotonic()
        while not f.done() and time.monotonic() - t < 400:
            time.sleep(0.05)
        return f.result()

    def case(self, title, posts, lateral, camera):
        """posts: (dx, dy, turn) relative to the tin in the robot's frame."""
        rx, ry, _, yaw, _ = gz_truth.poses()['amr']
        c, s = math.cos(yaw), math.sin(yaw)

        def world(x, y):
            return rx + c * x - s * y, ry + s * x + c * y
        self.call('arm_pose', SetArmPose.Request(name='look'))
        put = world(AHEAD, lateral)
        gz('set_pose', 'Pose', f'name: "{TIN}", position: {{x: {put[0]}, y: {put[1]}, z: 0.002}}, '
           'orientation: {w: 1}')
        for i, (dx, dy, turn) in enumerate(posts):
            post(f'post_{i}', *world(AHEAD + dx, lateral + dy), yaw + turn)
        p = PointStamped()
        p.header.frame_id = 'odom'
        t = self.tf.lookup_transform('odom', 'base_footprint', Time()).transform
        a = 2 * math.atan2(t.rotation.z, t.rotation.w)
        p.point.x = p.point.y = math.nan
        if camera:
            p.point.x = t.translation.x + math.cos(a) * AHEAD - math.sin(a) * lateral
            p.point.y = t.translation.y + math.sin(a) * AHEAD + math.cos(a) * lateral
        self.aim.publish(p)
        self.call('arm_pose', SetArmPose.Request(name='over'))
        time.sleep(8)
        q = PoseStamped()
        q.header.frame_id = 'base_footprint'
        q.pose.position.x, q.pose.position.y, q.pose.position.z = AHEAD, lateral, SIZE[2]
        q.pose.orientation.w = 1.0
        self.log, self.watch = [], True
        r = self.call('pick', PickObject.Request(object_id=TIN, object_pose=q, grip_force=3.0,
                                                 object_size=Vector3(x=SIZE[0], y=SIZE[1], z=SIZE[2])))
        self.watch = False
        peak = max((f for f, _ in self.log), default=0.0)
        hit = next((i for i, (f, _) in enumerate(self.log) if f > 0.25), None)
        on = 1000 * (self.log[hit][1] - min(z for _, z in self.log[hit:])) if hit is not None else 0.0
        end = gz_truth.poses().get(TIN, (math.nan,) * 5)
        print(f'{title}: {"taken" if r.success else "not taken"}, largest force {peak:.1f} N'
              + (f', hand {on:.1f} mm lower than at first contact'
                 if hit is not None and not r.success else '')
              + ('' if r.success else f', tin moved {1000 * math.dist(end[:2], put):.0f} mm')
              + f'\n   {r.message}', flush=True)
        if r.success:
            self.call('release', Trigger.Request())
        for i in range(len(posts)):
            gz('remove', 'Entity', f'name: "post_{i}" type: MODEL')
        return r.success, r.message, peak, on


def main():
    rclpy.init()
    n = Test()
    ex = MultiThreadedExecutor(3)
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    home = gz_truth.poses()[TIN]
    left, front = (0.0, SIDE, 0.0), (SIDE, 0.0, math.pi / 2)
    a = n.case('1 post on one side', [left], 0.0, True)
    b = n.case('2 posts on both sides', [left, front], 0.0, True)
    c = n.case('3 post that the camera may not report', [left], -0.07, False)
    n.call('arm_pose', SetArmPose.Request(name='tuck'))
    gz('set_pose', 'Pose', f'name: "{TIN}", position: {{x: {home[0]}, y: {home[1]}, z: {home[2]}}}, '
       'orientation: {w: 1}')
    good = a[0] and 'turned' in a[1] and not b[0] and b[2] < 0.25 and not c[0] and 'stopped' in c[1] \
        and c[3] < 5.0
    print('PASS' if good else 'FAIL', flush=True)
    os._exit(0 if good else 1)          # rclpy may crash in its teardown while threads still spin


if __name__ == '__main__':
    main()
