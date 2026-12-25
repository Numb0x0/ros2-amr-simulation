#!/usr/bin/env python3
"""Waste detector on the wrist RGB-D camera: depth finds the object, a network names its material.

Per frame:
  depth + arm pose -> every small object on the floor (small_objects.py: position, size,
  direction; no colour and no training involved)
  each object with enough pixels -> cut-out picture -> EfficientNet-Lite0 (waste_classifier.py)
  -> probabilities for paper, plastic, metal, glass, other

The network runs only on objects at least `min_pixels` wide: from 2 m away a can is 9 pixels
wide, and an answer would be a guess. Finding happens from afar, naming from close by.

Publishes
  /perception/items        std_msgs/String JSON  every frame:
                           {stamp, items: [{map:[x,y], odom:[x,y], base:[x,y], top, size:[l,w],
                            yaw (long side, odom), range_m, px, complete, p:[5]|null}], inside}
                           inside: what lies in the box given on /perception/look_inside
  /detected_object, _odom, _base   geometry_msgs/PoseStamped  only while a target is set: the
                           object nearest to it (position = centre, z = highest point,
                           orientation = long side). Same topics as the colour detector, so
                           approach and grasp do not care who has seen the object
  /perception/surroundings nav_msgs/OccupancyGrid  while the camera looks down on the followed
                           object: height of everything around it in mm, -1 = not seen (hand_room.py)
  /waste/debug_image       sensor_msgs/Image     boxes, material, confidence
  /perception/items_looked sensor_msgs/Image     reduced depth image of this frame, for
                           the map of the floor already seen (floor_watch.py)
Subscribes
  /perception/target_item  geometry_msgs/PointStamped (latched), frame odom; NaN = no target
  /perception/look_inside  std_msgs/Float32MultiArray (latched) [x0,x1,y0,y1,z0,z1] in
                           base_footprint; empty = off. For checking a compartment
"""
import json
import math
import os

import cv2
import message_filters
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32MultiArray, String
from tf2_ros import Buffer, TransformListener

from amr_demo.floor_watch import LOOKED, looked_image, quat_matrix, yaw_of
from amr_demo.hand_room import CELL, CELLS, HeightMap
from amr_demo.small_objects import DepthRays, cut_out, find_small_objects, heights
from amr_demo.waste_classifier import STREAMS, WasteClassifier

BODY = (0.26, 0.20)     # half length and width of the robot (m): with the arm tucked in, the camera
                        # sees the front wheel, which looks like a 10 cm object on the floor
CLOSE = 0.30            # m: a camera lower than this looks at one object, not at the room
FINGERS_END = 0.085     # m along the optical axis: nearer pixels show the robot's own fingers
COLOUR = {'paper': (60, 120, 170), 'plastic': (0, 190, 230), 'metal': (170, 120, 60),
          'glass': (80, 160, 60), 'other': (120, 120, 120)}


class WasteDetector(Node):
    def __init__(self):
        super().__init__('waste_detector')
        model = os.path.join(get_package_share_directory('amr_demo'), 'models',
                             'waste_lite0.onnx')
        self.declare_parameter('model_path', model)
        self.declare_parameter('max_range_m', 2.6)
        self.declare_parameter('max_named_per_frame', 4)
        self.declare_parameter('target_radius_m', 0.20)
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.info, self.rays, self.target, self.inside = None, None, None, None
        self.around = None                  # HeightMap around the target, odom frame
        self.net = None
        try:
            self.net = WasteClassifier(self.get_parameter('model_path').value)
        except Exception as e:  # noqa: BLE001 - without the network objects are still found
            self.get_logger().error(f'cannot load the waste classifier: {e}. Objects are found '
                                    'but NOT named.')
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PointStamped, '/perception/target_item', self.on_target, latched)
        self.create_subscription(Float32MultiArray, '/perception/look_inside', self.on_inside,
                                 latched)
        rgb = message_filters.Subscriber(self, Image, '/camera/image', qos_profile=1)
        depth = message_filters.Subscriber(self, Image, '/camera/depth_image', qos_profile=1)
        self.sync = message_filters.ApproximateTimeSynchronizer([rgb, depth], 2, 0.1)
        self.sync.registerCallback(self.on_frames)
        self.pub = self.create_publisher(String, '/perception/items', 10)
        self.pub_pose = {f: self.create_publisher(PoseStamped, t, 10) for f, t in
                         (('map', '/detected_object'), ('odom', '/detected_object_odom'),
                          ('base_link', '/detected_object_base'))}
        self.pub_around = self.create_publisher(OccupancyGrid, '/perception/surroundings', 1)
        self.pub_dbg = self.create_publisher(Image, '/waste/debug_image', 2)
        self.pub_looked = self.create_publisher(Image, LOOKED['items'], 10)
        if self.net:
            self.get_logger().info(f'waste_detector ready: {STREAMS}, "not sure" below '
                                   f'{self.net.threshold:.2f}, needs {self.net.min_pixels} pixels')

    def on_info(self, msg):
        if self.rays is None or self.rays.shape != (msg.height, msg.width):
            self.rays = DepthRays.from_info(msg)
        self.info = msg

    def on_target(self, msg):
        p = msg.point
        self.target = None if math.isnan(p.x) else (p.x, p.y)

    def on_inside(self, msg):
        self.inside = [float(v) for v in msg.data] if len(msg.data) == 6 else None

    # ------------------------------------------------------------------ transforms
    def pose_of(self, parent, child, stamp):
        """(rotation 3x3, translation) at the image time; waits a little for late joint data."""
        for when, wait in ((Time.from_msg(stamp), 0.15), (Time(), 0.05)):
            try:
                t = self.tf.lookup_transform(parent, child, when,
                                             timeout=Duration(seconds=wait)).transform
                return quat_matrix(t.rotation), np.array([t.translation.x, t.translation.y,
                                                          t.translation.z]), yaw_of(t.rotation)
            except Exception:  # noqa: BLE001
                continue
        return None

    # ------------------------------------------------------------------ frames
    def on_frames(self, rgb_msg, depth_msg):
        if self.rays is None:
            return
        stamp = rgb_msg.header.stamp
        cam = self.pose_of('base_footprint', 'camera_optical_frame', stamp)
        if cam is None:
            return
        bgr = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough').astype(np.float32)
        B = np.eye(4)
        B[:3, :3], B[:3, 3] = cam[0], cam[1]
        objs = [o for o in find_small_objects(depth, self.rays, B,
                                              self.get_parameter('max_range_m').value)
                if not (abs(o.x) < BODY[0] and abs(o.y) < BODY[1])]
        odom = self.pose_of('odom', 'base_footprint', stamp)
        mapp = self.pose_of('map', 'base_footprint', stamp)
        near = [o for o in objs if self.net and max(o.box[2:]) >= self.net.min_pixels]
        near = near[:self.get_parameter('max_named_per_frame').value]
        prob = dict(zip(map(id, near), self.net([cut_out(bgr, o) for o in near]))) if near else {}
        items = []
        for o in objs:
            e = {'base': [round(o.x, 4), round(o.y, 4)], 'top': round(o.top, 4),
                 'size': [round(o.length, 4), round(o.width, 4)], 'range_m': round(o.range_m, 3),
                 'px': max(o.box[2:]), 'complete': bool(o.complete), 'p': None}
            for name, t in (('odom', odom), ('map', mapp)):
                if t is not None:
                    q = t[0] @ np.array([o.x, o.y, 0.0]) + t[1]
                    e[name] = [round(float(q[0]), 4), round(float(q[1]), 4)]
            if odom is not None:
                e['yaw'] = round(o.yaw + odom[2], 4)
            if id(o) in prob:
                e['p'] = [round(float(v), 4) for v in prob[id(o)]]
            items.append(e)
        out = {'stamp': stamp.sec + stamp.nanosec * 1e-9, 'items': items}
        if self.inside:
            out['inside'] = self.look_inside(depth, B)
        self.pub.publish(String(data=json.dumps(out)))
        if self.target is not None and odom is not None:
            self.publish_target(items, objs, odom, mapp, stamp)
            if B[2][3] < CLOSE and B[2][2] < -0.8:
                self.publish_around(depth, B, odom, stamp)
        if self.pub_looked.get_subscription_count():
            self.pub_looked.publish(looked_image(depth, depth_msg.header))
        if self.pub_dbg.get_subscription_count():
            self.debug(bgr, objs, prob, rgb_msg.header)

    def look_inside(self, depth, B):
        """How much is visible inside a box in the base frame, e.g. on the floor of a
        compartment: number of pixels and the highest point."""
        x0, x1, y0, y1, z0, z1 = self.inside
        d = np.where(np.isfinite(depth), depth, 0.0).astype(np.float32)
        X, Y, Z = self.rays.to_base(d, B)
        k = (d > 0.08) & (X > x0) & (X < x1) & (Y > y0) & (Y < y1) & (Z > z0) & (Z < z1)
        n = int(k.sum())
        return {'pixels': n, 'top': round(float(np.percentile(Z[k], 95)), 3) if n > 20 else None}

    def publish_target(self, items, objs, odom, mapp, stamp):
        best = None
        for e, o in zip(items, objs):
            d = math.hypot(e['odom'][0] - self.target[0], e['odom'][1] - self.target[1])
            if d < self.get_parameter('target_radius_m').value and (best is None or d < best[0]):
                best = (d, o)
        if best is None:
            return
        o = best[1]
        for frame, t in (('map', mapp), ('odom', odom), ('base_link', None)):
            if frame == 'base_link':
                b = self.pose_of('base_link', 'base_footprint', stamp)
                if b is None:
                    continue
                t = b
            if t is None:
                continue
            q = t[0] @ np.array([o.x, o.y, o.top]) + t[1]
            ps = PoseStamped()
            ps.header.frame_id, ps.header.stamp = frame, stamp
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, q)
            yaw = o.yaw + t[2]
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.pub_pose[frame].publish(ps)

    def publish_around(self, depth, B, odom, stamp):
        """Add this picture to the height map around the target (nearly straight down only)."""
        m, (tx, ty) = self.around, self.target
        if m is None or math.hypot(m.x - tx, m.y - ty) > 0.03:
            m = self.around = HeightMap(tx, ty)
        _, ok, X, Y, H = heights(depth, self.rays, B, 0.6, FINGERS_END)
        ok &= (np.abs(X) > BODY[0]) | (np.abs(Y) > BODY[1])
        R, t = odom[0], odom[1]
        m.add((R[0, 0] * X + R[0, 1] * Y + t[0])[ok], (R[1, 0] * X + R[1, 1] * Y + t[1])[ok], H[ok])
        g = OccupancyGrid()
        g.header.frame_id, g.header.stamp = 'odom', stamp
        g.info.resolution, g.info.width, g.info.height = CELL, CELLS, CELLS
        g.info.origin.position.x, g.info.origin.position.y = float(m.x0), float(m.y0)
        g.info.origin.orientation.w = 1.0
        g.data = m.to_bytes().ravel().tolist()
        self.pub_around.publish(g)

    def debug(self, bgr, objs, prob, header):
        dbg = bgr.copy()
        for o in objs:
            x, y, w, h = o.box
            text, col = f'{o.length * 100:.0f}x{o.width * 100:.0f} cm', (255, 255, 255)
            if id(o) in prob:
                p = prob[id(o)]
                k = int(np.argmax(p))
                sure = p[k] >= self.net.threshold
                text = f'{STREAMS[k] if sure else "not sure"} {100 * p[k]:.0f}%'
                col = COLOUR[STREAMS[k]] if sure else (255, 255, 255)
            cv2.rectangle(dbg, (x, y), (x + w, y + h), col, 2 if id(o) in prob else 1)
            cv2.putText(dbg, text, (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, col, 1,
                        cv2.LINE_AA)
        out = self.bridge.cv2_to_imgmsg(dbg, 'bgr8')
        out.header = header
        self.pub_dbg.publish(out)


def main():
    rclpy.init()
    n = WasteDetector()
    ex = MultiThreadedExecutor(num_threads=3)      # TF must not wait behind image processing
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
