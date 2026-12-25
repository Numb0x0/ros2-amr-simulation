#!/usr/bin/env python3
"""Colour object detector on the wrist RGB-D camera (red / green / blue, extendable).

Per frame:
  RGB -> HSV -> one mask per known colour -> morphological open -> blobs
  each blob: depth median -> 3D point (camera intrinsics) -> physical size check
  (a 2-15 cm object, so sofas, plants and floor tints are rejected) -> TF.

The colour the robot is currently looking for is set on /perception/target_colour
(std_msgs/String, latched; default from the `target_colour` parameter; "none" = no pose topics). Only that
colour is published on the pose topics, so a room with red, green and blue objects
gives exactly the requested one.

Publishes
  /detected_object        geometry_msgs/PoseStamped  target colour, map frame
  /detected_object_odom   geometry_msgs/PoseStamped  target colour, odom frame
  /detected_object_base   geometry_msgs/PoseStamped  target colour, base_link frame
  /perception/objects     std_msgs/String (JSON)      every colour seen in this frame:
                          [{colour, range_m, width_m, px:[u,v], map:[x,y,z] | null}]
  /detector/debug_image   sensor_msgs/Image           labelled boxes (target = thick)
  /perception/looked      sensor_msgs/Image           reduced depth image of this frame, for
                          the map of the floor already seen (floor_watch.py)
The pose orientation is the face yaw (mod 90 deg) from the blob's min-area rectangle;
it is meaningful only in a near top-down view (the grasp pose).

Why classical vision and not a network here: the objects are defined by colour, HSV
thresholding is exact for that, runs at camera rate on a CPU and needs no dataset.
A learned detector is used where colour is not enough (see hazard_detector.py).
"""
import json
import math

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs

from amr_demo.floor_watch import LOOKED, looked_image

# OpenCV HSV: H 0-179, S and V 0-255. Saturated colours only: the room floors are tinted
# (S about 80-100) and the furniture is S < 170.
COLOUR_BANDS = {
    'red': [((0, 150, 60), (5, 255, 255)), ((175, 150, 60), (180, 255, 255))],
    'green': [((45, 170, 50), (85, 255, 255))],
    'blue': [((100, 170, 50), (130, 255, 255))],
}
DRAW = {'red': (0, 0, 255), 'green': (0, 200, 0), 'blue': (255, 80, 0)}


def find_blobs(bgr, colour, min_area):
    """All plausible blobs of one colour, largest first: [(contour, filled mask)]."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in COLOUR_BANDS[colour]:
        mask |= cv2.inRange(hsv, lo, hi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in sorted(contours, key=cv2.contourArea, reverse=True):
        if cv2.contourArea(c) < min_area:
            break
        _, _, w, h = cv2.boundingRect(c)
        if not 0.33 < w / float(h) < 3.0:      # a box face is roughly square
            continue
        blob = np.zeros_like(mask)
        cv2.drawContours(blob, [c], -1, 255, -1)
        out.append((c, blob))
    return out


class ColourObjectDetector(Node):
    def __init__(self):
        super().__init__('colour_object_detector')
        self.declare_parameter('target_colour', 'red')
        self.declare_parameter('min_area_px', 16)   # 4 cm box at ~3.4 m (480x360)
        self.declare_parameter('max_range_m', 3.0)
        self.declare_parameter('min_width_m', 0.015)
        self.declare_parameter('max_width_m', 0.15)
        self.target = self.get_parameter('target_colour').value
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.info = None
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/perception/target_colour', self.on_target, latched)
        # keep only the newest frames: under load a deeper queue made the detector work on
        # images up to seconds old (taken while the arm or base was still moving)
        rgb = message_filters.Subscriber(self, Image, '/camera/image', qos_profile=1)
        depth = message_filters.Subscriber(self, Image, '/camera/depth_image', qos_profile=1)
        self.sync = message_filters.ApproximateTimeSynchronizer([rgb, depth], 2, 0.1)
        self.sync.registerCallback(self.on_frames)
        self.pub_map = self.create_publisher(PoseStamped, '/detected_object', 10)
        self.pub_odom = self.create_publisher(PoseStamped, '/detected_object_odom', 10)
        self.pub_base = self.create_publisher(PoseStamped, '/detected_object_base', 10)
        self.pub_all = self.create_publisher(String, '/perception/objects', 10)
        self.pub_dbg = self.create_publisher(Image, '/detector/debug_image', 2)
        self.pub_looked = self.create_publisher(Image, LOOKED['objects'], 10)
        self.get_logger().info(f'colour_object_detector ready (target: {self.target}; '
                               f'colours: {list(COLOUR_BANDS)})')

    def on_info(self, msg):
        self.info = msg

    def on_target(self, msg):
        c = msg.data.strip().lower()
        if c == 'none':                    # the waste detector provides the pose topics now
            self.target = None
            return
        if c not in COLOUR_BANDS:
            self.get_logger().warn(f'unknown colour {c!r}; known: {list(COLOUR_BANDS)}')
            return
        if c != self.target:
            self.get_logger().info(f'target colour: {self.target} -> {c}')
        self.target = c

    def on_frames(self, rgb_msg, depth_msg):
        if self.info is None:
            return
        bgr = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough').astype(np.float32)
        k = self.info.k
        dbg = bgr.copy()
        seen = []
        p = self.get_parameter
        for colour in COLOUR_BANDS:
            best = None
            for c, blob in find_blobs(bgr, colour, p('min_area_px').value):
                vals = depth[(blob > 0) & np.isfinite(depth) & (depth > 0.05)]
                if not vals.size:
                    continue
                z = float(np.median(vals))
                x, y, w, h = cv2.boundingRect(c)
                width = max(w, h) * z / k[0]
                if z > p('max_range_m').value or \
                        not p('min_width_m').value < width < p('max_width_m').value:
                    continue
                best = (c, z, width, (x, y, w, h))
                break
            if best is None:
                continue
            c, z, width, (x, y, w, h) = best
            mom = cv2.moments(c)
            u, v = mom['m10'] / mom['m00'], mom['m01'] / mom['m00']

            def ray(uu, vv, z=z):
                q = PointStamped()
                q.header = rgb_msg.header
                q.point.x = float((uu - k[2]) * z / k[0])   # boxPoints gives float32
                q.point.y = float((vv - k[5]) * z / k[4])
                q.point.z = float(z)
                return q
            centre = ray(u, v)
            entry = {'colour': colour, 'range_m': round(z, 3), 'width_m': round(width, 3),
                     'px': [round(u), round(v)], 'map': None}
            try:
                m = self.to_frame([centre], 'map', centre.header.frame_id,
                                  centre.header.stamp)[0]
                entry['map'] = [round(m.point.x, 3), round(m.point.y, 3), round(m.point.z, 3)]
            except Exception:  # noqa: BLE001 - no map frame (AMCL not running)
                pass
            seen.append(entry)
            is_target = colour == self.target
            if is_target:
                # two adjacent corners of the min-area rectangle give the face direction;
                # the visible face is ~half a box nearer than the centre (the arm layer
                # corrects for this with the object size)
                corners = cv2.boxPoints(cv2.minAreaRect(c))
                self.publish_point(centre, (ray(*corners[0]), ray(*corners[1])))
            cv2.rectangle(dbg, (x, y), (x + w, y + h), DRAW[colour], 2 if is_target else 1)
            cv2.putText(dbg, f'{colour}{"*" if is_target else ""} {z:.2f} m',
                        (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, DRAW[colour], 1)
        cv2.putText(dbg, f'target: {self.target}', (4, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                    (255, 255, 255), 1)
        self.pub_all.publish(String(data=json.dumps(
            {'stamp': rgb_msg.header.stamp.sec + rgb_msg.header.stamp.nanosec * 1e-9,
             'target': self.target, 'objects': seen})))
        if self.pub_looked.get_subscription_count():
            self.pub_looked.publish(looked_image(depth, depth_msg.header))
        out = self.bridge.cv2_to_imgmsg(dbg, 'bgr8')
        out.header = rgb_msg.header
        self.pub_dbg.publish(out)

    def to_frame(self, pts, frame, src, stamp):
        """Transform image points to `frame`. Whole chain at the image stamp when possible.
        Otherwise (the arm joint TFs lag the images by 0.15-0.6 s in simulation): camera ->
        base_link with the latest arm transform (the arm is still whenever detections are
        used), then base_link -> frame at the image stamp, so a base that moved since the
        image was taken does not shift the result (this cost 7-16 cm with the GUI running)."""
        try:
            t = self.tf.lookup_transform(frame, src, Time.from_msg(stamp),
                                         timeout=Duration(seconds=0.02))
            return [tf2_geometry_msgs.do_transform_point(p, t) for p in pts]
        except Exception:  # noqa: BLE001
            pass
        t_bc = self.tf.lookup_transform('base_link', src, Time(), timeout=Duration(seconds=0.05))
        out = []
        for p in pts:
            q = tf2_geometry_msgs.do_transform_point(p, t_bc)
            q.header.stamp = stamp
            out.append(q)
        if frame == 'base_link':
            return out
        try:
            t_fb = self.tf.lookup_transform(frame, 'base_link', Time.from_msg(stamp),
                                            timeout=Duration(seconds=0.1))
        except Exception:  # noqa: BLE001
            t_fb = self.tf.lookup_transform(frame, 'base_link', Time(),
                                            timeout=Duration(seconds=0.05))
        return [tf2_geometry_msgs.do_transform_point(q, t_fb) for q in out]

    def publish_point(self, p, edge):
        for frame, pub in (('map', self.pub_map), ('odom', self.pub_odom),
                           ('base_link', self.pub_base)):
            if not self.tf.can_transform(frame, p.header.frame_id, Time()):
                continue                                  # e.g. no map frame without AMCL
            try:
                q, e0, e1 = self.to_frame([p, *edge], frame, p.header.frame_id, p.header.stamp)
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'TF to {frame} failed: {e}', throttle_duration_sec=5.0)
                continue
            yaw = math.atan2(e1.point.y - e0.point.y, e1.point.x - e0.point.x)
            yaw = (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4   # faces repeat every 90 deg
            ps = PoseStamped()
            ps.header.frame_id = frame
            ps.header.stamp = p.header.stamp      # image time: consumers filter on it
            ps.pose.position = q.point
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            pub.publish(ps)


def main():
    rclpy.init()
    n = ColourObjectDetector()
    # TF must not wait behind image processing: with a single-threaded executor the TF
    # buffer of this node ran seconds late, so a fresh image was combined with an old arm
    # pose (grasp refinement overshot by the size of the last arm move, 2026-11-10)
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
