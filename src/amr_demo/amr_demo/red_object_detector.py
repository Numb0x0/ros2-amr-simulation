#!/usr/bin/env python3
"""Colour-based object detector on the robot's RGB-D camera (perception stage 1).

Pipeline per frame:
  RGB -> HSV -> red mask (two hue bands) -> morphological open -> largest blob
  depth at the blob (median of valid pixels) -> 3D point via camera intrinsics
  (optical frame) -> TF to map and base_link -> publish.

Publishes
  /detected_object        geometry_msgs/PoseStamped  (map frame)
  /detected_object_odom   geometry_msgs/PoseStamped  (odom frame: drift-free short term)
  /detected_object_base   geometry_msgs/PoseStamped  (base_link frame, for the arm)
  /detector/debug_image   sensor_msgs/Image           (bounding box overlay)
The orientation is a yaw estimate of the box faces (mod 90 deg) from the blob's
minimum-area rectangle; it is only meaningful in a near top-down view (grasp pose).
Colour detection is the first version; a learned detector (YOLO) can replace
detect() later without changing the outputs.
"""
import math

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs


class RedObjectDetector(Node):
    def __init__(self):
        super().__init__('red_object_detector')
        self.declare_parameter('min_area_px', 40)
        self.declare_parameter('max_range_m', 3.0)
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.info = None
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        # keep only the newest frames: under load a deeper queue made the detector work on
        # images up to seconds old (taken while the arm or base was still moving)
        rgb = message_filters.Subscriber(self, Image, '/camera/image', qos_profile=1)
        depth = message_filters.Subscriber(self, Image, '/camera/depth_image', qos_profile=1)
        self.sync = message_filters.ApproximateTimeSynchronizer([rgb, depth], 2, 0.1)
        self.sync.registerCallback(self.on_frames)
        self.pub_map = self.create_publisher(PoseStamped, '/detected_object', 10)
        self.pub_odom = self.create_publisher(PoseStamped, '/detected_object_odom', 10)
        self.pub_base = self.create_publisher(PoseStamped, '/detected_object_base', 10)
        self.pub_dbg = self.create_publisher(Image, '/detector/debug_image', 2)
        self.get_logger().info('red_object_detector ready')

    def on_info(self, msg):
        self.info = msg

    @staticmethod
    def detect(bgr, min_area):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        # Saturated red only: hue within ~10 deg of 0 and S >= 150. Looser bands matched
        # brown floors and the terracotta plant pot in offline tests.
        m1 = cv2.inRange(hsv, (0, 150, 60), (5, 255, 255))
        m2 = cv2.inRange(hsv, (175, 150, 60), (180, 255, 255))
        mask = cv2.morphologyEx(m1 | m2, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None, mask
        c = max(contours, key=cv2.contourArea)
        if cv2.contourArea(c) < min_area:
            return None, mask
        _, _, w, h = cv2.boundingRect(c)
        if not 0.33 < w / float(h) < 3.0:      # a box face is roughly square
            return None, mask
        blob = np.zeros_like(mask)
        cv2.drawContours(blob, [c], -1, 255, -1)
        return (c, blob), mask

    def on_frames(self, rgb_msg, depth_msg):
        if self.info is None:
            return
        bgr = self.bridge.imgmsg_to_cv2(rgb_msg, 'bgr8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough').astype(np.float32)
        found, _ = self.detect(bgr, self.get_parameter('min_area_px').value)
        dbg = bgr.copy()
        if found is not None:
            c, blob = found
            vals = depth[(blob > 0) & np.isfinite(depth) & (depth > 0.05)]
            x, y, w, h = cv2.boundingRect(c)
            if vals.size and np.median(vals) < self.get_parameter('max_range_m').value:
                z = float(np.median(vals))
                mom = cv2.moments(c)
                u, v = mom['m10'] / mom['m00'], mom['m01'] / mom['m00']
                k = self.info.k

                def ray(uu, vv):
                    q = PointStamped()
                    q.header = rgb_msg.header
                    q.point.x = float((uu - k[2]) * z / k[0])   # boxPoints gives float32
                    q.point.y = float((vv - k[5]) * z / k[4])
                    q.point.z = float(z)
                    return q
                # two adjacent corners of the min-area rectangle give the face direction
                corners = cv2.boxPoints(cv2.minAreaRect(c))
                edge = (ray(*corners[0]), ray(*corners[1]))
                # the visible face is ~half a box nearer than the centre; the arm layer
                # uses the object size to correct for this
                self.publish_point(ray(u, v), edge)
                cv2.rectangle(dbg, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.putText(dbg, f'red box {z:.2f} m', (x, max(12, y - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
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
    n = RedObjectDetector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
