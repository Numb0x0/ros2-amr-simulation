#!/usr/bin/env python3
"""Give AMCL the robot's start pose (what "2D Pose Estimate" in RViz does).
Usage: set_initial_pose.py x y yaw"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


def main():
    x, y, yaw = (float(v) for v in sys.argv[1:4])
    rclpy.init()
    n = Node('set_initial_pose')
    pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    t0 = time.monotonic()
    while pub.get_subscription_count() == 0 and time.monotonic() - t0 < 30:
        rclpy.spin_once(n, timeout_sec=0.2)
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.pose.pose.position.x, m.pose.pose.position.y = x, y
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    m.pose.covariance[0] = m.pose.covariance[7] = 0.04
    m.pose.covariance[35] = 0.02
    for _ in range(3):
        pub.publish(m)
        rclpy.spin_once(n, timeout_sec=0.3)
        time.sleep(0.5)
    print(f'initial pose ({x}, {y}, {yaw}) sent to {pub.get_subscription_count()} subscriber(s)')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
