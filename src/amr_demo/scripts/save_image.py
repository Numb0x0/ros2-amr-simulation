#!/usr/bin/env python3
"""Save one image from a ROS topic to a file:  save_image.py <topic> <out.png>"""
import sys
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

rclpy.init()
node, bridge, got = Node('save_image'), CvBridge(), []
node.create_subscription(Image, sys.argv[1], got.append, 1)
t0 = time.time()
while not got and time.time() - t0 < 15:
    rclpy.spin_once(node, timeout_sec=0.2)
if got:
    cv2.imwrite(sys.argv[2], bridge.imgmsg_to_cv2(got[0], 'bgr8'))
    print('saved', sys.argv[2])
else:
    print('no image on', sys.argv[1])
rclpy.shutdown()
