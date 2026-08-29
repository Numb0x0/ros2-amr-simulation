#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class FakeLidar(Node):

    def __init__(self):
        super().__init__('fake_lidar')

        self.pub = self.create_publisher(
            LaserScan,
            'scan',
            10
        )

        self.num_readings = 360
        self.scan_period = 0.1

        self.timer = self.create_timer(
            self.scan_period,
            self.publish_scan
        )

    def publish_scan(self):

        msg = LaserScan()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser_frame'

        msg.angle_min = -math.pi
        msg.angle_max = math.pi

        msg.angle_increment = (
            2.0 * math.pi
        ) / self.num_readings

        msg.time_increment = 0.0
        msg.scan_time = self.scan_period

        msg.range_min = 0.1
        msg.range_max = 10.0

        # Default: everything is 3 meters away
        msg.ranges = [3.0] * self.num_readings

        # Fake obstacle:
        # readings 150 to 210 are only 1 meter away
        for i in range(150, 211):
            msg.ranges[i] = 1.0

        msg.intensities = []

        self.pub.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = FakeLidar()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()


