#!/usr/bin/env python3
"""Reactive lidar obstacle avoidance for the AMR."""
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class ObstacleAvoidance(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance')

        self.declare_parameter('stop_distance', 0.8)
        self.declare_parameter('forward_speed', 0.25)
        self.declare_parameter('turn_speed', 0.7)

        self.stop_d = self.get_parameter('stop_distance').value
        self.fwd    = self.get_parameter('forward_speed').value
        self.turn   = self.get_parameter('turn_speed').value

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.get_logger().info('Obstacle avoidance running')

    @staticmethod
    def sector_min(scan, a_lo, a_hi):
        best = float('inf')
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r):
                continue
            if r < scan.range_min or r > scan.range_max:
                continue
            a = scan.angle_min + i * scan.angle_increment
            if a_lo <= a <= a_hi and r < best:
                best = r
        return best

    def on_scan(self, scan):
        front = self.sector_min(scan, -0.35, 0.35)
        left  = self.sector_min(scan,  0.35, 1.57)
        right = self.sector_min(scan, -1.57, -0.35)

        cmd = Twist()
        if front > self.stop_d:
            cmd.linear.x = self.fwd
            cmd.angular.z = 0.0
            state = 'FORWARD'
        else:
            cmd.linear.x = 0.0
            cmd.angular.z = self.turn if left > right else -self.turn
            state = 'TURN LEFT' if left > right else 'TURN RIGHT'

        self.pub.publish(cmd)
        self.get_logger().info(
            f'{state}  front={front:.2f} left={left:.2f} right={right:.2f}',
            throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
