#!/usr/bin/env python3
"""Passes the simulated time on in steps of `step_s` instead of every physics step.

Gazebo publishes /clock at each 1 ms physics step. Every node with use_sim_time wakes up
for every message, about 25 nodes in this system, and an idle Python node spends most of a
CPU core on it. 5 ms steps are enough: the fastest loop on the ROS side runs at 100 Hz, and
the arm controllers take their time directly from Gazebo.

    /clock_raw (bridge) -> this node -> /clock
"""
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


class ClockThrottle(Node):
    def __init__(self):
        super().__init__('clock_throttle')
        self.step = int(self.declare_parameter('step_s', 0.005).value * 1e9)
        self.last = None
        self.pub = self.create_publisher(Clock, '/clock', 10)
        self.create_subscription(Clock, '/clock_raw', self.on_clock, QoSProfile(
            depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_clock(self, m):
        t = m.clock.sec * 1_000_000_000 + m.clock.nanosec
        if self.last is None or t < self.last or t - self.last >= self.step:   # t < last: reset
            self.last = t
            self.pub.publish(m)


def main():
    rclpy.init()
    ex = SingleThreadedExecutor()
    ex.add_node(ClockThrottle())
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
