#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32


class CounterPublisher(Node):

    def __init__(self):
        super().__init__('counter_publisher')

        self.pub = self.create_publisher(
            Int32,
            'counter',
            10
        )

        self.timer = self.create_timer(
            0.5,
            self.tick
        )

        self.count = 0

    def tick(self):
        msg = Int32()

        msg.data = self.count

        self.pub.publish(msg)

        self.get_logger().info(
            f'Publishing: {msg.data}'
        )

        self.count += 1


def main(args=None):

    rclpy.init(args=args)

    node = CounterPublisher()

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
