import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import curses


class KeyboardTeleop(Node):

    def __init__(self):
        super().__init__('keyboard_teleop')

        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.speed = 0.3
        self.turn_speed = 0.8

    def run(self, stdscr):

        stdscr.clear()
        stdscr.keypad(True)
        stdscr.nodelay(True)

        stdscr.addstr("Keyboard Teleop\n")
        stdscr.addstr("----------------\n")
        stdscr.addstr("UP    = Forward\n")
        stdscr.addstr("DOWN  = Backward\n")
        stdscr.addstr("LEFT  = Turn Left\n")
        stdscr.addstr("RIGHT = Turn Right\n")
        stdscr.addstr("X     = Stop\n")
        stdscr.addstr("Q     = Quit\n")
        stdscr.addstr("----------------\n")
        stdscr.refresh()

        while rclpy.ok():

            key = stdscr.getch()

            msg = Twist()

            if key == curses.KEY_UP:
                msg.linear.x = self.speed

            elif key == curses.KEY_DOWN:
                msg.linear.x = -self.speed

            elif key == curses.KEY_LEFT:
                msg.angular.z = self.turn_speed

            elif key == curses.KEY_RIGHT:
                msg.angular.z = -self.turn_speed

            elif key in (ord('x'), ord('X')):
                msg.linear.x = 0.0
                msg.angular.z = 0.0

            elif key in (ord('q'), ord('Q')):
                break

            else:
                continue

            self.publisher.publish(msg)

            stdscr.addstr(
                9, 0,
                f"linear.x = {msg.linear.x:.2f}, "
                f"angular.z = {msg.angular.z:.2f}        "
            )
            stdscr.refresh()

        # Stop robot when quitting
        stop = Twist()
        self.publisher.publish(stop)


def main(args=None):

    rclpy.init(args=args)

    node = KeyboardTeleop()

    try:
        curses.wrapper(node.run)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
