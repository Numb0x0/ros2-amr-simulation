#!/usr/bin/env python3
"""Bridge between the desktop-webcam HRI program (hri/hri_webcam.py on macOS) and ROS 2.

The webcam program is a TCP server on the Mac; this node connects to it from inside the
container (host.docker.internal:8765), receives JSON events (gestures, face presence,
recognised user) and turns them into robot actions. Replies ("say") go back over the same
connection and to /hri/events.

Gesture -> action mapping (parameters, so it is configurable without code changes):
  fist       -> estop     /estop True at once. Always handled first; nothing else is
                          processed in the same instant. Released only by "resume".
  open_palm  -> pause     same stop path (hold); released by "resume"
  victory    -> ack       acknowledge only
  wave       -> greet
  circle_cw / circle_ccw -> rotate in place at `rotate_speed` for `rotate_time`, only when
                          the robot is idle and no stop is active
Events with confidence below `min_confidence` are ignored. Motion gestures are refused
while a mission is running or a stop is active.

Topics: /hri/events (std_msgs/String JSON {event, say}), /estop, /cmd_vel, /robot_state.
"""
import json
import socket
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String


class HriBridge(Node):
    def __init__(self):
        super().__init__('hri_bridge')
        d = self.declare_parameter
        d('host', 'host.docker.internal')
        d('port', 8765)
        d('min_confidence', 0.7)
        d('rotate_speed', 0.4)          # rad/s, safe in-place rotation
        d('rotate_time', 3.0)           # s
        for g, act in (('fist', 'estop'), ('open_palm', 'pause'), ('victory', 'ack'),
                       ('wave', 'greet'), ('circle_cw', 'rotate_cw'),
                       ('circle_ccw', 'rotate_ccw')):
            d(f'gesture.{g}', act)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.estop_pub = self.create_publisher(Bool, '/estop', latched)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.event_pub = self.create_publisher(String, '/hri/events', 10)
        self.state = {}
        self.create_subscription(String, '/robot_state', self.on_state, latched)
        self.estop = False
        self.create_subscription(Bool, '/estop', self.on_estop, latched)
        self.sock = None
        self.rotating = False
        threading.Thread(target=self.reader, daemon=True).start()
        self.get_logger().info('hri_bridge ready (waiting for hri_webcam.py on '
                               f'{self.get_parameter("host").value}:{self.get_parameter("port").value})')

    def on_state(self, msg):
        try:
            self.state = json.loads(msg.data)
        except ValueError:
            pass

    def on_estop(self, msg):
        self.estop = bool(msg.data)

    def say(self, event, text):
        self.get_logger().info(f'{event}: {text}')
        self.event_pub.publish(String(data=json.dumps({'event': event, 'say': text})))
        s = self.sock
        if s is not None:
            try:
                s.sendall((json.dumps({'say': text}) + '\n').encode())
            except OSError:
                pass

    def reader(self):
        while rclpy.ok():
            try:
                s = socket.create_connection((self.get_parameter('host').value,
                                              self.get_parameter('port').value), timeout=3.0)
            except OSError:
                time.sleep(2.0)
                continue
            s.settimeout(None)
            self.sock = s
            self.get_logger().info('connected to the webcam HRI program')
            buf = b''
            try:
                while rclpy.ok():
                    data = s.recv(4096)
                    if not data:
                        break
                    buf += data
                    while b'\n' in buf:
                        line, buf = buf.split(b'\n', 1)
                        try:
                            self.on_event(json.loads(line))
                        except ValueError:
                            pass
            except OSError:
                pass
            self.sock = None
            self.get_logger().warn('webcam HRI program disconnected')
            time.sleep(1.0)

    def on_event(self, ev):
        if ev.get('type') == 'face':
            if ev.get('event') == 'recognized':
                self.say('user_recognized', f'Hello {ev.get("name")}! I am online and ready '
                                            'for your commands.')
            elif ev.get('event') == 'present':
                self.say('user_present', 'I can see you.')
            elif ev.get('event') == 'absent':
                self.say('user_absent', 'User left the camera view.')
            return
        if ev.get('type') != 'gesture':
            return
        name = ev.get('name', '')
        act = self.get_parameter(f'gesture.{name}').value if \
            self.has_parameter(f'gesture.{name}') else None
        # the emergency stop is evaluated before anything else, including the confidence gate
        if act == 'estop':
            self.estop_pub.publish(Bool(data=True))
            self.rotating = False
            self.say('estop', 'Emergency stop activated.')
            return
        if ev.get('confidence', 1.0) < self.get_parameter('min_confidence').value or act is None:
            return
        if act == 'pause':
            self.estop_pub.publish(Bool(data=True))
            self.rotating = False
            self.say('pause', 'Holding position. Type "resume" to continue.')
        elif act == 'ack':
            self.say('ack', 'Victory gesture recognized!')
        elif act == 'greet':
            self.say('greet', 'Hello! I am online and ready for your commands.')
        elif act in ('rotate_cw', 'rotate_ccw'):
            if self.estop:
                self.say('refused', 'Stop is active: not rotating.')
            elif self.state.get('busy'):
                self.say('refused', 'A mission is running: not rotating.')
            elif not self.rotating:
                threading.Thread(target=self.rotate, args=(-1.0 if act == 'rotate_cw' else 1.0,),
                                 daemon=True).start()

    def rotate(self, sign):
        self.rotating = True
        self.say('rotate', 'Circle gesture recognized: rotating slowly.')
        t0 = time.monotonic()
        c = Twist()
        c.angular.z = sign * self.get_parameter('rotate_speed').value
        while self.rotating and not self.estop and \
                time.monotonic() - t0 < self.get_parameter('rotate_time').value:
            self.cmd_pub.publish(c)
            time.sleep(0.05)
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            time.sleep(0.05)
        self.rotating = False


def main():
    rclpy.init()
    n = HriBridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
