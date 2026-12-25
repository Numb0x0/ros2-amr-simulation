#!/usr/bin/env python3
"""Terminal command interface: talk to the robot in plain English.

    ros2 run amr_demo robot_cli                 interactive prompt
    ros2 run amr_demo robot_cli "go to room c"  one command, then exit

Everything goes through the same public interfaces a chat or voice app would use
(docs/interfaces.md): the /execute_task action (text in, state feedback out), /estop,
/robot_state, /safety/alerts, /hri/events. This file contains no robot logic.

While a mission is running you can still type: "stop", "resume", "where are you" and
"show me what your camera sees" are answered immediately; any other command is queued and
runs when the current mission ends. Several commands on one line: separate with ";" or
" then ". Local commands: help, queue, clear, quit.
"""
import json
import os
import queue
import re
import subprocess
import sys
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from amr_demo.task_parser import ParseError, parse
from amr_demo.workspace import workspace_root
from amr_interfaces.action import ExecuteTask

QUICK = ('stop', 'resume', 'status', 'coverage', 'greet', 'camera')   # answered while a mission runs
HELP = """Examples
  go to Room A
  find the red object in Room C            (or without a room: searches the building)
  explore Room A                           (look at all floor; also: explore all rooms)
  sort the waste in Room F                 (find, name, pick up and sort; also: clean Room C)
  what waste is in Room F?                 (only find and name it)
  what is left to cover?
  pick up the green object from Room B and deliver it to Room E
  go to Room D and inspect for animals
  tell me your current location
  show me what your camera sees
  stop the robot            (emergency stop; "resume" releases it)
  return to the home position
Local: help | queue | clear (empty the queue) | quit"""


class RobotCli(Node):
    def __init__(self):
        super().__init__('robot_cli')
        self.client = ActionClient(self, ExecuteTask, 'execute_task')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.estop_pub = self.create_publisher(Bool, '/estop', latched)
        self.create_subscription(String, '/safety/alerts', self.on_alert, 10)
        self.create_subscription(String, '/hri/events', self.on_hri, 10)
        self.create_subscription(String, '/robot_state', self.on_state, latched)
        self.create_subscription(Image, '/detector/debug_image', self.on_image, 1)
        self.state = {}
        self.image = None
        with open(os.path.join(get_package_share_directory('amr_demo'), 'config',
                               'rooms.yaml')) as fh:
            self.sem = yaml.safe_load(fh)       # only to classify commands (same parser)
        self.pending = queue.Queue()
        self.quick_threads = []
        self.busy = threading.Event()

    # ---------------------------------------------------------------- callbacks
    def say(self, text):
        print(f'\r{text}\nrobot> ' if self.interactive else text, end='' if self.interactive
              else '\n', flush=True)

    def on_alert(self, msg):
        try:
            self.say(f'\033[1;31m[ALERT] {json.loads(msg.data).get("text", msg.data)}\033[0m')
        except ValueError:
            self.say(f'[ALERT] {msg.data}')

    def on_hri(self, msg):
        try:
            d = json.loads(msg.data)
            self.say(f'[HRI] {d.get("say") or d}')
        except ValueError:
            self.say(f'[HRI] {msg.data}')

    def on_state(self, msg):
        try:
            self.state = json.loads(msg.data)
        except ValueError:
            pass

    def on_image(self, msg):
        self.image = msg

    # ---------------------------------------------------------------- commands
    def send(self, text, wait=True):
        """Send one command to the executive; prints feedback; returns success."""
        if not self.client.wait_for_server(timeout_sec=20.0):
            self.say('  the mission executive (/execute_task) is not running')
            return False
        done = threading.Event()
        result = {}

        def on_result(fut):
            r = fut.result().result
            result['ok'] = r.success
            self.say(f'  {"OK" if r.success else "FAILED"}: {r.message}')
            done.set()

        def on_goal(fut):
            h = fut.result()
            if not h.accepted:
                self.say('  rejected: the robot is busy with another mission')
                result['ok'] = False
                done.set()
                return
            h.get_result_async().add_done_callback(on_result)

        self.client.send_goal_async(
            ExecuteTask.Goal(command=text),
            feedback_callback=lambda fb: self.say(
                f'  [{fb.feedback.state}] {fb.feedback.detail}')
        ).add_done_callback(on_goal)
        gone = 0
        while wait and not done.wait(2.0):
            gone = 0 if self.client.server_is_ready() else gone + 1
            if gone == 5:                    # its process has ended; nobody will answer any more
                self.say('  FAILED: the mission node has stopped working. Restart the robot software')
                return False
        return result.get('ok', False)

    def snapshot(self):
        t0 = time.monotonic()
        while self.image is None and time.monotonic() - t0 < 8.0:
            time.sleep(0.2)                  # a freshly started CLI needs discovery time
        if self.image is None:
            self.say('  no camera image received yet (/detector/debug_image)')
            return
        import cv2
        from cv_bridge import CvBridge
        folder = os.path.join(workspace_root(), 'camera_snapshots')
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, time.strftime('camera_%Y%m%d_%H%M%S.png'))
        cv2.imwrite(path, CvBridge().imgmsg_to_cv2(self.image, 'bgr8'))
        self.say(f'  snapshot of the wrist camera (with detections) saved: {path}')
        if os.environ.get('DISPLAY') and self.interactive:
            subprocess.Popen(['ros2', 'run', 'rqt_image_view', 'rqt_image_view',
                              '/detector/debug_image'], stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
            self.say('  live view opened (rqt_image_view on /detector/debug_image)')

    def handle_line(self, line):
        line = line.strip()
        if not line:
            return True
        low = line.lower()
        if low in ('quit', 'exit', 'q'):
            return False
        if low == 'help':
            self.say(HELP)
        elif low == 'queue':
            self.say(f'  {self.pending.qsize()} command(s) waiting; robot state: '
                     f'{self.state.get("state")} in {self.state.get("location")}')
        elif low == 'clear':
            while not self.pending.empty():
                self.pending.get_nowait()
            self.say('  queue cleared')
        else:
            for part in re.split(r'\s*;\s*|\s+then\s+|\s+and then\s+', line):
                if not part:
                    continue
                try:
                    intent = parse(part, self.sem)['intent']
                except ParseError:
                    intent = None                # the executive will explain the problem
                if intent in QUICK:
                    if intent == 'stop':
                        self.estop_pub.publish(Bool(data=True))     # direct, highest priority
                        while not self.pending.empty():
                            self.pending.get_nowait()
                    elif intent == 'resume':
                        self.estop_pub.publish(Bool(data=False))
                    t = threading.Thread(target=self.send, args=(part,), daemon=True)
                    t.start()
                    self.quick_threads.append(t)
                    if intent == 'camera':
                        self.snapshot()
                else:
                    self.pending.put(part)
                    if self.busy.is_set():
                        self.say(f'  queued ({self.pending.qsize()} waiting): {part}')
        return True

    def worker(self):
        while rclpy.ok():
            try:
                cmd = self.pending.get(timeout=0.2)
            except queue.Empty:
                continue
            self.busy.set()
            self.say(f'> {cmd}')
            self.send(cmd)
            self.busy.clear()


def main():
    rclpy.init()
    node = RobotCli()
    args = remove_ros_args(sys.argv)[1:]
    node.interactive = not args
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    threading.Thread(target=node.worker, daemon=True).start()
    try:
        if args:
            node.handle_line(' '.join(args))
            time.sleep(0.5)
            while node.busy.is_set() or not node.pending.empty():
                time.sleep(0.2)
            for t in node.quick_threads:
                t.join(timeout=20.0)
            time.sleep(0.5)
        else:
            print('AMR command interface. Type a command in plain English, "help" for '
                  'examples, "quit" to leave.')
            while True:
                try:
                    line = input('robot> ')
                except EOFError:
                    break
                if not node.handle_line(line):
                    break
    except KeyboardInterrupt:
        pass
    sys.stdout.flush()
    os._exit(0)      # skip rclpy teardown: it can crash while executor threads are alive


if __name__ == '__main__':
    main()
