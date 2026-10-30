#!/usr/bin/env python3
"""Mission executive: natural-language command -> navigation + manipulation sequence.

Interfaces
  action  /execute_task  (amr_interfaces/ExecuteTask)   primary entry point
  topic   /task_command  (std_msgs/String)              convenience entry (CLI, voice)
  topic   /task_status   (std_msgs/String)              human-readable state stream
  topic   /room_labels   (visualization_msgs/MarkerArray, latched)  RViz room names
  uses    /navigate_to_pose (Nav2), /manipulation/pick, /manipulation/place

State machine for pick_and_place:
  PARSING -> NAV_TO_SOURCE -> LOCATE -> PICK -> NAV_TO_DESTINATION -> PLACE -> DONE
Any failure stops the sequence and reports where and why (no silent success).
"""
import json
import math
import os
import threading
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Vector3
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from amr_demo.task_parser import ParseError, parse

try:
    from amr_interfaces.action import ExecuteTask
    from amr_interfaces.srv import PickObject, PlaceObject
except ImportError:  # interfaces not built yet
    ExecuteTask = PickObject = PlaceObject = None


def yaw_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class MissionExecutive(Node):
    def __init__(self):
        super().__init__('mission_executive')
        default_rooms = os.path.join(get_package_share_directory('amr_demo'), 'config',
                                     'rooms.yaml')
        self.declare_parameter('rooms_file', default_rooms)
        self.declare_parameter('nav_timeout_s', 240.0)
        self.declare_parameter('arrive_tolerance_m', 0.30)
        with open(self.get_parameter('rooms_file').value) as fh:
            self.sem = yaml.safe_load(fh)
        self.cb = ReentrantCallbackGroup()
        self.busy = threading.Lock()

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb)
        self.pick_cli = self.create_client(PickObject, '/manipulation/pick',
                                           callback_group=self.cb) if PickObject else None
        self.place_cli = self.create_client(PlaceObject, '/manipulation/place',
                                            callback_group=self.cb) if PlaceObject else None
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)

        self.last_det = None
        self.create_subscription(PoseStamped, '/detected_object', self.on_detection, 10,
                                 callback_group=self.cb)
        self.status_pub = self.create_publisher(String, '/task_status', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, '/room_labels', latched)
        self.create_subscription(String, '/task_command', self.on_text, 10,
                                 callback_group=self.cb)
        if ExecuteTask:
            self.server = ActionServer(self, ExecuteTask, 'execute_task', self.execute_cb,
                                       goal_callback=self.goal_cb,
                                       cancel_callback=lambda _: CancelResponse.ACCEPT,
                                       callback_group=self.cb)
        self.publish_room_labels()
        self.get_logger().info('Mission executive ready: /execute_task, /task_command')

    # ------------------------------------------------------------------ entry points
    def goal_cb(self, _goal):
        return GoalResponse.REJECT if self.busy.locked() else GoalResponse.ACCEPT

    def execute_cb(self, gh):
        def fb(state, detail):
            m = ExecuteTask.Feedback()
            m.state, m.detail = state, detail
            gh.publish_feedback(m)
        with self.busy:
            ok, msg, task = self.run(gh.request.command, fb)
        res = ExecuteTask.Result()
        res.success, res.message, res.task_json = ok, msg, json.dumps(task or {})
        gh.succeed() if ok else gh.abort()
        return res

    def on_text(self, msg):
        if self.busy.locked():
            self.status('REJECTED', 'busy with another task')
            return
        threading.Thread(target=self._run_locked, args=(msg.data,), daemon=True).start()

    def _run_locked(self, text):
        with self.busy:
            self.run(text, lambda s, d: None)

    # ------------------------------------------------------------------ core
    def status(self, state, detail):
        self.get_logger().info(f'[{state}] {detail}')
        self.status_pub.publish(String(data=f'{state}: {detail}'))

    def run(self, text, fb):
        def step(state, detail):
            self.status(state, detail)
            fb(state, detail)

        step('PARSING', text)
        try:
            task = parse(text, self.sem)
        except ParseError as e:
            step('FAILED', f'could not parse command: {e}')
            return False, str(e), None
        step('PARSED', json.dumps({k: v for k, v in task.items() if k != 'text'}))

        if task['intent'] == 'navigate':
            r = task['destination_room']
            x, y, yaw = self.sem['rooms'][r]['nav_goal']
            step('NAVIGATING', f'to Room {r}')
            ok, why = self.navigate(x, y, yaw)
            step('DONE' if ok else 'FAILED', f'Room {r}: {why}')
            return ok, why, task

        obj = self.sem['objects'][task['object']]
        surf = self.sem['surfaces'][task['surface']]

        step('NAV_TO_SOURCE', f'Room {task["source_room"]} approach pose for {task["object"]}')
        ok, why = self.navigate(*obj['approach_pose'])
        if not ok:
            step('FAILED', f'navigation to source failed: {why}')
            return False, why, task

        step('LOCATE', f'{task["object"]}: looking with the camera')
        ox, oy, oz = obj['initial_pose']
        det = self.wait_detection(8.0)
        if det is not None:
            fx, fy, fz = det.pose.position.x, det.pose.position.y, det.pose.position.z
            # the camera sees the near face; shift half a box along the viewing direction
            pose = self.robot_pose()
            half = obj['size'][0] / 2.0
            if pose is not None:
                fx, fy = fx + half * math.cos(pose[2]), fy + half * math.sin(pose[2])
            off = math.dist((fx, fy, fz), (ox, oy, oz))
            step('LOCATED', f'camera: ({fx:.3f}, {fy:.3f}, {fz:.3f}) in map, '
                            f'{off:.3f} m from the semantic-map pose')
            ox, oy, oz = fx, fy, fz
        else:
            step('LOCATE_FALLBACK', 'no camera detection within 8 s; '
                                    'using the semantic-map pose')

        step('PICK', task['object'])
        ok, why = self.call_pick(task['object'], ox, oy, oz, obj['size'])
        if not ok:
            step('FAILED', f'pick failed: {why}')
            return False, why, task

        step('NAV_TO_DESTINATION', f'Room {task["destination_room"]} {task["surface"]}')
        ok, why = self.navigate(*surf['approach_pose'])
        if not ok:
            step('FAILED', f'navigation to destination failed: {why}')
            return False, why, task

        step('PLACE', f'{task["object"]} on {task["surface"]}')
        px, py, pz = surf['place_point']
        ok, why = self.call_place(task['object'], px, py, pz)
        if not ok:
            step('FAILED', f'place failed: {why}')
            return False, why, task

        step('DONE', f'{task["object"]} placed on {task["surface"]} in Room '
                     f'{task["destination_room"]}')
        return True, 'task complete', task

    # ------------------------------------------------------------------ navigation
    def robot_pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except Exception:  # noqa: BLE001 - any TF failure means "unknown"
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def navigate(self, x, y, yaw):
        if not self.nav.wait_for_server(timeout_sec=10.0):
            return False, 'Nav2 navigate_to_pose server not available'
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = yaw_quat(float(yaw))
        fut = self.nav.send_goal_async(g)
        if not self.wait(fut, 15.0) or not fut.result().accepted:
            return False, 'goal rejected by Nav2'
        rfut = fut.result().get_result_async()
        if not self.wait(rfut, self.get_parameter('nav_timeout_s').value):
            fut.result().cancel_goal_async()
            return False, 'navigation timed out'
        status = rfut.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            return False, f'Nav2 returned status {status}'
        p = self.robot_pose()
        if p is None:
            return False, 'no map->base_link transform after navigation'
        err = math.hypot(p[0] - x, p[1] - y)
        if err > self.get_parameter('arrive_tolerance_m').value:
            return False, f'arrived {err:.2f} m from target (localisation estimate)'
        return True, f'arrived, estimated error {err:.2f} m'

    def on_detection(self, msg):
        self.last_det = (time.monotonic(), msg)

    def wait_detection(self, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.last_det is not None and self.last_det[0] > t0:
                return self.last_det[1]
            time.sleep(0.1)
        return None

    @staticmethod
    def wait(fut, timeout):
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                return False
            time.sleep(0.05)
        return True

    # ------------------------------------------------------------------ manipulation
    def call_pick(self, oid, x, y, z, size):
        if self.pick_cli is None or not self.pick_cli.wait_for_service(timeout_sec=5.0):
            return False, 'manipulation server (/manipulation/pick) not running'
        req = PickObject.Request()
        req.object_id = oid
        req.object_pose = self.pose_stamped(x, y, z)
        req.object_size = Vector3(x=float(size[0]), y=float(size[1]), z=float(size[2]))
        fut = self.pick_cli.call_async(req)
        if not self.wait(fut, 180.0):
            return False, 'pick timed out'
        return fut.result().success, fut.result().message

    def call_place(self, oid, x, y, z):
        if self.place_cli is None or not self.place_cli.wait_for_service(timeout_sec=5.0):
            return False, 'manipulation server (/manipulation/place) not running'
        req = PlaceObject.Request()
        req.object_id = oid
        req.place_pose = self.pose_stamped(x, y, z)
        fut = self.place_cli.call_async(req)
        if not self.wait(fut, 180.0):
            return False, 'place timed out'
        return fut.result().success, fut.result().message

    def pose_stamped(self, x, y, z):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y, p.pose.position.z = float(x), float(y), float(z)
        p.pose.orientation.w = 1.0
        return p

    # ------------------------------------------------------------------ visualisation
    def publish_room_labels(self):
        arr = MarkerArray()
        for i, (r, info) in enumerate(self.sem['rooms'].items()):
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id, m.type, m.action = 'rooms', i, Marker.TEXT_VIEW_FACING, Marker.ADD
            m.pose.position.x, m.pose.position.y = map(float, info['centre'])
            m.pose.position.z = 1.2
            m.pose.orientation.w = 1.0
            m.scale.z = 0.6
            m.color.r = m.color.g = m.color.b = m.color.a = 1.0
            m.text = info['label']
            arr.markers.append(m)
        self.marker_pub.publish(arr)


def main():
    rclpy.init()
    node = MissionExecutive()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
