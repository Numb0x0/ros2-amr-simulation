#!/usr/bin/env python3
"""Mission executive: natural-language command -> navigation + perception + manipulation.

Interfaces
  action  /execute_task  (amr_interfaces/ExecuteTask)   primary entry point
  topic   /task_command  (std_msgs/String)              convenience entry (CLI, voice)
  topic   /task_status   (std_msgs/String)              human-readable state stream
  topic   /room_labels   (visualization_msgs/MarkerArray, latched)  RViz room names
  uses    /navigate_to_pose (Nav2), /manipulation/{pick,place,arm_pose},
          /detected_object_odom (wrist camera), /scan (table edge), /odom + /cmd_vel
          (short holonomic moves Nav2 is not precise enough for)

Other interfaces added for the intelligent-robot upgrade
  topic   /estop                  (std_msgs/Bool, latched)   True = emergency stop: cancel
                                  navigation, zero velocity, abort the mission. Has priority
                                  over everything; cleared with False ("resume").
  topic   /robot_state            (std_msgs/String JSON, latched, 1 Hz) room, pose, state,
                                  held object, e-stop flag: for the CLI and a future app
  topic   /perception/target_colour (std_msgs/String, latched) colour the detector reports
  topic   /safety/alerts          (std_msgs/String JSON) hazard alerts raised by a mission
  topics  /coverage/floor, /coverage/status  floor seen and left (see floor_watch.py)
  topics  /waste/report, /waste/markers  result of a sorting mission (see waste_sorting.py)

Intents (see task_parser.py): pick_and_place, find, explore, sort, inspect, navigate, home,
status, coverage, camera, stop, resume, greet. The QUICK ones are answered at once, even
while a mission is running.

Searching (find, pick_and_place, explore, inspect): the robot keeps a map of the floor its
camera has seen, and always moves to the view that shows the most new floor per second
(floor_coverage.py). It keeps looking while it drives. A search ends when the object is
found, or when no reachable view would show new floor; then it reports what it missed.

pick_and_place:
  PARSING -> NAV_TO_SOURCE -> SEARCH (floor coverage; without a source room: room by room)
  -> APPROACH_OBJECT (face it, close in, translate so it sits 0.345 m ahead)
  -> PICK (camera-refined top-down grasp) -> NAV_TO_DESTINATION
  -> APPROACH_SURFACE (lidar fit of the table edge: align, centre, close in)
  -> PLACE -> VERIFY (back off, camera sees the box on the table) -> DONE
If the destination room has no table the object is put on the floor drop zone in
front of the room's entry pose and the camera confirms it is there.
The object's true pose is never used: the room comes from the command (or is searched
for), the position from the camera; detections outside the searched rooms are ignored.
Furniture (the table) comes from the building plan, like the map.
Any failure stops the sequence and reports where and why (no silent success).
"""
import json
import math
import os
import re
import statistics
import threading
import time

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist, Vector3
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped for Buffer.transform)
from visualization_msgs.msg import Marker, MarkerArray

from amr_demo.floor_coverage import Motion
from amr_demo.floor_watch import FloorWatch
from amr_demo.task_parser import ParseError, parse
from amr_demo.timing import Deadline, Standstill
from amr_demo.waste_sorting import WasteSorter

try:
    from amr_interfaces.action import ExecuteTask
    from amr_interfaces.srv import PickObject, PlaceObject, SetArmPose
except ImportError:  # interfaces not built yet
    ExecuteTask = PickObject = PlaceObject = SetArmPose = None

GRASP_STANDOFF = 0.345    # base_footprint -> object centre for a grasp (J1 + 0.22 m)
LOOK_RANGE = (0.70, 1.0)  # object distance band where the look-pose camera sees it well
DROP_AHEAD = 0.325        # floor drop: base_footprint -> object centre (J1 + 0.20 m)
QUICK = ('stop', 'resume', 'status', 'coverage', 'greet', 'camera')   # answered even while busy
EDGE_STOP = 0.265         # base_footprint -> table edge when placing (chassis front 0.235);
                          # +0.06 inset puts the box at J1 + 0.20 m, inside the top-down reach


class EStop(Exception):
    """Raised inside a mission when the emergency stop is active."""


class HazardStop(EStop):
    """Raised inside a mission when a hazard (animal) is closer than the safe distance."""


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def animal_close(frames, now, safe, window=1.5, small=0.20):
    """The animal that must stop the robot, or None. frames: (_, detections, image time).

    One picture is enough if the network is sure (60 %); otherwise two pictures within
    `window` seconds have to agree. Among 360 pictures of waste one contained a "bird" (37 %):
    rare, but a mission has thousands of pictures, and a single false alarm ended one.
    Things smaller than `small` metres do not stop the robot; waste_sorting.py leaves them
    alone if the animal detector sees something in them."""
    hits = []
    for _, dets, stamp in frames:
        if now - stamp > window:
            continue
        near = [d for d in dets if d.get('range_m') is not None and d['range_m'] < safe
                and max(d.get('size_m') or [1.0]) >= small]
        if near:
            hits.append(max(near, key=lambda d: d['confidence']))
    if not hits:
        return None
    best = max(hits, key=lambda d: d['confidence'])
    return best if best['confidence'] >= 0.60 or len(hits) >= 2 else None


def yaw_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MissionExecutive(Node):
    GRASP_STANDOFF, EDGE_STOP = GRASP_STANDOFF, EDGE_STOP      # also used by waste_sorting.py

    def __init__(self):
        super().__init__('mission_executive')
        default_rooms = os.path.join(get_package_share_directory('amr_demo'), 'config',
                                     'rooms.yaml')
        self.declare_parameter('rooms_file', default_rooms)
        self.declare_parameter('nav_timeout_s', 240.0)
        self.declare_parameter('arrive_tolerance_m', 0.35)
        self.declare_parameter('safe_distance_m', 1.5)     # keep at least this from an animal
        self.declare_parameter('inspect_range_m', 5.0)     # range credited to a hazard scan
        # distance along the optical axis up to which every frame showed a 4 cm box
        # (scripts/detection_range_test.py); floor further away does not count as seen
        self.declare_parameter('search_range_m', 2.9)
        # same for the search for waste by depth: all items found up to 2.4 m, 92 % at 2.5 m
        # (scripts/waste_studio.py --range-test)
        self.declare_parameter('item_range_m', 2.4)
        self.declare_parameter('min_view_gain_m2', 0.15)   # a view must show this much new floor
        self.declare_parameter('max_views_per_room', 40)
        with open(self.get_parameter('rooms_file').value) as fh:
            self.sem = yaml.safe_load(fh)
        self.cb = ReentrantCallbackGroup()
        self.busy = threading.Lock()

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb)
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose',
                                    callback_group=self.cb)
        mk = (lambda t, n: self.create_client(t, n, callback_group=self.cb) if t else None)
        self.pick_cli = mk(PickObject, '/manipulation/pick')
        self.place_cli = mk(PlaceObject, '/manipulation/place')
        self.arm_cli = mk(SetArmPose, '/manipulation/arm_pose')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)

        self.floor = FloorWatch(self, self.tf, self.sem['rooms'], self.cb)
        self.motion = Motion()
        self.objects = []                   # colour objects met while exploring
        self.create_subscription(String, '/perception/objects', self.on_objects, 10,
                                 callback_group=self.cb)
        self.dets = []
        self.create_subscription(PoseStamped, '/detected_object_odom', self.on_detection, 10,
                                 callback_group=self.cb)
        self.odom = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 20, callback_group=self.cb)
        self.scan = None
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data,
                                 callback_group=self.cb)
        self.manip_status = []
        self.create_subscription(String, '/manipulation/status',
                                 lambda m: self.manip_status.append((time.monotonic(), m.data)),
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                 callback_group=self.cb)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/task_status', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.estop = False
        self.nav_goal_handle = None
        self.state, self.detail = 'IDLE', 'ready'
        self.holding = None                 # e.g. 'red object'
        self.deliveries = {}                # room -> objects put on its floor drop zone
        self.hazards = []                   # filled by an inspection (animal detector)
        self.target_pub = self.create_publisher(String, '/perception/target_colour', latched)
        self.state_pub = self.create_publisher(String, '/robot_state', latched)
        self.alert_pub = self.create_publisher(String, '/safety/alerts', 10)
        self.create_subscription(Bool, '/estop', self.on_estop, latched,
                                 callback_group=self.cb)
        # the executive also publishes the stop state, so "stop"/"resume" given as a
        # command reach every node (gripper, HRI bridge), not only this one
        self.estop_pub = self.create_publisher(Bool, '/estop', latched)
        self.haz_frames = []                # (arrival monotonic, [detections], image time) from hazard_detector
        self.create_subscription(String, '/safety/detections', self.on_hazard_frame, 10,
                                 callback_group=self.cb)
        self.grip = {}
        self.create_subscription(String, '/gripper/state', self.on_grip, latched,
                                 callback_group=self.cb)
        self.create_timer(1.0, self.publish_state, callback_group=self.cb)
        self.marker_pub = self.create_publisher(MarkerArray, '/room_labels', latched)
        self.sorter = WasteSorter(self)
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
    def is_quick(self, text):
        try:
            return parse(text, self.sem)['intent'] in QUICK
        except ParseError:
            return False

    def goal_cb(self, goal):
        if self.busy.locked() and not self.is_quick(goal.command):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute_cb(self, gh):
        def fb(state, detail):
            m = ExecuteTask.Feedback()
            m.state, m.detail = state, detail
            gh.publish_feedback(m)
        if self.is_quick(gh.request.command):       # never waits for a running mission
            ok, msg, task = self.run(gh.request.command, fb)
        else:
            with self.busy:
                ok, msg, task = self.run(gh.request.command, fb)
        res = ExecuteTask.Result()
        res.success, res.message, res.task_json = bool(ok), str(msg), json.dumps(task or {})
        gh.succeed() if ok else gh.abort()
        return res

    def on_text(self, msg):
        if self.is_quick(msg.data):
            threading.Thread(target=self.run, args=(msg.data, lambda s, d: None),
                             daemon=True).start()
            return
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

    # ------------------------------------------------------------------ safety / state
    def on_estop(self, msg):
        if msg.data and not self.estop:
            self.estop = True
            self.get_logger().warn('EMERGENCY STOP active')
            gh = self.nav_goal_handle
            if gh is not None:
                gh.cancel_goal_async()
            self.stop()
            self.status('ESTOP', 'emergency stop activated: navigation cancelled, base stopped')
        elif not msg.data and self.estop:
            self.estop = False
            self.status('ESTOP_CLEARED', 'emergency stop released; ready for commands')
        self.publish_state()

    def check_estop(self):
        """Called from every motion loop: emergency stop, then hazard proximity."""
        if self.estop:
            raise EStop()
        safe = self.get_parameter('safe_distance_m').value
        d = animal_close(self.haz_frames[-12:], self.get_clock().now().nanoseconds * 1e-9, safe)
        if d:
            raise HazardStop(f'{d["label"]} detected {d["range_m"]:.1f} m away '
                             f'(closer than the {safe:.1f} m safe distance)')

    def on_hazard_frame(self, msg):
        try:
            d = json.loads(msg.data)
            self.haz_frames.append((time.monotonic(), d['detections'], d['stamp']))
        except (ValueError, KeyError):
            return
        self.haz_frames = self.haz_frames[-300:]

    def on_grip(self, msg):
        try:
            self.grip = json.loads(msg.data)
        except ValueError:
            pass

    def alert(self, kind, room, text, detections=()):
        self.hazards.append({'type': kind, 'room': room, 'text': text})
        self.alert_pub.publish(String(data=json.dumps(
            {'type': kind, 'room': room, 'text': text, 'detections': list(detections)})))
        self.get_logger().warn(text)

    def where(self):
        """(room or 'the corridor' or None, pose) from the localisation estimate."""
        p = self.robot_pose()
        if p is None:
            return None, None
        r = self.room_of(p[0], p[1])
        return (f'Room {r}' if r else 'the corridor'), p

    def publish_state(self):
        place, p = self.where()
        self.state_pub.publish(String(data=json.dumps({
            'location': place, 'pose': [round(v, 3) for v in p] if p else None,
            'state': self.state, 'detail': self.detail, 'busy': self.busy.locked(),
            'holding': self.holding, 'estop': self.estop,
            'coverage': {r: s['percent'] for r, s in self.floor.status().items()},
            'waste': {k: sum(1 for i in self.sorter.known if i['status'] == k)
                      for k in ('found', 'sorted', 'named', 'left', 'failed')},
            'hazards': self.hazards[-5:]})))

    def set_target(self, colour):
        self.target_pub.publish(String(data=colour))
        self.dets = []
        time.sleep(0.4)                      # let the detector switch before using it

    def run(self, text, fb):
        t_start = time.monotonic()

        def step(state, detail):
            self.state, self.detail = state, detail
            self.status(state, f'{detail}  (t+{time.monotonic() - t_start:.0f}s)')
            fb(state, detail)

        try:
            task = parse(text, self.sem)
        except ParseError as e:
            step('PARSING', text)
            step('FAILED', f'could not parse command: {e}')
            return False, str(e), None
        intent = task['intent']
        if intent in QUICK:
            ok, msg = self.quick(intent)
            self.status('REPLY', msg)
            fb('REPLY', msg)
            return ok, msg, task
        step('PARSING', text)
        step('PARSED', json.dumps({k: v for k, v in task.items() if k != 'text'}))
        if self.estop:
            msg = 'emergency stop is active; say "resume" to release it'
            step('FAILED', msg)
            return False, msg, task
        try:
            ok, msg = self.mission(task, step, t_start)
        except HazardStop as e:
            self.stop()
            place, _ = self.where()
            ok, msg = False, (f'WARNING! {str(e).capitalize()} in {place}. The robot has '
                              'stopped and will not go closer. Please inspect the environment.')
            self.alert('animal', place, msg)
            step('STOPPED', msg)
        except EStop:
            self.stop()
            ok, msg = False, 'stopped by the emergency stop'
            step('STOPPED', msg)
        if self.state not in ('FAILED', 'STOPPED'):
            self.state, self.detail = 'IDLE', msg
        return ok, msg, task

    def quick(self, intent):
        if intent == 'stop':
            self.estop_pub.publish(Bool(data=True))
            self.on_estop(Bool(data=True))
            return True, 'Emergency stop activated. Say "resume" to release it.'
        if intent == 'resume':
            self.estop_pub.publish(Bool(data=False))
            self.on_estop(Bool(data=False))
            return True, 'Emergency stop released. Ready for commands.'
        if intent == 'greet':
            return True, 'Hello! I am online and ready for your commands.'
        if intent == 'camera':
            return True, ('Camera topics: /camera/image (raw), /detector/debug_image '
                          '(detections), /camera/depth_image. View: ros2 run rqt_image_view '
                          'rqt_image_view /detector/debug_image')
        if intent == 'coverage':
            return True, self.coverage_text()
        place, p = self.where()
        if p is None:
            return False, 'I do not have a localisation estimate yet (no map->base TF).'
        extra = f'; holding the {self.holding}' if self.holding else ''
        extra += '; EMERGENCY STOP ACTIVE' if self.estop else ''
        return True, (f'I am in {place} at ({p[0]:.2f}, {p[1]:.2f}), heading '
                      f'{math.degrees(p[2]):.0f} deg; state {self.state}: {self.detail}{extra}')

    def mission(self, task, step, t_start):
        intent = task['intent']
        rooms = self.sem['rooms']

        def fail(where, why):
            step('FAILED', f'{where}: {why}')
            return False, f'{where}: {why}'

        if intent == 'navigate':
            r = task['destination_room']
            step('NAVIGATING', f'to Room {r}')
            ok, why = self.go(*rooms[r]['nav_goal'], step=step)
            step('DONE' if ok else 'FAILED', f'Room {r}: {why}')
            return ok, f'Room {r}: {why}'

        if intent == 'home':
            step('NAVIGATING', 'to the home position')
            ok, why = self.go(*self.sem.get('spawn', [0.0, 0.0, 0.0]), step=step)
            step('DONE' if ok else 'FAILED', f'home: {why}')
            return ok, f'home: {why}'

        if intent == 'inspect':
            return self.inspect(task['room'], step, fail)

        if intent == 'explore':
            return self.explore(task['rooms'], step, fail, t_start)

        if intent == 'sort':
            return self.sorter.run(task, step, fail, t_start)

        colour, otype = task['object_colour'], task['object_type']
        name = f'{colour} {otype}'
        oid = f'{colour}_object'
        obj = {'colour': colour, 'type': otype,
               'size': self.sem.get('object_defaults', {}).get('size', [0.04, 0.04, 0.04])}

        if intent == 'find':
            det, why = self.search([task['room']] if task['room'] else list(rooms), colour, step)
            self.arm_pose('tuck')
            if det is None:
                return fail('SEARCH', why)
            m = self.to_map(det)
            r = self.room_of(m[0], m[1])
            msg = (f'{name} found in Room {r} at ({m[0]:.2f}, {m[1]:.2f}) map, '
                   f'{self.distance_to(det):.2f} m from me')
            step('DONE', msg)
            return True, msg

        if self.holding:
            return fail('PICK', f'I am already holding the {self.holding}')
        surf = self.sem['surfaces'][task['surface']] if task.get('surface') else None
        src, dst = task['source_room'], task['destination_room']

        ok, why = self.arm_pose('tuck')
        if not ok:
            return fail('ARM', f'tuck failed: {why}')
        need_search, attempts = True, 0
        while True:
            self.check_estop()
            if need_search:
                det, why = self.search([src] if src else [r for r in rooms if r != dst],
                                       colour, step)
                if det is None:
                    self.arm_pose('tuck')
                    return fail('SEARCH', why)
                m = self.to_map(det)
                src = self.room_of(m[0], m[1])       # a retry stays in this room
                step('FOUND', f'camera: {name} at ({det[0]:.2f}, {det[1]:.2f}) odom, '
                              f'{self.distance_to(det):.2f} m away')
                step('APPROACH_OBJECT', 'face it, close in, line up for the grasp')
                ok, why, det = self.approach_object(det, obj['size'][0])
                if not ok:
                    return fail('APPROACH_OBJECT', why)
            attempts += 1
            step('PICK', f'{oid} at ({det[0]:.3f}, {det[1]:.3f}) odom (attempt {attempts})')
            ok, why = self.call_pick(oid, det, obj['size'])
            if ok:
                self.holding = name
                self.floor.picked_up(*self.to_map(det)[:2])
                step('PICKED', why)
                break
            if attempts >= 4 or 'emergency stop' in why:
                self.arm_pose('tuck')
                return fail('PICK', why)
            step('PICK_RETRY', why)
            refined = self.refined_position(why)
            if refined:
                # the wrist camera saw the box from above: shift the base by the error
                bx, by = refined
                x, y, yaw = self.odom_pose()
                det = (x + bx * math.cos(yaw) - by * math.sin(yaw),
                       y + bx * math.sin(yaw) + by * math.cos(yaw), det[2])
                step('APPROACH_OBJECT', f'camera correction: move {bx - GRASP_STANDOFF:+.3f} m '
                                        f'forward, {by:+.3f} m sideways')
                self.move_rel(bx - GRASP_STANDOFF, by)
                need_search = False
            else:
                self.move_rel(-0.30, 0.0)
                need_search = True

        if surf is None:
            return self.deliver_to_floor(task, obj, oid, name, step, fail, t_start)
        step('NAV_TO_DESTINATION', f'Room {dst}, {task["surface"]}')
        ok, why = self.go(*surf['pre_approach_pose'], step=step)
        if not ok:
            return fail('NAV_TO_DESTINATION', why)
        step('APPROACH_SURFACE', 'lidar fit of the table edge')
        ok, why = self.approach_surface()
        if not ok:
            return fail('APPROACH_SURFACE', why)
        step('ALIGNED', why)
        top = surf['top_centre'][2]
        place = self.pose_stamped('base_footprint', EDGE_STOP + 0.06, 0.0,
                                  top + obj['size'][2] / 2)
        step('PLACE', f'{name} on {task["surface"]}, 6 cm inside the edge')
        ok, why = self.call_place(oid, place)
        if not ok:
            if 'no longer in the gripper' in why:
                self.holding = None
            return fail('PLACE', why)
        self.holding = None
        step('PLACED', why)

        step('VERIFY', 'backing off and looking at the table')
        self.move_rel(-0.35, 0.0)
        self.set_target(colour)
        ok_v, why_v = self.verify_on_surface(surf, obj)
        self.arm_pose('tuck')
        if not ok_v:
            return fail('VERIFY', why_v)
        msg = (f'{name} placed on {task["surface"]} in Room {dst}; '
               f'{why_v}; total {time.monotonic() - t_start:.0f} s')
        step('DONE', msg)
        return True, msg

    def deliver_to_floor(self, task, obj, oid, name, step, fail, t_start):
        """Destination without a table: put the object on the floor drop zone in front of
        the room's entry pose, then confirm with the camera."""
        dst = task['destination_room']
        step('NAV_TO_DESTINATION', f'Room {dst}, floor drop zone')
        ok, why = self.go(*self.sem['rooms'][dst]['nav_goal'], step=step)
        if not ok:
            return fail('NAV_TO_DESTINATION', why)
        n = self.deliveries.get(dst, 0)          # earlier deliveries: shift sideways
        side = (0.0, 0.15, -0.15, 0.30, -0.30)[n % 5]
        if side:
            self.move_rel(0.0, side)
        x, y, yaw = self.odom_pose()
        want = (x + DROP_AHEAD * math.cos(yaw), y + DROP_AHEAD * math.sin(yaw))
        place = self.pose_stamped('base_footprint', DROP_AHEAD, 0.0, obj['size'][2] / 2)
        step('PLACE', f'{name} on the floor drop zone of Room {dst}')
        ok, why = self.call_place(oid, place)
        if not ok:
            if 'no longer in the gripper' in why:
                self.holding = None
            return fail('PLACE', why)
        self.holding = None
        self.deliveries[dst] = n + 1
        step('PLACED', why)
        step('VERIFY', 'backing off and looking at the drop zone')
        self.move_rel(-0.35, 0.0)
        ok_v, why_v = False, 'look pose failed'
        if self.arm_pose('look')[0]:
            self.set_target(obj['colour'])
            d = self.detect(settle=1.5)
            if d is None:
                why_v = 'camera does not see the object after placing'
            else:
                err = math.hypot(d[0] - want[0], d[1] - want[1])
                ok_v = err < 0.12 and d[2] < 0.10
                m = self.to_map(d)
                why_v = (f'camera sees it at ({m[0]:.2f}, {m[1]:.2f}, {m[2]:.2f}) map, '
                         f'{err*100:.0f} cm from the intended point'
                         + ('' if ok_v else ' - not where it was placed'))
        self.arm_pose('tuck')
        if not ok_v:
            return fail('VERIFY', why_v)
        msg = (f'{name} delivered to Room {dst} (floor drop zone); {why_v}; '
               f'total {time.monotonic() - t_start:.0f} s')
        step('DONE', msg)
        return True, msg

    # ------------------------------------------------------------------ hazard inspection
    @staticmethod
    def merge_hazards(dets):
        """One entry per animal: same label within 1 m (map) is the same animal."""
        out = []
        for d in sorted(dets, key=lambda d: -d['confidence']):
            for o in out:
                same_place = (d.get('map') and o.get('map') and
                              math.hypot(d['map'][0] - o['map'][0], d['map'][1] - o['map'][1]) < 1.0)
                if o['label'] == d['label'] and (same_place or not d.get('map')
                                                 or not o.get('map')):
                    o['frames'] += 1
                    break
            else:
                out.append({**d, 'frames': 1})
        return [o for o in out if o['frames'] >= 2]      # seen in at least two frames

    def hazard_look(self, since):
        """Animals in the detector frames that arrived after `since` (monotonic), merged."""
        return self.merge_hazards([d for t, dets, _ in self.haz_frames if t > since for d in dets]) \
            or None

    def inspect(self, room, step, fail):
        """Hazard inspection: look into the room from the doorway first; enter only if
        nothing is seen from there, then look at all floor (floor coverage). An animal ends
        the approach: stop, keep the distance, raise an alert. No detection is reported
        with the share of the floor that was really in view and is never called 'safe'."""
        info = self.sem['rooms'][room]
        dx, dy = info['doorway']
        inward = math.copysign(math.pi / 2, dy)
        self.haz_frames = []
        ok, why = self.arm_pose('tuck')
        if not ok:
            return fail('ARM', f'tuck failed: {why}')
        step('NAVIGATING', f'to the Room {room} doorway (staying outside)')
        ok, why = self.go(dx, 0.0, inward, step=step)
        if not ok:
            return fail('NAVIGATING', why)
        ok, why = self.arm_pose('survey_far')
        if not ok:
            return fail('ARM', f'camera scan pose failed: {why}')
        ok, why = self.floor.start([room], 'hazards', self.get_parameter('inspect_range_m').value)
        if not ok:
            return fail('SCAN', why)
        step('SCAN', f'camera active: scanning Room {room} from the doorway')
        t0 = time.monotonic()
        found, views, note = None, 0, ''
        where = 'from the doorway; the robot did not enter the room'
        try:
            x0, y0, yaw0 = self.odom_pose()
            for off in (0.0, 0.3, -0.3):
                self.drive_to(x0, y0, wrap(yaw0 + off), tol_xy=0.03, tol_yaw=0.03)
                views += self.wait_frames()
                found = self.hazard_look(t0)
                if found:
                    break
            if not views:
                return fail('SCAN', 'the hazard detector did not deliver any image; Room '
                                    f'{room} was NOT inspected')
            if not found:
                step('SCAN', f'nothing seen from the doorway; entering Room {room}')
                ok, why = self.navigate(*info['nav_goal'], watch=lambda: self.hazard_look(t0))
                if ok is False:
                    return fail('NAVIGATING', why)
                where = 'inside the room; the robot stopped there'
                found, n, note = self.survey_room(room, lambda: self.hazard_look(t0),
                                                  lambda: self.hazard_look(t0), step)
                views += n
        finally:
            self.stop()
            self.floor.stop()
            self.arm_pose('tuck')
        if found:
            parts = []
            for d in found:
                loc = (f'at about ({d["map"][0]:.1f}, {d["map"][1]:.1f}) on the map, '
                       f'{d["range_m"]:.1f} m from the robot' if d.get('map') and d.get('range_m')
                       else f'bearing {d["bearing_deg"]:.0f} deg, distance unknown')
                parts.append(f'{d["label"]} (confidence {d["confidence"]:.2f}, {loc})')
            n = len(found)
            names = sorted({d['label'] for d in found})
            text = (f'WARNING! Animal detected in Room {room}. '
                    + (f'A {names[0]} has been identified. ' if n == 1 else
                       f'{n} animals have been identified ({", ".join(names)}). ')
                    + 'Detections: ' + '; '.join(parts) + '. Navigation towards the animal'
                    + ('s' if n > 1 else '') + f' has been stopped ({where}). '
                    'Please inspect the environment.')
            self.alert('animal', f'Room {room}', text, found)
            step('ALERT', text)
            return True, text
        text = (f'No animals detected in Room {room}. {self.coverage_text([room])}'
                f'{" " + note + "." if note else ""} The rest is not confirmed. '
                'This is a scan result, not a guarantee that the room is safe.')
        step('DONE', text)
        return True, text

    # ------------------------------------------------------------------ floor coverage
    def on_objects(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        for o in d['objects']:
            if o['map']:
                self.objects.append((o['colour'], o['map'][0], o['map'][1], o['range_m']))
        self.objects = self.objects[-3000:]

    def coverage_text(self, rooms=None):
        """What has been seen and what is left, in words."""
        st = self.floor.status()
        out = []
        for r in (rooms or sorted(st)):
            if r not in st:
                continue
            s = st[r]
            line = f'Room {r}: {s["percent"]:.0f}% of the floor seen ({s["seen_m2"]:.1f} m2)'
            if s['left']:
                line += (f', {s["left_m2"]:.1f} m2 left near '
                         + ', '.join(f'({round(x, 1) + 0.0}, {round(y, 1) + 0.0})'
                                     for _, x, y in s['left'][:4]))
                if not s['searching']:
                    line += ', hidden behind or inside furniture'
            out.append(line + '.')
        return ' '.join(out) or 'I have not searched any room yet.'

    def wait_frames(self, n=3, settle=0.3, timeout=8.0):
        """Wait until `n` detector frames taken after the robot stopped are credited.
        Returns 1 if they came, else 0 (camera, detector or localisation silent)."""
        since = self.get_clock().now().nanoseconds * 1e-9 + settle
        limit = Deadline(self, timeout)
        while not limit.over():
            self.check_estop()
            if sum(s > since for s in list(self.floor.credited)) >= n:
                return 1
            time.sleep(0.04)
        return 0

    def survey_room(self, room, look, watch, step):
        """Look at all floor of `room`, best view first, starting from the present pose.
        look()  after every stop: a truthy result ends the survey and is returned
        watch() while driving: truthy stops the robot, then look() decides
        Returns (result or None, number of views, remark)."""
        cov, mask = self.floor.cov, self.floor.masks[room]
        gain = self.get_parameter('min_view_gain_m2').value
        views, refused, blocked, silent, view = 0, 0, 0, 0, None
        while views < self.get_parameter('max_views_per_room').value:
            self.check_estop()
            ok = self.wait_frames()
            views += ok
            silent = 0 if ok else silent + 1
            if silent >= 2:
                return None, views, 'the detector delivers no images'
            if view is not None and ok:
                with self.floor.lock:
                    cov.finish_view(view)
            hit = look()
            if hit:
                return hit, views, ''
            p = self.robot_pose()
            if p is None:
                return None, views, 'position unknown'
            with self.floor.lock:
                view = cov.next_view(p, mask, self.floor.cam, self.motion, min_gain=gain)
                pct = cov.stats(mask)['percent']
            if view is None:
                step('SEARCH', f'Room {room}: {pct:.0f}% of the floor seen after {views} views; '
                               'no view would show more')
                return None, views, ''
            step('SEARCH', f'Room {room}: {pct:.0f}% of the floor seen; '
                           + (f'drive to ({round(view.x, 1) + 0.0}, {round(view.y, 1) + 0.0}), '
                              if view.drive else '')
                           + f'look towards {math.degrees(view.yaw):.0f} deg, expecting '
                           f'{view.gain:.1f} m2 of new floor')
            if view.drive == 0.0:
                x, y, yaw = self.odom_pose()
                self.drive_to(x, y, wrap(yaw + view.yaw - p[2]), tol_xy=0.03, tol_yaw=0.03)
                continue
            if not self.reachable(view.x, view.y, view.yaw):
                blocked += 1
                step('SEARCH', 'no path to that view, choosing another one')
                if blocked >= 15:
                    return None, views, 'fifteen viewpoints without a path'
                with self.floor.lock:
                    cov.refuse(view.x, view.y)
                view = None
                continue
            # The map does not show the back of every piece of furniture. As soon as the camera
            # or the lidar finds something there, give up this standing point: Nav2 would keep
            # trying for minutes.
            t = [time.monotonic()]

            def stop(v=view, t=t):
                if time.monotonic() - t[0] > 0.5:
                    t[0] = time.monotonic()
                    with self.floor.lock:
                        if cov.room_at(v.x, v.y) < 0.33:
                            return True
                return watch()
            # There is always another view, so give up early.
            ok, why = self.navigate(view.x, view.y, view.yaw, watch=stop, patience=1, near=0.5)
            if ok is None:                       # something came into view on the way
                view = None
                continue
            if not ok:
                step('SEARCH', f'cannot reach that view: {why}')
                refused += 1
                if refused >= 5:
                    return None, views, 'five viewpoints could not be reached'
                with self.floor.lock:
                    cov.refuse(view.x, view.y)
                view = None
        return None, views, 'view limit reached'

    def rooms_by_distance(self, rooms):
        """Nearest first, along the corridor (the doors face it)."""
        p = self.robot_pose() or (0.0, 0.0, 0.0)
        here = self.room_of(p[0], p[1])
        x = self.sem['rooms'][here]['doorway'][0] if here else p[0]
        return sorted(rooms, key=lambda r: (r != here, abs(self.sem['rooms'][r]['doorway'][0] - x)))

    def survey(self, rooms, step, look, watch, what, source='objects'):
        """Survey `rooms` one after the other, nearest first. source: which detector has to
        look at the floor (objects = colours, items = anything small). (result, reason)."""
        step('ARM', 'camera to the survey pose')
        ok, why = self.arm_pose('survey')
        if not ok:
            return None, f'survey pose failed: {why}'
        ok, why = self.floor.start(rooms, source, self.get_parameter(
            'item_range_m' if source == 'items' else 'search_range_m').value)
        if not ok:
            return None, why
        todo, notes = list(rooms), []
        try:
            while todo:
                r = self.rooms_by_distance(todo)[0]
                todo.remove(r)
                p = self.robot_pose()
                if p is None or self.room_of(p[0], p[1]) != r:
                    step('NAV_TO_SOURCE', f'Room {r}')
                    ok, why = self.go(*self.sem['rooms'][r]['nav_goal'], step=step, watch=watch)
                    if ok is False:
                        notes.append(f'Room {r} not reached ({why})')
                        continue
                    if ok is None:               # seen on the way in
                        hit = look()
                        if hit:
                            return hit, ''
                        ok, why = self.go(*self.sem['rooms'][r]['nav_goal'], step=step)
                        if not ok:
                            notes.append(f'Room {r} not reached ({why})')
                            continue
                step('SEARCH', f'{what} in Room {r}')
                hit, _, note = self.survey_room(r, look, watch, step)
                if hit:
                    return hit, ''
                if note:
                    notes.append(f'Room {r}: {note}')
        finally:
            self.stop()
            self.floor.stop()
        return None, '; '.join(notes)

    def explore(self, rooms, step, fail, t_start):
        """Look at all floor of `rooms` and report what was seen, what is left and which
        colour objects are there."""
        self.objects = []
        _, why = self.survey(rooms, step, lambda: None, lambda: None, 'looking at all floor')
        self.arm_pose('tuck')
        done = [r for r in rooms if r in self.floor.status()]
        if not done:
            return fail('SEARCH', why)
        found = []                               # [colour, x, y, frames, sum of weights]
        for c, x, y, r in self.objects:
            if self.room_of(x, y) not in rooms:
                continue
            for f in found:
                if f[0] == c and math.hypot(x - f[1], y - f[2]) < 0.30:
                    w = 1.0 / max(r, 0.3) ** 2   # near sightings are more accurate
                    f[3], f[4] = f[3] + 1, f[4] + w
                    f[1] += (x - f[1]) * w / f[4]
                    f[2] += (y - f[2]) * w / f[4]
                    break
            else:
                found.append([c, x, y, 1, 1.0 / max(r, 0.3) ** 2])
        found = sorted((f for f in found if f[3] >= 3),
                       key=lambda f: (self.room_of(f[1], f[2]), f[0]))
        msg = self.coverage_text(done)
        msg += (' Objects: ' + '; '.join(f'{c} at ({x:.2f}, {y:.2f}) in Room {self.room_of(x, y)}'
                                         for c, x, y, *_ in found) + '.' if found
                else ' No red, green or blue object seen.')
        msg += f' Took {time.monotonic() - t_start:.0f} s.' + (f' Problems: {why}.' if why else '')
        step('DONE', msg)
        return True, msg

    def to_map(self, p):
        """odom point -> map point (falls back to the odom values without a map TF)."""
        try:
            ps = self.tf.transform(self.pose_stamped('odom', *p), 'map')
            return ps.pose.position.x, ps.pose.position.y, ps.pose.position.z
        except Exception:  # noqa: BLE001
            return p

    # ------------------------------------------------------------------ perception
    def on_detection(self, msg):
        self.dets.append((time.monotonic(), msg))
        self.dets = self.dets[-60:]

    def detect(self, settle=0.5, wait=10.0, n=5):
        """Median of camera detections (odom frame) from images taken after the robot
        stopped (image stamp, sim time), or None."""
        since = self.get_clock().now() + Duration(seconds=settle)
        limit = Deadline(self, wait)

        def fresh():
            return [m for _, m in self.dets if Time.from_msg(m.header.stamp) >= since]
        while not limit.over() and len(fresh()) < n:
            time.sleep(0.1)
        pts = [(m.pose.position.x, m.pose.position.y, m.pose.position.z) for m in fresh()][-n:]
        if len(pts) < 3:
            return None
        return tuple(statistics.median(p[i] for p in pts) for i in range(3))

    def glimpse(self, rooms):
        """Target detections of the last second inside `rooms` (odom points), if at least two."""
        now = self.get_clock().now()
        out = []
        for _, m in list(self.dets)[-12:]:
            if (now - Time.from_msg(m.header.stamp)).nanoseconds < 1e9:
                p = (m.pose.position.x, m.pose.position.y, m.pose.position.z)
                q = self.to_map(p)
                if self.room_of(q[0], q[1]) in rooms:
                    out.append(p)
        return out if len(out) >= 2 else None

    def confirm(self, rooms, pts):
        """Something was seen: stop, face it and measure it again standing still."""
        self.stop()
        g = tuple(statistics.median(p[i] for p in pts) for i in range(3))
        x, y, _ = self.odom_pose()
        self.drive_to(x, y, math.atan2(g[1] - y, g[0] - x), tol_xy=0.03, tol_yaw=0.03)
        if self.distance_to(g) < 0.65:                    # too close: below the image
            self.move_rel(self.distance_to(g) - 0.80, 0.0)
        d = self.detect(wait=5.0)
        if d is None:
            return None
        q = self.to_map(d)
        if self.room_of(q[0], q[1]) in rooms:
            return d
        self.status('SEARCH', f'ignoring a detection at ({q[0]:.2f}, {q[1]:.2f}) map: '
                              'not inside the searched rooms')
        return None

    def search(self, rooms, colour, step):
        """Look for a `colour` object in `rooms` until it is seen or no floor is left to look
        at. Returns (odom position, '') or (None, reason)."""
        self.set_target(colour)

        def look():
            pts = self.glimpse(rooms)
            return self.confirm(rooms, pts) if pts else None
        what = f'looking for a {colour} object'
        det, why = self.survey(rooms, step, look, lambda: self.glimpse(rooms), what)
        if det is not None:
            return det, ''
        seen = self.coverage_text(rooms)
        return None, (f'no {colour} object seen in Room{"s" if len(rooms) > 1 else ""} '
                      f'{", ".join(rooms)}. {seen}' + (f' {why}.' if why else ''))

    def distance_to(self, p):
        x, y, _ = self.odom_pose()
        return math.hypot(p[0] - x, p[1] - y)

    def approach_object(self, det, size):
        # from a view next to furniture the straight line may be too narrow for the base
        m, p, cov = self.to_map(det), self.robot_pose(), self.floor.cov
        room = self.room_of(m[0], m[1])
        if p and cov is not None and room:
            d = math.hypot(m[0] - p[0], m[1] - p[1])
            f = max(0.0, 1.0 - GRASP_STANDOFF / max(d, 1e-6))
            end = (p[0] + f * (m[0] - p[0]), p[1] + f * (m[1] - p[1]))
            with self.floor.lock:
                clear = cov.segment_clear(p[0], p[1], *end, 0.29, ignore=m)
            if not clear:
                goal, why = self.way_to(m, room)
                if goal is None:
                    return False, why, det
                self.status('APPROACH_OBJECT', f'straight line blocked, going round to '
                                               f'({goal[0]:.1f}, {goal[1]:.1f})')
                ok, why = self.navigate(*goal)
                if not ok:
                    return False, why, det
        x, y, yaw = self.odom_pose()
        bearing = math.atan2(det[1] - y, det[0] - x)
        self.drive_to(x, y, bearing, tol_xy=0.03)
        dist = self.distance_to(det)
        if dist > LOOK_RANGE[1]:
            d = LOOK_RANGE[0] + 0.1
            self.drive_to(det[0] - d * math.cos(bearing), det[1] - d * math.sin(bearing),
                          bearing)
        d2 = self.detect()
        note = 'second camera fix'
        if d2 is None:
            d2, note = det, 'no second fix, using the first'
        # the camera sees the near face and the top: shift half a box away from the robot
        x, y, yaw = self.odom_pose()
        b2 = math.atan2(d2[1] - y, d2[0] - x)
        d2 = (d2[0] + size / 2 * math.cos(b2), d2[1] + size / 2 * math.sin(b2), d2[2])
        # translation only (odom yaw is the least accurate quantity on mecanum wheels)
        ok, why = self.drive_to(d2[0] - GRASP_STANDOFF * math.cos(yaw),
                                d2[1] - GRASP_STANDOFF * math.sin(yaw), yaw)
        if not ok:
            return False, why, d2
        return True, note, d2

    def measure_edge(self):
        """Fit the near edge of the surface ahead: x = a + b*y in base_footprint.
        Returns (a, b, y_centre, width, n) or None."""
        time.sleep(0.6)
        scan = self.scan
        if scan is None:
            return None
        try:
            t = self.tf.lookup_transform('base_footprint', scan.header.frame_id, Time())
        except Exception:  # noqa: BLE001
            return None
        tx, ty = t.transform.translation.x, t.transform.translation.y
        lyaw = quat_yaw(t.transform.rotation)
        pts = []
        for i, r in enumerate(scan.ranges):
            if not (scan.range_min < r < scan.range_max) or math.isinf(r):
                continue
            a = scan.angle_min + i * scan.angle_increment + lyaw
            px, py = tx + r * math.cos(a), ty + r * math.sin(a)
            if 0.25 < px < 1.4 and abs(py) < 0.7:
                pts.append((px, py))
        if len(pts) < 6:
            return None
        xmin = min(p[0] for p in pts)
        front = [p for p in pts if p[0] < xmin + 0.12]
        n = len(front)
        my = sum(p[1] for p in front) / n
        mx = sum(p[0] for p in front) / n
        syy = sum((p[1] - my) ** 2 for p in front)
        b = sum((p[1] - my) * (p[0] - mx) for p in front) / syy if syy > 1e-9 else 0.0
        a = mx - b * my
        on = [p for p in front if abs(p[0] - (a + b * p[1])) < 0.03]
        if len(on) < 5:
            return None
        ys = [p[1] for p in on]
        return a, b, (min(ys) + max(ys)) / 2, max(ys) - min(ys), len(on)

    def approach_surface(self, width=(0.5, 1.0), side=0.0, raise_arm=None):
        """Drive up to the straight front ahead (table, station), centred on it or `side` metres
        to the left. raise_arm: arm pose to take before driving up."""
        e = self.measure_edge()
        if e is None:
            return False, 'no table edge in the lidar scan ahead'
        a, b, yc, w, n = e
        self.rotate_by(-math.atan(b))                    # make the edge square to the robot
        e = self.measure_edge()
        if e is None:
            return False, 'lost the table edge after aligning'
        a, b, yc, w, n = e
        if not width[0] < w < width[1]:
            return False, (f'edge width {w:.2f} m, expected {width[0]:.2f} to {width[1]:.2f} m')
        if raise_arm:
            ok, why = self.arm_pose(raise_arm)
            if not ok:
                return False, f'arm pose {raise_arm} failed: {why}'
        ok, why = self.move_rel(a - EDGE_STOP, yc + side)
        if not ok:
            return False, why
        return True, (f'edge {a:.3f} m ahead, slope {math.degrees(math.atan(b)):.1f} deg, '
                      f'width {w:.2f} m ({n} points); moved {a - EDGE_STOP:.3f} m forward, '
                      f'{yc + side:+.3f} m sideways')

    def verify_on_surface(self, surf, obj):
        ok, why = self.arm_pose('look')
        if not ok:
            return False, f'look pose failed: {why}'
        d = self.detect(settle=1.5)
        if d is None:
            return False, 'camera does not see the object after placing'
        try:
            ps = self.tf.transform(self.pose_stamped('odom', *d), 'map')
            mx, my, mz = ps.pose.position.x, ps.pose.position.y, ps.pose.position.z
        except Exception as e:  # noqa: BLE001
            return False, f'TF odom->map failed: {e}'
        cx, cy, top = surf['top_centre']
        lx, ly = surf['size']
        inside = abs(mx - cx) < lx / 2 + 0.05 and abs(my - cy) < ly / 2 + 0.05
        on_top = top - 0.02 < mz < top + obj['size'][2] + 0.05
        why = f'camera sees it at ({mx:.2f}, {my:.2f}, {mz:.2f}) map'
        return inside and on_top, why + ('' if inside and on_top else ' - not on the table')

    # ------------------------------------------------------------------ base motion
    def on_odom(self, msg):
        self.odom = msg

    def on_scan(self, msg):
        self.scan = msg
        self.floor.on_scan(msg)

    def odom_pose(self):
        while self.odom is None:
            time.sleep(0.05)
        p = self.odom.pose.pose
        return p.position.x, p.position.y, quat_yaw(p.orientation)

    def stop(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            time.sleep(0.05)

    def drive_to(self, gx, gy, gyaw, tol_xy=0.01, tol_yaw=0.01, vmax=0.15, wmax=0.5,
                 timeout=40.0):
        """Holonomic P-controller on /odom (short moves only: no obstacle checking)."""
        limit = Deadline(self, timeout)
        try:
            while not limit.over():
                self.check_estop()
                x, y, yaw = self.odom_pose()
                dx, dy, dyaw = gx - x, gy - y, wrap(gyaw - yaw)
                ex = math.cos(yaw) * dx + math.sin(yaw) * dy
                ey = -math.sin(yaw) * dx + math.cos(yaw) * dy
                if math.hypot(ex, ey) < tol_xy and abs(dyaw) < tol_yaw:
                    return True, f'reached ({gx:.3f}, {gy:.3f}, {math.degrees(gyaw):.0f} deg) odom'
                c = Twist()
                s = min(1.0, vmax / max(1e-6, 1.2 * math.hypot(ex, ey)))
                c.linear.x, c.linear.y = 1.2 * ex * s, 1.2 * ey * s
                if math.hypot(ex, ey) >= tol_xy and math.hypot(c.linear.x, c.linear.y) < 0.02:
                    k = 0.02 / max(1e-6, math.hypot(ex, ey))
                    c.linear.x, c.linear.y = ex * k, ey * k
                w = max(-wmax, min(wmax, 1.5 * dyaw))
                if abs(dyaw) >= tol_yaw and abs(w) < 0.05:
                    w = math.copysign(0.05, dyaw)
                c.angular.z = w
                self.cmd_pub.publish(c)
                time.sleep(0.05)
            return False, 'fine motion timed out'
        finally:
            self.stop()

    def move_rel(self, fwd, left):
        x, y, yaw = self.odom_pose()
        return self.drive_to(x + fwd * math.cos(yaw) - left * math.sin(yaw),
                             y + fwd * math.sin(yaw) + left * math.cos(yaw), yaw)

    def rotate_by(self, dyaw):
        x, y, yaw = self.odom_pose()
        return self.drive_to(x, y, wrap(yaw + dyaw), tol_xy=0.02, tol_yaw=0.005)

    # ------------------------------------------------------------------ navigation
    def robot_pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time())
        except Exception:  # noqa: BLE001 - any TF failure means "unknown"
            return None
        return (t.transform.translation.x, t.transform.translation.y,
                quat_yaw(t.transform.rotation))

    def room_of(self, x, y):
        for r, info in self.sem['rooms'].items():
            x0, x1, y0, y1 = info['bounds']
            if x0 <= x <= x1 and y0 <= y <= y1:
                return r
        return None

    def go(self, x, y, yaw, step=None, watch=None, patience=None, near=0.0):
        """Navigate via doorways: leave the current room straight out through its door,
        enter the target room straight in through its door (MPPI cut a door corner and
        wedged the robot against the jamb in e2e run 3)."""
        p = self.robot_pose()
        here = self.room_of(p[0], p[1]) if p else None
        there = self.room_of(x, y)
        legs = []
        if here and here != there:
            dx, dy = self.sem['rooms'][here]['doorway']
            legs.append((dx, 0.0, -math.copysign(math.pi / 2, dy), f'out of Room {here}'))
        if there and there != here:
            dx, dy = self.sem['rooms'][there]['doorway']
            legs.append((dx, 0.0, math.copysign(math.pi / 2, dy), f'to the Room {there} door'))
        legs.append((x, y, yaw, 'goal'))
        for lx, ly, lyaw, what in legs:
            self.check_estop()
            if step:
                step('NAVIGATING', f'{what} ({lx:.1f}, {ly:.1f})')
            last = what == 'goal'
            ok, why = self.navigate(lx, ly, lyaw, watch, patience if last else None,
                                    near if last else 0.0)
            if not ok:
                return ok, f'{what}: {why}'
        return True, why

    def navigate(self, x, y, yaw, watch=None, patience=None, near=0.0):
        """Nav2 goal; if Nav2 gives up while the robot stands very close to something, move out
        of there first and try once more. Same results as nav_goal()."""
        ok, why = self.nav_goal(x, y, yaw, watch, patience, near)
        if ok is False and self.escape():
            self.status('NAVIGATING', f'{why}; moved away from the obstacle, trying again')
            ok, why = self.nav_goal(x, y, yaw, watch, patience, near)
        return ok, why

    def path_exists(self, x, y, yaw=0.0, near=0.12):
        """Ask Nav2's planner, without moving, whether it finds a way from here to (x, y).
        It knows everything the lidar and the camera have found, and answers within a fraction
        of a second; a navigation goal without a path goes through all recoveries first (clear
        the maps, spin, back up, wait). True, False or None (no answer)."""
        if not self.planner.wait_for_server(timeout_sec=2.0):
            return None
        g = ComputePathToPose.Goal()
        g.goal = self.pose_stamped('map', float(x), float(y), 0.0)
        g.goal.pose.orientation.z, g.goal.pose.orientation.w = yaw_quat(float(yaw))
        g.use_start = False
        fut = self.planner.send_goal_async(g)
        if not self.wait(fut, 10.0) or not fut.result().accepted:
            return None
        rfut = fut.result().get_result_async()
        if not self.wait(rfut, 10.0):
            return None
        r = rfut.result()
        if r.status != GoalStatus.STATUS_SUCCEEDED or not r.result.path.poses:
            return False
        end = r.result.path.poses[-1].pose.position      # may stop short of a blocked goal
        return math.hypot(end.x - x, end.y - y) <= near

    def reachable(self, x, y, yaw=0.0):
        """path_exists(), after a short move if the robot itself stands too close to something."""
        ok = self.path_exists(x, y, yaw)
        if ok is False and self.escape():
            ok = self.path_exists(x, y, yaw)
        return ok is not False

    def way_to(self, obj, room):
        """Pose in front of the object at `obj` (map) to which the planner finds a way:
        ((x, y, yaw), '') or (None, reason)."""
        p = self.robot_pose()
        if p is None:
            return None, 'position unknown'
        start = p if self.room_of(p[0], p[1]) == room else self.sem['rooms'][room]['nav_goal']
        with self.floor.lock:
            poses = self.floor.cov.approach_poses(obj, start, self.floor.masks[room])
        if not poses:
            return None, 'no free approach to the object: too close to furniture'
        for q in poses:
            if self.reachable(*q):
                return q, ''
        return None, 'no way to it at the moment, something is in the way'

    def escape(self):
        """Short move out of a spot where Nav2 finds no path. True if the robot has moved."""
        p, cov = self.robot_pose(), self.floor.cov
        if p is None or cov is None:
            return False
        with self.floor.lock:
            q = cov.escape(p)
        if q is None:
            return False
        a = math.atan2(q[1] - p[1], q[0] - p[0]) - p[2]
        r = math.hypot(q[0] - p[0], q[1] - p[1])
        return self.move_rel(r * math.cos(a), r * math.sin(a))[0]

    def nav_goal(self, x, y, yaw, watch=None, patience=None, near=0.0):
        """Nav2 goal. watch(): polled on the way; truthy cancels the goal. patience: give up
        after so many recoveries (clear the maps, spin, back up, wait) instead of all that Nav2
        would try: for places that the robot does not have to reach.
        Now and then the controller stands still within 1 m of a goal although the way is free
        (3 of 54 short drives). After 4 s without movement
          near: a robot within this distance (m) of the goal only turns to `yaw` and has arrived
          otherwise it drives the rest itself, straight and slowly (last_metre).
        Returns (True | False | None, reason); None = stopped because of watch()."""
        if not self.nav.wait_for_server(timeout_sec=10.0):
            return False, 'Nav2 navigate_to_pose server not available'
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = yaw_quat(float(yaw))
        tries, still, rest = [0], Standstill(), [None]

        def on_feedback(m):
            tries[0] = m.feedback.number_of_recoveries

        def stands_near():
            p = self.robot_pose()
            if p is None or still(self.get_clock().now().nanoseconds * 1e-9, p) < 4.0:
                return False
            d = math.hypot(p[0] - x, p[1] - y)
            if d < near or (d < 1.0 and self.straight_way(p, x, y)):
                rest[0] = d
                return True
            still.ref = None                       # look again in 4 s
            return False

        def stop():
            return (patience is not None and tries[0] > patience) or \
                stands_near() or (watch is not None and watch())
        fut = self.nav.send_goal_async(g, feedback_callback=on_feedback)
        if not self.wait(fut, 15.0) or not fut.result().accepted:
            return False, ('goal rejected by Nav2 (its navigator is not active: the Nav2 '
                           'bring-up failed at start; stop the launch and start it again)')
        self.nav_goal_handle = fut.result()
        rfut = fut.result().get_result_async()
        try:
            done = self.wait(rfut, self.get_parameter('nav_timeout_s').value, estop=True,
                             watch=stop)
            if not done:
                fut.result().cancel_goal_async()
                self.wait(rfut, 3.0)
                self.stop()
                if rest[0] is not None and rest[0] < near:
                    self.rotate_by(wrap(yaw - self.robot_pose()[2]))
                    return True, f'standing {rest[0]:.2f} m beside the goal, near enough'
                if rest[0] is not None:
                    self.get_logger().info(f'standing still {rest[0]:.2f} m before the goal, '
                                           'driving the rest myself')
                    ok, why = self.last_metre(x, y, yaw)
                    return ok, f'last {rest[0]:.2f} m by fine motion: {why}'
                if patience is not None and tries[0] > patience:
                    return False, f'no way through after {tries[0]} recoveries'
                return (None, 'stopped: something came into view') if done is None else \
                    (False, 'navigation timed out')
        except EStop:
            fut.result().cancel_goal_async()
            raise
        finally:
            self.nav_goal_handle = None
        self.check_estop()
        status = rfut.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            return False, f'Nav2 returned status {status}'
        p = self.robot_pose()
        if p is None:
            return False, 'no map->base_footprint transform after navigation'
        err = math.hypot(p[0] - x, p[1] - y)
        if err > self.get_parameter('arrive_tolerance_m').value:
            return False, f'arrived {err:.2f} m from target (localisation estimate)'
        return True, f'arrived, estimated error {err:.2f} m'

    def straight_way(self, p, x, y, radius=0.33):
        """Is a straight move from the pose p to (x, y) free? Asks the map with everything that
        the lidar and the camera have found so far, and the present lidar scan."""
        cov, scan = self.floor.cov, self.scan
        if cov is None or scan is None:
            return False
        with self.floor.lock:
            if not cov.segment_clear(p[0], p[1], x, y, radius):
                return False
        try:
            t = self.tf.lookup_transform('base_footprint', scan.header.frame_id, Time()).transform
        except Exception:  # noqa: BLE001
            return False
        r = np.asarray(scan.ranges)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment + quat_yaw(t.rotation)
        k = np.isfinite(r)
        px, py = t.translation.x + r[k] * np.cos(a[k]), t.translation.y + r[k] * np.sin(a[k])
        d, b = math.hypot(x - p[0], y - p[1]), math.atan2(y - p[1], x - p[0]) - p[2]
        ahead, side = math.cos(b) * px + math.sin(b) * py, -math.sin(b) * px + math.cos(b) * py
        return not ((ahead > 0.0) & (ahead < d + radius) & (np.abs(side) < radius)).any()

    def last_metre(self, x, y, yaw):
        """Straight, slow move to a pose on the map that is less than 1 m away."""
        p, (ox, oy, oyaw) = self.robot_pose(), self.odom_pose()
        c, s = math.cos(oyaw - p[2]), math.sin(oyaw - p[2])                     # map -> odom
        dx, dy = x - p[0], y - p[1]
        return self.drive_to(ox + c * dx - s * dy, oy + s * dx + c * dy,
                             wrap(oyaw + yaw - p[2]), tol_xy=0.03, tol_yaw=0.05)

    def wait(self, fut, timeout, estop=False, watch=None):
        """True when `fut` is done, False on timeout, None when watch() became truthy."""
        limit = Deadline(self, timeout)
        while not fut.done():
            if estop:
                self.check_estop()
            if watch is not None and watch():
                return None
            if limit.over():
                return False
            time.sleep(0.05)
        return True

    # ------------------------------------------------------------------ manipulation
    def call(self, cli, req, op, timeout):
        """Service call that also accepts the result from /manipulation/status, because a
        service response was lost once (place succeeded, response never arrived)."""
        t0, limit = time.monotonic(), Deadline(self, timeout)
        fut = cli.call_async(req)
        while not limit.over():
            if fut.done():
                r = fut.result()
                return r.success, r.message
            for t, data in self.manip_status:
                if t > t0:
                    d = json.loads(data)
                    if d.get('op') == op:
                        return d['success'], d['message'] + ' (result via /manipulation/status)'
            time.sleep(0.05)
        return False, f'{op} timed out'

    def arm_pose(self, name):
        if self.arm_cli is None or not self.arm_cli.wait_for_service(timeout_sec=10.0):
            return False, 'manipulation server (/manipulation/arm_pose) not running'
        return self.call(self.arm_cli, SetArmPose.Request(name=name), 'arm_pose', 60.0)

    @staticmethod
    def refined_position(why):
        """(x, y) in the base frame if the grasp failed because the object is out of reach."""
        m = re.search(r'refined object at base \((-?[\d.]+), (-?[\d.]+)\)', why)
        return (float(m.group(1)), float(m.group(2))) if m else None

    def call_pick(self, oid, p, size, yaw=0.0, force=0.0):
        if self.pick_cli is None or not self.pick_cli.wait_for_service(timeout_sec=5.0):
            return False, 'manipulation server (/manipulation/pick) not running'
        req = PickObject.Request()
        req.object_id = oid
        req.object_pose = self.pose_stamped('odom', *p)
        o = req.object_pose.pose.orientation
        o.z, o.w = yaw_quat(float(yaw))
        req.object_size = Vector3(x=float(size[0]), y=float(size[1]), z=float(size[2]))
        req.grip_force = float(force)
        return self.call(self.pick_cli, req, 'pick', 150.0)

    def call_place(self, oid, pose):
        if self.place_cli is None or not self.place_cli.wait_for_service(timeout_sec=5.0):
            return False, 'manipulation server (/manipulation/place) not running'
        req = PlaceObject.Request()
        req.object_id = oid
        req.place_pose = pose
        return self.call(self.place_cli, req, 'place', 150.0)

    def pose_stamped(self, frame, x, y, z):
        p = PoseStamped()
        p.header.frame_id = frame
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
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
