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

pick_and_place:
  PARSING -> NAV_TO_SOURCE -> SEARCH (wrist camera, look pose, base turns)
  -> APPROACH_OBJECT (face it, close in, translate so it sits 0.345 m ahead)
  -> PICK (camera-refined top-down grasp) -> NAV_TO_DESTINATION
  -> APPROACH_SURFACE (lidar fit of the table edge: align, centre, close in)
  -> PLACE -> VERIFY (back off, camera sees the box on the table) -> DONE
The object's true pose is never used: the room comes from the command, the position
from the camera. Furniture (the table) comes from the building plan, like the map.
Any failure stops the sequence and reports where and why (no silent success).
"""
import json
import math
import os
import re
import statistics
import threading
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist, Vector3
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped for Buffer.transform)
from visualization_msgs.msg import Marker, MarkerArray

from amr_demo.task_parser import ParseError, parse

try:
    from amr_interfaces.action import ExecuteTask
    from amr_interfaces.srv import PickObject, PlaceObject, SetArmPose
except ImportError:  # interfaces not built yet
    ExecuteTask = PickObject = PlaceObject = SetArmPose = None

GRASP_STANDOFF = 0.345    # base_footprint -> object centre for a grasp (J1 + 0.22 m)
LOOK_RANGE = (0.70, 1.0)  # object distance band where the look-pose camera sees it well
EDGE_STOP = 0.265         # base_footprint -> table edge when placing (chassis front 0.235);
                          # +0.06 inset puts the box at J1 + 0.20 m, inside the top-down reach


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MissionExecutive(Node):
    def __init__(self):
        super().__init__('mission_executive')
        default_rooms = os.path.join(get_package_share_directory('amr_demo'), 'config',
                                     'rooms.yaml')
        self.declare_parameter('rooms_file', default_rooms)
        self.declare_parameter('nav_timeout_s', 240.0)
        self.declare_parameter('arrive_tolerance_m', 0.35)
        with open(self.get_parameter('rooms_file').value) as fh:
            self.sem = yaml.safe_load(fh)
        self.cb = ReentrantCallbackGroup()
        self.busy = threading.Lock()

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb)
        mk = (lambda t, n: self.create_client(t, n, callback_group=self.cb) if t else None)
        self.pick_cli = mk(PickObject, '/manipulation/pick')
        self.place_cli = mk(PlaceObject, '/manipulation/place')
        self.arm_cli = mk(SetArmPose, '/manipulation/arm_pose')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)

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
        res.success, res.message, res.task_json = bool(ok), str(msg), json.dumps(task or {})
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
        t_start = time.monotonic()

        def step(state, detail):
            self.status(state, f'{detail}  (t+{time.monotonic() - t_start:.0f}s)')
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
            step('NAVIGATING', f'to Room {r}')
            ok, why = self.go(*self.sem['rooms'][r]['nav_goal'], step=step)
            step('DONE' if ok else 'FAILED', f'Room {r}: {why}')
            return ok, why, task

        def fail(where, why):
            step('FAILED', f'{where}: {why}')
            return False, f'{where}: {why}', task

        oid = task['object']
        obj = self.sem['objects'][oid]
        surf = self.sem['surfaces'][task['surface']]
        src = task['source_room']

        ok, why = self.arm_pose('tuck')
        if not ok:
            return fail('ARM', f'tuck failed: {why}')
        step('NAV_TO_SOURCE', f'Room {src}')
        ok, why = self.go(*self.sem['rooms'][src]['nav_goal'], step=step)
        if not ok:
            return fail('NAV_TO_SOURCE', why)

        need_search, attempts = True, 0
        while True:
            if need_search:
                step('SEARCH', f'looking for the {obj["colour"]} {obj["type"]} in Room {src}')
                det = self.search(src)
                if det is None:
                    return fail('SEARCH', f'no {obj["colour"]} object seen in Room {src}')
                step('FOUND', f'camera: {oid} at ({det[0]:.2f}, {det[1]:.2f}) odom, '
                              f'{self.distance_to(det):.2f} m away')
                step('APPROACH_OBJECT', 'face it, close in, line up for the grasp')
                ok, why, det = self.approach_object(det, obj['size'][0])
                if not ok:
                    return fail('APPROACH_OBJECT', why)
            attempts += 1
            step('PICK', f'{oid} at ({det[0]:.3f}, {det[1]:.3f}) odom (attempt {attempts})')
            ok, why = self.call_pick(oid, det, obj['size'])
            if ok:
                step('PICKED', why)
                break
            if attempts >= 4:
                return fail('PICK', why)
            step('PICK_RETRY', why)
            m = re.search(r'refined object at base \((-?[\d.]+), (-?[\d.]+)\)', why)
            if m:
                # the wrist camera saw the box from above: shift the base by the error
                bx, by = float(m.group(1)), float(m.group(2))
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

        step('NAV_TO_DESTINATION', f'Room {task["destination_room"]}, {task["surface"]}')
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
        step('PLACE', f'{oid} on {task["surface"]}, 6 cm inside the edge')
        ok, why = self.call_place(oid, place)
        if not ok:
            return fail('PLACE', why)
        step('PLACED', why)

        step('VERIFY', 'backing off and looking at the table')
        self.move_rel(-0.35, 0.0)
        ok_v, why_v = self.verify_on_surface(surf, obj)
        self.arm_pose('tuck')
        if not ok_v:
            return fail('VERIFY', why_v)
        msg = (f'{oid} placed on {task["surface"]} in Room {task["destination_room"]}; '
               f'{why_v}; total {time.monotonic() - t_start:.0f} s')
        step('DONE', msg)
        return True, msg, task

    # ------------------------------------------------------------------ perception
    def on_detection(self, msg):
        self.dets.append((time.monotonic(), msg))
        self.dets = self.dets[-60:]

    def detect(self, settle=0.5, wait=10.0, n=5):
        """Median of camera detections (odom frame) from images taken after the robot
        stopped (image stamp, sim time), or None."""
        since = self.get_clock().now() + Duration(seconds=settle)
        t0 = time.monotonic()

        def fresh():
            return [m for _, m in self.dets if Time.from_msg(m.header.stamp) >= since]
        while time.monotonic() - t0 < wait and len(fresh()) < n:
            time.sleep(0.1)
        pts = [(m.pose.position.x, m.pose.position.y, m.pose.position.z) for m in fresh()][-n:]
        if len(pts) < 3:
            return None
        return tuple(statistics.median(p[i] for p in pts) for i in range(3))

    def search(self, room):
        ok, why = self.arm_pose('look')
        if not ok:
            self.status('SEARCH', f'look pose failed: {why}')
            return None
        x0, y0, yaw0 = self.odom_pose()
        for off in (0.0, 0.6, -0.6, 1.2, -1.2):
            if off:
                self.drive_to(x0, y0, wrap(yaw0 + off), tol_xy=0.03, tol_yaw=0.03)
            d = self.detect()
            if d is not None:
                return d
        return None

    def distance_to(self, p):
        x, y, _ = self.odom_pose()
        return math.hypot(p[0] - x, p[1] - y)

    def approach_object(self, det, size):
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

    def approach_surface(self):
        e = self.measure_edge()
        if e is None:
            return False, 'no table edge in the lidar scan ahead'
        a, b, yc, w, n = e
        self.rotate_by(-math.atan(b))                    # make the edge square to the robot
        e = self.measure_edge()
        if e is None:
            return False, 'lost the table edge after aligning'
        a, b, yc, w, n = e
        if not 0.5 < w < 1.0:
            return False, f'edge width {w:.2f} m does not look like the table (0.8 m)'
        ok, why = self.move_rel(a - EDGE_STOP, yc)
        if not ok:
            return False, why
        return True, (f'edge {a:.3f} m ahead, slope {math.degrees(math.atan(b)):.1f} deg, '
                      f'width {w:.2f} m ({n} points); moved {a - EDGE_STOP:.3f} m forward, '
                      f'{yc:+.3f} m sideways')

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
        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < timeout:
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

    def go(self, x, y, yaw, step=None):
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
            if step:
                step('NAVIGATING', f'{what} ({lx:.1f}, {ly:.1f})')
            ok, why = self.navigate(lx, ly, lyaw)
            if not ok:
                return False, f'{what}: {why}'
        return True, why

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
            return False, 'no map->base_footprint transform after navigation'
        err = math.hypot(p[0] - x, p[1] - y)
        if err > self.get_parameter('arrive_tolerance_m').value:
            return False, f'arrived {err:.2f} m from target (localisation estimate)'
        return True, f'arrived, estimated error {err:.2f} m'

    @staticmethod
    def wait(fut, timeout):
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                return False
            time.sleep(0.05)
        return True

    # ------------------------------------------------------------------ manipulation
    def call(self, cli, req, op, timeout):
        """Service call that also accepts the result from /manipulation/status, because a
        service response was lost once (place succeeded, response never arrived)."""
        t0 = time.monotonic()
        fut = cli.call_async(req)
        while time.monotonic() - t0 < timeout:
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

    def call_pick(self, oid, p, size):
        if self.pick_cli is None or not self.pick_cli.wait_for_service(timeout_sec=5.0):
            return False, 'manipulation server (/manipulation/pick) not running'
        req = PickObject.Request()
        req.object_id = oid
        req.object_pose = self.pose_stamped('odom', *p)
        req.object_size = Vector3(x=float(size[0]), y=float(size[1]), z=float(size[2]))
        return self.call(self.pick_cli, req, 'pick', 240.0)

    def call_place(self, oid, pose):
        if self.place_cli is None or not self.place_cli.wait_for_service(timeout_sec=5.0):
            return False, 'manipulation server (/manipulation/place) not running'
        req = PlaceObject.Request()
        req.object_id = oid
        req.place_pose = pose
        return self.call(self.place_cli, req, 'place', 240.0)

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
