#!/usr/bin/env python3
"""Manipulation server: physical top-down pick and place with the CAD arm (MoveIt 2).

Services
  /manipulation/pick      amr_interfaces/PickObject   object pose (any TF frame) + size
  /manipulation/place     amr_interfaces/PlaceObject  place pose (object centre), any frame
  /manipulation/release   std_srvs/Trigger          open the gripper where it is (the object
                                                    falls: only above a compartment)
  /manipulation/arm_pose  amr_interfaces/SetArmPose   tuck | look | scan | survey |
                                                    survey_far | over | over_left |
                                                    over_right | drop | candle

Pick - the object is never moved by anything but the gripper:
  1 open the gripper, move the TCP 0.12 m above the object, tool pointing down
  2 refine position and face yaw with the wrist camera (/detected_object_base)
  3 straight-line descent, force-controlled close (gripper_force_controller): contact
    is detected by the finger-pad contact sensors and the grip force is regulated to
    `grip_force` newtons, far below the 20 N the joints could apply
  4 no contact force before the fingers pass -6 mm = nothing between the fingers
  5 friction lift of 3 cm; the object is held if the measured grip force and the finger
    gap are unchanged after the lift (the simulator pose is only logged as evidence)
  6 carrying. Default (use_grasp_lock:=true): after the force-controlled grasp and the
    lift check have passed, the simulator grasp lock (a gz DetachableJoint between link6
    and the box) is added and the fingers are frozen at the grasp gap. Reason: carried by
    friction alone (use_grasp_lock:=false, 5 N per finger) the object was dropped in 1 of
    6 room-to-room carries on 2026-11-10 (it creeps down the pads while the base drives).
    Cost: Gazebo computes no finger-object contact for a locked box, so the grip force is
    measured during grasp and lift but NOT while carrying. MoveIt gets the box as an
    attached collision object in both modes.
  7 lift and tuck (gripper top-down beside J1, inside the footprint)
Objects of other shapes (waste): the size in the request decides how the hand is held.
  height  the palm is 21.5 mm above the pads, so the pads go as deep as the palm allows and no
          deeper than 4 mm above the floor (grasp_height)
  yaw     a side longer than 58 mm does not fit between the fingers: then only the short side
          can be gripped (grasp_yaw)
  force   from the request: light and fragile things are held more gently
Place: above the place point, straight-line descent, unlock (detach topic), open,
retreat, tuck, then check the box is at rest at the place height (simulator pose).
"""
import math
import os
import statistics
import subprocess
import threading
import time

import json

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped transforms)

from amr_demo import gz_truth
from amr_demo.arm_client import FINGERS, PLANNING_FRAME, ArmClient, make_pose, top_down_quat
from amr_demo.hand_room import HeightMap
from amr_demo.timing import Deadline, pause
from amr_interfaces.srv import PickObject, PlaceObject, SetArmPose

J1_XY = (0.125, 0.0)                  # arm base axis in base_footprint (CAD)
REACH = (0.155, 0.285)                # floor top-down reach from the J1 axis (MoveIt test)
NAMED = {                             # joint-space named poses (arm_joint1..6)
    'tuck': [math.pi / 2, 0.132, 1.314, 1.682, 0.0, 0.0],   # top-down, 0.16 m left of J1
    'look': [0.0, 0.0, 0.3, 1.445, 0.0, 0.0],               # wrist camera 0.56 m, 35 deg down
    'scan': [0.0, 0.0, 0.3, 1.044, 0.0, 0.0],               # same, 12 deg down: room scan
    # same camera views with the arm leaned back: nothing reaches past 0.28 m from the base
    # centre, inside the 0.29 m Nav2 radius, so the robot can drive while the camera looks
    'survey': [0.0, -0.45, 0.5, 1.695, 0.0, 0.0],           # camera 0.555 m, 35 deg down
    'survey_far': [0.0, -0.45, 0.5, 1.294, 0.0, 0.0],       # camera 0.617 m, 12 deg down
    # straight down on an object 0.345 m ahead of the base centre, camera 0.22 m high: a 5 cm
    # object is 95 pixels wide. The other two turn the hand by 90 deg to see it from its sides
    'over': [0.0, 0.7361, 0.7339, 1.6716, 0.0, 0.0],
    'over_left': [0.0, 0.7361, 0.7339, 1.6716, 0.0, math.pi / 2],
    'over_right': [0.0, 0.7361, 0.7339, 1.6716, 0.0, -math.pi / 2],
    # hand tilted 30 deg, TCP 0.30 m high and 0.365 m ahead: above a compartment. Straight down
    # the arm reaches only 0.19 m there (limit of J4)
    'drop': [0.0, 0.1135, 0.9413, 1.5633, 0.0, 0.0],
    'candle': [0.0] * 6,
}
OPEN, CLOSE = 0.014, -0.008           # finger targets (m): 68 mm opening / squeeze
PALM = 0.0215                         # palm above the TCP (m)
FINGERTIP = 0.012                     # fingertips below the TCP
WIDEST = 0.058                        # what fits between the open fingers, with 5 mm to spare
TOUCH = 4.0                           # N on a pad that stops the hand on its way down


def grasp_height(top):
    """TCP height for a top-down grasp of an object with its top at `top` (m above the floor):
    8 mm above its middle (as tested with the boxes), higher if the palm would touch it, and
    never with the fingertips on the floor."""
    return max(top / 2 + 0.008, top - PALM + 0.005, FINGERTIP + 0.004)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ManipulationServer(Node):
    def __init__(self):
        super().__init__('manipulation_server')
        rooms = os.path.join(get_package_share_directory('amr_demo'), 'config', 'rooms.yaml')
        self.declare_parameter('world_name', 'amr_building')
        self.declare_parameter('robot_model', 'amr')
        self.declare_parameter('rooms_file', rooms)
        self.declare_parameter('pregrasp_height', 0.12)
        self.declare_parameter('lift_check', 0.03)
        self.declare_parameter('use_grasp_lock', True)
        self.declare_parameter('debug_fix', False)
        self.declare_parameter('grip_force', 3.0)      # N per finger (80 g box: 0.4 N needed)
        self.world = self.get_parameter('world_name').value
        self.robot = self.get_parameter('robot_model').value
        with open(self.get_parameter('rooms_file').value) as fh:
            self.sem = yaml.safe_load(fh)
        cb = ReentrantCallbackGroup()
        self.arm = ArmClient(self)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.dets = []                      # (arrival monotonic, PoseStamped base_link)
        self.create_subscription(PoseStamped, '/detected_object_base', self.on_det, 10,
                                 callback_group=cb)
        self.around = None                  # HeightMap of the waste detector, odom frame
        self.create_subscription(OccupancyGrid, '/perception/surroundings', self.on_around, 1,
                                 callback_group=cb)
        self.create_subscription(Bool, '/estop', self.on_estop, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=cb)
        self.lock = threading.Lock()
        self.held = None                    # (object_id, detach_topic)
        self.n_grasps = 0
        # Every result is also published here: in e2e run 4 a 23 s place succeeded but its
        # service response never reached the executive (lost by the middleware).
        self.status_pub = self.create_publisher(
            String, '/manipulation/status',
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(PickObject, '/manipulation/pick', self.pick_cb, callback_group=cb)
        self.create_service(PlaceObject, '/manipulation/place', self.place_cb,
                            callback_group=cb)
        self.create_service(SetArmPose, '/manipulation/arm_pose', self.pose_cb,
                            callback_group=cb)
        self.create_service(Trigger, '/manipulation/release', self.release_cb,
                            callback_group=cb)
        self.get_logger().info('manipulation server ready')

    # ------------------------------------------------------------------ helpers
    def log(self, msg):
        self.get_logger().info(msg)

    def on_det(self, msg):
        self.dets.append((time.monotonic(), msg))
        self.dets = self.dets[-50:]

    def on_estop(self, m):
        """Stop the arm in the middle of a motion. The gripper keeps holding."""
        if m.data and not self.arm.stopped:
            self.arm.halt()
        self.arm.stopped = m.data

    def on_around(self, m):
        o = m.info.origin.position
        self.around = (Time.from_msg(m.header.stamp), HeightMap.from_bytes(m.data, o.x, o.y))

    def to_base(self, ps):
        ps = PoseStamped(header=ps.header, pose=ps.pose)
        ps.header.stamp = Time().to_msg()           # latest available transform
        return self.tf.transform(ps, PLANNING_FRAME, timeout=Duration(seconds=1.0))

    def camera_fix(self, settle=0.5, wait=10.0, n=5, period=math.pi / 2):
        """Median of wrist-camera detections from images taken after the arm stopped
        (image stamp, sim time), in base_footprint: (x, y, z, yaw). Directions repeat after
        `period`: 89 and -89 deg of a long object are neighbours, not opposites."""
        since = self.get_clock().now() + Duration(seconds=settle)
        limit = Deadline(self, wait)

        def fresh():
            return [m for (_, m) in self.dets if Time.from_msg(m.header.stamp) >= since]
        while not limit.over() and len(fresh()) < n:
            time.sleep(0.1)
        fresh = fresh()[-n:]
        pts = []
        for m in fresh:
            try:
                b = self.to_base(m)
            except Exception:  # noqa: BLE001
                continue
            a = yaw_of(b.pose.orientation)
            if pts:
                a = pts[0][3] + (a - pts[0][3] + period / 2) % period - period / 2
            pts.append((b.pose.position.x, b.pose.position.y, b.pose.position.z, a))
        if len(pts) < 2:        # with the Gazebo GUI on, the detector runs at ~1-2 Hz
            return None
        self.log('camera fix samples (x, y mm): ' + ' '.join(
            f'({p[0]*1000:.0f},{p[1]*1000:.0f})' for p in pts))
        if self.get_parameter('debug_fix').value:
            self.log('  stamps: ' + ' '.join(
                f'{m.header.stamp.sec + m.header.stamp.nanosec * 1e-9:.2f}' for m in fresh)
                + f'  now {self.get_clock().now().nanoseconds * 1e-9:.2f}')
            self.log('  joints: ' + ' '.join(f'{k[-1]}={v:.4f}' for k, v in
                                             sorted(self.arm.joints.items())))
            try:
                t = self.tf.lookup_transform(PLANNING_FRAME, 'link6', Time())
                tr = t.transform.translation
                self.log(f'  TF link6 in base: ({tr.x:.4f}, {tr.y:.4f}, {tr.z:.4f})')
            except Exception as e:  # noqa: BLE001
                self.log(f'  TF link6 failed: {e}')
            self.log('  gz link6: ' + ' '.join(self.gz('model', '-m', self.robot, '-l',
                                                       'link6', '-p').split()[-12:]))
        return tuple(statistics.median(p[i] for p in pts) for i in range(4))

    def gz(self, *args, timeout=30, tries=2):
        """Simulator command line tool (3 to 10 s per call when the computer is busy)."""
        for _ in range(tries):
            try:
                r = subprocess.run(['gz', *args], capture_output=True, text=True, timeout=timeout)
                return r.stdout + r.stderr
            except subprocess.TimeoutExpired:
                self.get_logger().warn(f'gz {" ".join(args[:3])} timed out')
        return ''

    def gz_poses(self):
        """{model: (x, y, z, yaw, id)} of everything that can move in the simulator."""
        return gz_truth.poses(self.world)

    def gz_pose(self, model):
        """Simulator ground truth (verification only, never used to plan motion)."""
        p = self.gz_poses().get(model)
        return p and p[:3]

    def resolve_held_model(self, oid):
        """Which Gazebo model is between the fingers? SIMULATION PLUMBING, not perception:
        the grasp lock (DetachableJoint) and the lift check need the simulator's name for
        the thing the gripper already closed on. The object was found, approached and
        grasped from camera data alone; here the TCP position (simulator robot pose + TF)
        is matched to the nearest graspable model. On hardware this step does not exist."""
        poses = self.gz_poses()
        robot = poses.get(self.robot)
        if robot is None:
            return None, 'no simulator pose for the robot'
        try:
            t = self.tf.lookup_transform(PLANNING_FRAME, 'tcp', Time(),
                                         timeout=Duration(seconds=1.0))
        except Exception as e:  # noqa: BLE001
            return None, f'no TF {PLANNING_FRAME}->tcp: {e}'
        bx, by = t.transform.translation.x, t.transform.translation.y
        rx, ry, _, ryaw, _ = robot
        wx = rx + bx * math.cos(ryaw) - by * math.sin(ryaw)
        wy = ry + bx * math.sin(ryaw) + by * math.cos(ryaw)
        colour = oid.split('_')[0]
        objs = self.sem.get('objects', {})
        cands = [o['gz_name'] for o in objs.values() if o.get('colour') == colour] or \
                [o['gz_name'] for o in objs.values()] + list(self.sem.get('waste_items') or {})
        best = None
        for name in cands:
            p = poses.get(name)
            if p is None:
                continue
            d = math.hypot(p[0] - wx, p[1] - wy)
            if best is None or d < best[1]:
                best = (name, d)
        if best is None or best[1] > 0.05:
            return None, (f'no graspable model within 5 cm of the TCP '
                          f'(nearest: {best[0]} at {best[1]:.3f} m)' if best else
                          'no graspable models in the simulator')
        return best[0], f'{best[0]} is {best[1]*1000:.0f} mm from the TCP'

    def gz_lock(self, model):
        robot = self.gz_poses().get(self.robot)
        if not robot or not robot[4]:
            return None, 'robot model id not found'
        self.n_grasps += 1
        base = f'/{self.robot}/grasp_{self.n_grasps}'
        inner = (f'<parent_link>link6</parent_link><child_model>{model}</child_model>'
                 f'<child_link>link</child_link><detach_topic>{base}/detach</detach_topic>'
                 f'<attach_topic>{base}/attach</attach_topic>'
                 f'<output_topic>{base}/state</output_topic>')
        req = (f'entity: {{id: {robot[4]} type: MODEL}} plugins: {{name: '
               f'"gz::sim::systems::DetachableJoint" filename: '
               f'"gz-sim-detachable-joint-system" innerxml: "{inner}"}}')
        out = self.gz('service', '-s', f'/world/{self.world}/entity/system/add',
                      '--reqtype', 'gz.msgs.EntityPlugin_V', '--reptype', 'gz.msgs.Boolean',
                      '--timeout', '5000', '--req', req)
        if 'data: true' not in out:
            return None, f'system/add failed: {out.strip()[:160]}'
        return f'{base}/detach', 'locked'

    def gz_unlock(self, topic, repeats=3):
        # a one-shot `gz topic -p` can be lost when the machine is loaded (Gazebo GUI on:
        # e2e run 9 carried the box back to the tuck pose), so publish it a few times
        for _ in range(repeats):
            self.gz('topic', '-t', topic, '-m', 'gz.msgs.Empty', '-p', 'unused: true')
            time.sleep(0.3)

    def fingers(self):
        return [self.arm.joints.get(f, float('nan')) for f in FINGERS]

    # ------------------------------------------------------------------ services
    def pose_cb(self, req, res):
        with self.lock:
            q = NAMED.get(req.name)
            if q is None:
                res.success, res.message = False, f'unknown pose {req.name!r}; {list(NAMED)}'
                return res
            ok, msg = self.arm.move_joints(q, vel=0.5)
            res.success, res.message = bool(ok), str(msg)
            self.report('arm_pose', res)
            return res

    def pick_cb(self, req, res):
        with self.lock:
            ok, msg = self.pick(req)
        # bool()/str(): numpy.bool_ (from tf2 numpy maths) passes the Python setter but
        # aborts the C conversion of the response (this killed the server in e2e run 5)
        res.success, res.message = bool(ok), str(msg)
        self.log(f'PICK -> {res.success}: {res.message}')
        self.report('pick', res)
        return res

    def place_cb(self, req, res):
        with self.lock:
            ok, msg = self.place(req)
        res.success, res.message = bool(ok), str(msg)
        self.log(f'PLACE -> {res.success}: {res.message}')
        self.report('place', res)
        return res

    def report(self, op, res):
        self.status_pub.publish(String(data=json.dumps(
            {'op': op, 'success': bool(res.success), 'message': res.message})))

    # ------------------------------------------------------------------ pick
    def grasp_yaw(self, x, y, box_yaw, long_side=0.0):
        """Fingers must close on two opposite faces: gripper yaw = box yaw + k*90 deg,
        choose k closest to the radial direction (smallest wrist rotation). An object whose
        longer side (direction box_yaw) does not fit between the fingers: k*180 deg."""
        radial = math.atan2(y - J1_XY[1], x - J1_XY[0])
        step = math.pi if long_side > WIDEST else math.pi / 2
        best = min((box_yaw + k * step for k in range(-4, 5)),
                   key=lambda a: abs(math.atan2(math.sin(a - radial), math.cos(a - radial))))
        return math.atan2(math.sin(best), math.cos(best))

    def side_with_room(self, x, y, yaw, size, zg):
        """Grasp direction (rad) with room for fingers and palm: `yaw`, or 90 deg to it if the
        object fits that way too. (None, reason) if something is in the way on both."""
        if self.around is None or \
                self.get_clock().now() - self.around[0] > Duration(seconds=60.0):
            return yaw, ''                  # no height map (missions by colour): feel the way down
        try:
            t = self.tf.lookup_transform('odom', PLANNING_FRAME, Time()).transform
        except Exception:  # noqa: BLE001
            return yaw, ''
        a, m = yaw_of(t.rotation), self.around[1]
        ox = t.translation.x + math.cos(a) * x - math.sin(a) * y
        oy = t.translation.y + math.sin(a) * x + math.cos(a) * y
        if math.hypot(ox - m.x, oy - m.y) > 0.05:
            return yaw, ''                  # it shows another object
        high = 0.0
        for turn in ((0.0,) if size[0] > WIDEST else (0.0, math.pi / 2, -math.pi / 2)):
            h = m.in_the_way(ox, oy, a + yaw + turn, size[1] if size[0] > WIDEST else size[0],
                             zg - FINGERTIP, zg + PALM - 0.003)
            if h == 0.0:
                return yaw + turn, ('hand turned by 90 deg, something stands beside the object'
                                    if turn else '')
            high = max(high, h)
        return None, f'no room for the hand: something {high * 1000:.0f} mm high is beside it'

    def pick(self, req):
        if self.held:
            return False, f'already holding {self.held[0]}'
        if not self.arm.wait_ready(10):
            return False, 'MoveIt / joint states not ready'
        oid, size = req.object_id, (req.object_size.x, req.object_size.y, req.object_size.z)
        try:
            b = self.to_base(req.object_pose)
        except Exception as e:  # noqa: BLE001
            return False, f'cannot transform object pose to {PLANNING_FRAME}: {e}'
        x, y = b.pose.position.x, b.pose.position.y
        zc = max(b.pose.position.z - size[2] / 2, size[2] / 2)   # detection sees the top
        r = math.hypot(x - J1_XY[0], y - J1_XY[1])
        self.log(f'pick {oid}: estimate ({x:.3f}, {y:.3f}, {zc:.3f}) base, R={r:.3f}, size '
                 + ' x '.join(f'{v * 1000:.0f}' for v in size) + ' mm')
        if not REACH[0] <= r <= REACH[1]:
            return False, f'object {r:.3f} m from J1, outside reach {REACH}; move the base'
        if min(size[0], size[1]) > WIDEST:
            return False, (f'too wide for the gripper: {min(size[0], size[1]) * 1000:.0f} mm, '
                           f'{WIDEST * 1000:.0f} mm is the limit')
        h = max(self.get_parameter('pregrasp_height').value, 2 * zc + 0.065)
        obj_yaw = yaw_of(b.pose.orientation) if size[0] > WIDEST else 0.0
        yaw = self.grasp_yaw(x, y, obj_yaw, size[0])
        self.arm.gripper(OPEN, settle=1.0)
        ok, why = self.arm.move_pose(make_pose(x, y, h, top_down_quat(yaw)))
        if not ok:
            return False, f'pre-grasp motion failed: {why}'
        # 2 camera refinement from directly above, repeated until it stops moving the
        #   target (visual servoing: each fix is taken in nearly the final arm pose, so
        #   arm-pose-dependent errors cancel instead of adding up)
        note, moved = 'no camera fix (using the estimate)', []
        for it in range(3):
            fix = self.camera_fix(period=math.pi if size[0] > WIDEST else math.pi / 2)
            if fix is None:
                break
            fx, fy, fz, fyaw = fix
            d = math.hypot(fx - x, fy - y)
            self.log(f'camera fix {it + 1}: ({fx:.3f}, {fy:.3f}, {fz:.3f}) base, '
                     f'{d*1000:.0f} mm from the current target ({x:.3f}, {y:.3f})')
            if d >= 0.25:
                note = f'camera fix {d:.2f} m away from the estimate - ignored'
                break
            moved.append(d * 1000)
            x, y = fx, fy            # the view from above is the best measurement we have
            zc = max(fz - size[2] / 2, size[2] / 2)
            obj_yaw = fyaw
            yaw = self.grasp_yaw(x, y, fyaw, size[0])
            note = ('camera fix moved the target ' + ' + '.join(f'{m:.0f}' for m in moved)
                    + f' mm, face yaw {math.degrees(fyaw):.0f} deg')
            r = math.hypot(x - J1_XY[0], y - J1_XY[1])
            if not REACH[0] <= r <= REACH[1]:
                self.arm.move_joints(NAMED['look'], vel=0.5)
                return False, (f'refined object at base ({x:.3f}, {y:.3f}) R={r:.3f} outside '
                               f'reach {REACH}; move the base')
            if it > 0 and d < 0.004:
                break                # converged: no need to move again
            ok, why = self.arm.move_pose(make_pose(x, y, h, top_down_quat(yaw)))
            if not ok:
                return False, f'aligned pre-grasp failed: {why}'
        self.log(note)
        zg = zc - size[2] / 2 + grasp_height(size[2])
        side, why = self.side_with_room(x, y, yaw, size, zg)
        if side is None:
            self.arm.move_joints(NAMED['look'], vel=0.5)
            return False, why
        if side != yaw:
            self.log(why)
            note, yaw = f'{note}, {why}', side
            ok, why = self.arm.move_pose(make_pose(x, y, h, top_down_quat(yaw)))
            if not ok:
                return False, f'turning the hand failed: {why}'
        q = top_down_quat(yaw)
        ok, frac = self.arm.move_line([make_pose(x, y, zg, q)], vel=0.1, max_force=TOUCH)
        if not ok:
            self.arm.move_line([make_pose(x, y, h, q)])
            return False, ('a finger came down on something, stopped' if frac < 0 else
                           f'descent blocked (cartesian fraction {frac:.2f})')
        # 3-4 close and check contact
        want_f = req.grip_force if req.grip_force > 0 else self.get_parameter('grip_force').value
        g_ok, g_msg, g_force, width = self.arm.grasp(want_f)
        if not g_ok:
            self.arm.gripper(OPEN, settle=1.0)
            self.arm.move_line([make_pose(x, y, h, q)])
            return False, f'grasp missed: {g_msg}'
        self.log(f'grip: {g_msg}')
        use_lock = self.get_parameter('use_grasp_lock').value
        model, why = self.resolve_held_model(oid)    # test evidence (and the lock's target)
        self.log(f'simulator model in the gripper: {why}')
        if model is None and use_lock:
            self.arm.gripper(OPEN, settle=1.0)
            self.arm.move_line([make_pose(x, y, h, q)])
            return False, f'grasp check failed: {why}'
        # 5 friction lift
        gz0 = self.gz_pose(model) if model else None
        ok, frac = self.arm.move_line([make_pose(x, y, zg + self.get_parameter('lift_check').value, q)],
                                      vel=0.05)
        pause(self, 0.5)
        gz1 = self.gz_pose(model) if model else None
        rise = (gz1[2] - gz0[2]) if (gz0 and gz1) else float('nan')
        st = self.arm.grip_status()
        held = st is not None and min(st[0], st[1]) > 0.5 * want_f and abs(st[2] - width) < 3.0
        self.log(f'lift check: grip force {st[0]:.2f}/{st[1]:.2f} N, gap {st[2]:.1f} mm '
                 f'(was {width:.1f}) -> {"held" if held else "LOST"}; simulator: box rose '
                 f'{rise*1000:.0f} mm' if st else 'lift check: no gripper status')
        if not ok or not held:
            self.arm.gripper(OPEN, settle=1.0)
            self.arm.move_line([make_pose(x, y, h, q)])
            return False, (f'friction lift failed: grip force '
                           f'{(st[0] if st else 0):.2f}/{(st[1] if st else 0):.2f} N after the '
                           f'lift, simulator rise {rise*1000:.0f} mm (lift ok={ok})')
        g_force = (st[0], st[1])
        # 6 carry: friction at the regulated grip force (or the optional simulator lock)
        topic = None
        if use_lock:
            self.arm.grip_hold()     # fingers stay at the grasp gap (no contact when locked)
            topic, why = self.gz_lock(model)
            if topic is None:
                self.arm.gripper(OPEN, settle=1.0)
                return False, f'grasp lock failed: {why}'
        self.held = (oid, topic, model)
        turned = abs(math.sin(yaw - obj_yaw)) > 0.7      # fingers on the shorter pair of sides
        self.arm.attach_box(oid, (size[1], size[0], size[2]) if turned else size,
                            below=zg - zc)
        ok, frac = self.arm.move_line([make_pose(x, y, h, q)], vel=0.1)
        ok2, why2 = self.arm.move_joints(NAMED['tuck'], vel=0.4)
        pause(self, 0.5)
        st = self.arm.grip_status()
        gz2 = self.gz_pose(model) if model else None
        carried = f'{gz2[2]:.3f}' if gz2 else '?'
        if not use_lock and (st is None or min(st[0], st[1]) < 0.5 * want_f
                             or abs(st[2] - width) > 3.0):
            self.held = None
            self.arm.detach_box(oid)
            self.arm.remove(oid)
            self.arm.gripper(OPEN, settle=1.0)
            return False, (f'object lost while moving to the carry pose: grip force '
                           f'{(st[0] if st else 0):.2f}/{(st[1] if st else 0):.2f} N, '
                           f'simulator z={carried}')
        if not use_lock and st:
            g_force = (st[0], st[1])
        return ok2, (f'{oid} [{model}] grasped ({note}); finger gap {width:.1f} mm, grip force '
                     f'{g_force[0]:.1f}/{g_force[1]:.1f} N measured '
                     f'{"after the lift" if use_lock else "in the carry pose"} (target '
                     f'{want_f:.1f} N, safe limit 6 N), friction lift {rise*1000:.0f} mm, '
                     f'{"then simulator lock for the carry" if use_lock else "held by friction"}'
                     f'; carried at z={carried} m' + ('' if ok2 else f'; tuck failed: {why2}'))

    # ------------------------------------------------------------------ place
    def add_surfaces(self):
        ids = []
        for sid, s in self.sem.get('surfaces', {}).items():
            cx, cy, top = s['top_centre']
            lx, ly = s['size']
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.pose.position.x, p.pose.position.y, p.pose.position.z = cx, cy, top - 0.02
            p.pose.orientation.w = 1.0
            try:
                b = self.to_base(p)
            except Exception:  # noqa: BLE001
                continue
            pos = b.pose.position
            self.arm.add_box(f'surface_{sid}', (pos.x, pos.y, pos.z), (lx, ly, 0.04))
            ids.append(f'surface_{sid}')
        return ids

    def place(self, req):
        if not self.held or self.held[0] != req.object_id:
            return False, f'not holding {req.object_id}'
        oid, topic, model = self.held
        try:
            b = self.to_base(req.place_pose)
        except Exception as e:  # noqa: BLE001
            return False, f'cannot transform place pose: {e}'
        place_base = b
        x, y, zc = b.pose.position.x, b.pose.position.y, b.pose.position.z
        r = math.hypot(x - J1_XY[0], y - J1_XY[1])
        self.log(f'place {oid}: ({x:.3f}, {y:.3f}, {zc:.3f}) base, R={r:.3f}')
        lo, hi = (0.15, 0.24) if zc > 0.08 else REACH      # table height / floor
        if not lo <= r <= hi:
            return False, f'place point {r:.3f} m from J1; reachable {lo}-{hi} at z={zc:.2f}'
        surfaces = self.add_surfaces()
        q = top_down_quat(self.grasp_yaw(x, y, 0.0))
        # top-down reach at table height ends near TCP z 0.21 (J4 limit): stay just below
        ok, why = self.arm.move_pose(make_pose(x, y, min(zc + 0.045, 0.21), q))
        if not ok:
            for s in surfaces:
                self.arm.remove(s)
            return False, f'pre-place motion failed: {why}'
        st = self.arm.grip_status()
        if topic is None and (st is None or min(st[0], st[1]) < 0.3):
            self.held = None
            self.arm.detach_box(oid)
            self.arm.remove(oid)
            return False, ('the object is no longer in the gripper (no grip force before '
                           'placing): it was dropped on the way')
        # stop 2 mm above the surface: pressing the object into it (the old 1 mm
        # over-travel) loaded the pads far above the grip force
        down = 0.010
        ok, frac = self.arm.move_line([make_pose(x, y, zc + down, q)], vel=0.05)
        if not ok:
            return False, f'place descent blocked (fraction {frac:.2f})'
        if topic:
            self.gz_unlock(topic)
        self.arm.gripper(OPEN, settle=1.5)
        # released? lift 15 mm and check the grip force is gone (and, with the simulator
        # lock, that the box stayed down; if not, detach again)
        released = False
        for k in range(4):
            gz_a = self.gz_pose(model) if model else None
            self.arm.move_line([make_pose(x, y, zc + 0.022, q)], vel=0.05)
            pause(self, 0.3)
            gz_b = self.gz_pose(model) if model else None
            st = self.arm.grip_status()
            free = st is not None and max(st[0], st[1]) < 0.3
            stayed = (gz_b[2] - gz_a[2] < 0.005) if (gz_a and gz_b) else free
            if stayed and (free or topic):
                released = True
                break
            self.log(f'object still in the gripper (try {k + 1}); releasing again')
            self.arm.move_line([make_pose(x, y, zc + down, q)], vel=0.05)
            if topic:
                self.gz_unlock(topic)
            self.arm.gripper(OPEN, settle=1.5)
        if not released:
            return False, 'could not release the object'
        self.held = None
        self.arm.detach_box(oid)
        self.arm.remove(oid)
        self.arm.move_line([make_pose(x, y, min(zc + 0.04, 0.205), q)], vel=0.1)
        for s in surfaces:
            self.arm.remove(s)
        ok2, why2 = self.arm.move_joints(NAMED['tuck'], vel=0.4)
        pause(self, 1.0)
        gzp = self.gz_pose(model) if model else None
        if gzp is None:      # hardware-like case: the executive verifies with the camera
            return True, f'{oid} released' + ('' if ok2 else f'; tuck failed: {why2}')
        want = PoseStamped()
        want.header.frame_id = PLANNING_FRAME
        want.pose = place_base.pose            # requested point, as seen before releasing
        try:
            want = self.tf.transform(want, 'map', timeout=Duration(seconds=1.0))
            err = math.hypot(gzp[0] - want.pose.position.x, gzp[1] - want.pose.position.y)
            err_s = f', {err*1000:.0f} mm from the requested point'
            resting = bool(abs(gzp[2] - want.pose.position.z) < 0.015)
        except Exception:  # noqa: BLE001
            err_s, resting = ' (no map TF to compare)', True
        return resting, (f'{oid} [{model}] released; simulator pose ({gzp[0]:.3f}, {gzp[1]:.3f}, '
                         f'{gzp[2]:.3f}){err_s}' + ('' if ok2 else f'; tuck failed: {why2}'))


    # ------------------------------------------------------------------ release
    def release_cb(self, _req, res):
        with self.lock:
            ok, msg = self.release()
        res.success, res.message = bool(ok), str(msg)
        self.log(f'RELEASE -> {res.success}: {res.message}')
        self.report('release', res)
        return res

    def release(self):
        """Let go in the present arm pose, e.g. `drop` above a compartment."""
        if not self.held:
            return False, 'not holding anything'
        oid, topic, model = self.held
        z0 = self.gz_pose(model) if model else None
        free = False
        for k in range(4):
            if topic:
                self.gz_unlock(topic)
            self.arm.gripper(OPEN, settle=1.5)
            st = self.arm.grip_status()
            z1 = self.gz_pose(model) if model else None
            fell = (z0[2] - z1[2] > 0.05) if (z0 and z1) else True
            free = st is not None and max(st[0], st[1]) < 0.3 and fell
            if free:
                break
            self.log(f'object still in the gripper (try {k + 1}); releasing again')
        if not free:
            return False, 'could not release the object'
        self.held = None
        self.arm.detach_box(oid)
        self.arm.remove(oid)
        return True, (f'{oid} [{model}] released'
                      + (f'; simulator: fell from z={z0[2]:.2f} to ({z1[0]:.2f}, {z1[1]:.2f}, '
                         f'{z1[2]:.2f})' if z0 and z1 else ''))


def main():
    rclpy.init()
    node = ManipulationServer()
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
