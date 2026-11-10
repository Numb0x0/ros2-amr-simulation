#!/usr/bin/env python3
"""Manipulation server: physical top-down pick and place with the CAD arm (MoveIt 2).

Services
  /manipulation/pick      amr_interfaces/PickObject   object pose (any TF frame) + size
  /manipulation/place     amr_interfaces/PlaceObject  place pose (object centre), any frame
  /manipulation/arm_pose  amr_interfaces/SetArmPose   tuck | look | candle

Pick - the object is never moved by anything but the gripper:
  1 open the gripper, move the TCP 0.12 m above the object, tool pointing down
  2 refine position and face yaw with the wrist camera (/detected_object_base)
  3 straight-line descent, close the fingers (effort-limited position control, 20 N)
  4 contact check from the finger joints: an empty gripper closes to -8 mm per finger,
    a 40 mm box stops them near 0
  5 friction lift of 3 cm, then check the box rose with the gripper (simulator pose)
  6 only after 4 and 5 pass, lock the grasp: a gz DetachableJoint system is added to the
    robot at run time between link6 and the box, at the pose the fingers hold it
    (the plugin attaches when it is loaded, so it cannot be in the URDF). MoveIt gets the
    box as an attached collision object.
  7 lift and tuck (gripper top-down beside J1, inside the footprint)
Place: above the place point, straight-line descent, unlock (detach topic), open,
retreat, tuck, then check the box is at rest at the place height (simulator pose).
"""
import math
import os
import re
import statistics
import subprocess
import threading
import time

import json

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped transforms)

from amr_demo.arm_client import FINGERS, PLANNING_FRAME, ArmClient, make_pose, top_down_quat
from amr_interfaces.srv import PickObject, PlaceObject, SetArmPose

J1_XY = (0.125, 0.0)                  # arm base axis in base_footprint (CAD)
REACH = (0.155, 0.285)                # floor top-down reach from the J1 axis (MoveIt test)
NAMED = {                             # joint-space named poses (arm_joint1..6)
    'tuck': [math.pi / 2, 0.132, 1.314, 1.682, 0.0, 0.0],   # top-down, 0.16 m left of J1
    'look': [0.0, 0.0, 0.3, 1.445, 0.0, 0.0],               # wrist camera 0.56 m, 35 deg down
    'candle': [0.0] * 6,
}
OPEN, CLOSE = 0.012, -0.008           # finger targets (m): 64 mm opening / squeeze
EMPTY_BELOW = -0.005                  # a finger below this after closing touched nothing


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
        self.declare_parameter('grasp_above_centre', 0.008)
        self.declare_parameter('lift_check', 0.03)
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
        self.get_logger().info('manipulation server ready')

    # ------------------------------------------------------------------ helpers
    def log(self, msg):
        self.get_logger().info(msg)

    def on_det(self, msg):
        self.dets.append((time.monotonic(), msg))
        self.dets = self.dets[-50:]

    def to_base(self, ps):
        ps = PoseStamped(header=ps.header, pose=ps.pose)
        ps.header.stamp = Time().to_msg()           # latest available transform
        return self.tf.transform(ps, PLANNING_FRAME, timeout=Duration(seconds=1.0))

    def camera_fix(self, settle=0.5, wait=10.0, n=5):
        """Median of wrist-camera detections from images taken after the arm stopped
        (image stamp, sim time), in base_footprint: (x, y, z, yaw)."""
        since = self.get_clock().now() + Duration(seconds=settle)
        t0 = time.monotonic()

        def fresh():
            return [m for (_, m) in self.dets if Time.from_msg(m.header.stamp) >= since]
        while time.monotonic() - t0 < wait and len(fresh()) < n:
            time.sleep(0.1)
        fresh = fresh()[-n:]
        pts = []
        for m in fresh:
            try:
                b = self.to_base(m)
            except Exception:  # noqa: BLE001
                continue
            pts.append((b.pose.position.x, b.pose.position.y, b.pose.position.z,
                        yaw_of(b.pose.orientation)))
        if len(pts) < 2:        # with the Gazebo GUI on, the detector runs at ~1-2 Hz
            return None
        return tuple(statistics.median(p[i] for p in pts) for i in range(4))

    def gz(self, *args, timeout=10):
        try:
            r = subprocess.run(['gz', *args], capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            self.get_logger().warn(f'gz {" ".join(args[:3])} timed out')
            return ''
        return r.stdout + r.stderr

    def gz_pose(self, model):
        """Simulator ground truth (verification only, never used to plan motion)."""
        out = self.gz('model', '-m', model, '-p')
        nums = re.findall(r'\[([-\d.e ]+)\]', out)
        if len(nums) < 2:
            return None
        x, y, z = map(float, nums[-2].split())
        return x, y, z

    def gz_pose_full(self, model):
        """Simulator pose (x, y, z, yaw) of a model, or None."""
        out = self.gz('model', '-m', model, '-p')
        nums = re.findall(r'\[([-\d.e ]+)\]', out)
        if len(nums) < 2:
            return None
        x, y, z = map(float, nums[-2].split())
        yaw = float(nums[-1].split()[2])
        return x, y, z, yaw

    def resolve_held_model(self, oid):
        """Which Gazebo model is between the fingers? SIMULATION PLUMBING, not perception:
        the grasp lock (DetachableJoint) and the lift check need the simulator's name for
        the thing the gripper already closed on. The object was found, approached and
        grasped from camera data alone; here the TCP position (simulator robot pose + TF)
        is matched to the nearest graspable model. On hardware this step does not exist."""
        robot = self.gz_pose_full(self.robot)
        if robot is None:
            return None, 'no simulator pose for the robot'
        try:
            t = self.tf.lookup_transform(PLANNING_FRAME, 'tcp', Time(),
                                         timeout=Duration(seconds=1.0))
        except Exception as e:  # noqa: BLE001
            return None, f'no TF {PLANNING_FRAME}->tcp: {e}'
        bx, by = t.transform.translation.x, t.transform.translation.y
        rx, ry, _, ryaw = robot
        wx = rx + bx * math.cos(ryaw) - by * math.sin(ryaw)
        wy = ry + bx * math.sin(ryaw) + by * math.cos(ryaw)
        colour = oid.split('_')[0]
        objs = self.sem.get('objects', {})
        cands = [o['gz_name'] for o in objs.values() if o.get('colour') == colour] or \
                [o['gz_name'] for o in objs.values()]
        best = None
        for name in cands:
            p = self.gz_pose(name)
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
        out = self.gz('model', '-m', self.robot)
        m = re.search(r'Model: \[(\d+)\]', out)
        if not m:
            return None, f'robot model id not found: {out[:120]}'
        self.n_grasps += 1
        base = f'/{self.robot}/grasp_{self.n_grasps}'
        inner = (f'<parent_link>link6</parent_link><child_model>{model}</child_model>'
                 f'<child_link>link</child_link><detach_topic>{base}/detach</detach_topic>'
                 f'<attach_topic>{base}/attach</attach_topic>'
                 f'<output_topic>{base}/state</output_topic>')
        req = (f'entity: {{id: {m.group(1)} type: MODEL}} plugins: {{name: '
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
    def grasp_yaw(self, x, y, box_yaw):
        """Fingers must close on two opposite faces: gripper yaw = box yaw + k*90 deg,
        choose k closest to the radial direction (smallest wrist rotation)."""
        radial = math.atan2(y - J1_XY[1], x - J1_XY[0])
        best = min((box_yaw + k * math.pi / 2 for k in range(-4, 5)),
                   key=lambda a: abs(math.atan2(math.sin(a - radial), math.cos(a - radial))))
        return math.atan2(math.sin(best), math.cos(best))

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
        self.log(f'pick {oid}: estimate ({x:.3f}, {y:.3f}, {zc:.3f}) base, R={r:.3f}')
        if not REACH[0] <= r <= REACH[1]:
            return False, f'object {r:.3f} m from J1, outside reach {REACH}; move the base'
        h = self.get_parameter('pregrasp_height').value
        yaw = self.grasp_yaw(x, y, 0.0)
        self.arm.gripper(OPEN, settle=1.0)
        ok, why = self.arm.move_pose(make_pose(x, y, h, top_down_quat(yaw)))
        if not ok:
            return False, f'pre-grasp motion failed: {why}'
        # 2 camera refinement from directly above
        fix = self.camera_fix()
        note = 'no camera fix (using the estimate)'
        if fix is not None:
            fx, fy, fz, fyaw = fix
            d = math.hypot(fx - x, fy - y)
            if d < 0.25:     # the view from above is the best measurement we have
                x, y = fx, fy
                zc = max(fz - size[2] / 2, size[2] / 2)
                yaw = self.grasp_yaw(x, y, fyaw)
                note = f'camera fix moved the target {d*1000:.0f} mm, face yaw {math.degrees(fyaw):.0f} deg'
            else:
                note = f'camera fix {d:.2f} m away from the estimate - ignored'
        self.log(note)
        r = math.hypot(x - J1_XY[0], y - J1_XY[1])
        if not REACH[0] <= r <= REACH[1]:
            self.arm.move_joints(NAMED['look'], vel=0.5)
            return False, (f'refined object at base ({x:.3f}, {y:.3f}) R={r:.3f} outside reach '
                           f'{REACH}; move the base')
        ok, why = self.arm.move_pose(make_pose(x, y, h, top_down_quat(yaw)))
        if not ok:
            return False, f'aligned pre-grasp failed: {why}'
        q = top_down_quat(yaw)
        zg = zc + self.get_parameter('grasp_above_centre').value
        ok, frac = self.arm.move_line([make_pose(x, y, zg, q)], vel=0.1)
        if not ok:
            self.arm.move_line([make_pose(x, y, h, q)])
            return False, f'descent blocked (cartesian fraction {frac:.2f})'
        # 3-4 close and check contact
        f = self.arm.gripper(CLOSE, settle=2.5)
        if any(v < EMPTY_BELOW for v in f):
            self.arm.gripper(OPEN, settle=1.0)
            self.arm.move_line([make_pose(x, y, h, q)])
            return False, f'grasp missed: fingers closed to {f[0]*1000:.1f}/{f[1]*1000:.1f} mm'
        width = 40.0 + 1000 * (f[0] + f[1])
        model, why = self.resolve_held_model(oid)
        if model is None:
            self.arm.gripper(OPEN, settle=1.0)
            self.arm.move_line([make_pose(x, y, h, q)])
            return False, f'grasp check failed: {why}'
        self.log(f'simulator model in the gripper: {why}')
        # 5 friction lift
        gz0 = self.gz_pose(model)
        ok, frac = self.arm.move_line([make_pose(x, y, zg + self.get_parameter('lift_check').value, q)],
                                      vel=0.05)
        time.sleep(0.5)
        gz1 = self.gz_pose(model)
        rise = (gz1[2] - gz0[2]) if (gz0 and gz1) else float('nan')
        if not ok or not rise > 0.02:
            self.arm.gripper(OPEN, settle=1.0)
            self.arm.move_line([make_pose(x, y, h, q)])
            return False, f'friction lift failed: box rose {rise*1000:.0f} mm (lift ok={ok})'
        # 6 lock the grasp only now
        topic, why = self.gz_lock(model)
        if topic is None:
            self.arm.gripper(OPEN, settle=1.0)
            return False, f'grasp lock failed: {why}'
        self.held = (oid, topic, model)
        self.arm.attach_box(oid, size)
        ok, frac = self.arm.move_line([make_pose(x, y, h, q)], vel=0.1)
        # the lock must make the box follow the gripper exactly (box centre 8 mm below TCP)
        time.sleep(0.5)
        gz_l = self.gz_pose(model)
        follow = (gz_l[2] - gz1[2]) if (gz_l and gz1) else float('nan')
        want = h - (zg + self.get_parameter('lift_check').value)
        self.log(f'lock check: box rose {follow*1000:.0f} mm while the TCP rose {want*1000:.0f} mm')
        if not abs(follow - want) < 0.01:
            self.gz_unlock(topic)
            self.held = None
            self.arm.detach_box(oid)
            self.arm.remove(oid)
            self.arm.gripper(OPEN, settle=1.0)
            return False, (f'grasp lock not holding: box rose {follow*1000:.0f} mm for a '
                           f'{want*1000:.0f} mm lift')
        ok2, why2 = self.arm.move_joints(NAMED['tuck'], vel=0.4)
        gz2 = self.gz_pose(model)
        carried = f'{gz2[2]:.3f}' if gz2 else '?'
        return ok2, (f'{oid} [{model}] grasped ({note}); finger gap {width:.1f} mm, friction lift '
                     f'{rise*1000:.0f} mm, locked; carried at z={carried} m'
                     + ('' if ok2 else f'; tuck failed: {why2}'))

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
        ok, frac = self.arm.move_line([make_pose(x, y, zc + 0.007, q)], vel=0.05)
        if not ok:
            return False, f'place descent blocked (fraction {frac:.2f})'
        self.gz_unlock(topic)
        self.arm.gripper(OPEN, settle=1.5)
        # released? lift 15 mm and check the box stayed down; if not, detach again
        released = False
        for k in range(4):
            gz_a = self.gz_pose(model)
            self.arm.move_line([make_pose(x, y, zc + 0.022, q)], vel=0.05)
            time.sleep(0.3)
            gz_b = self.gz_pose(model)
            if gz_a and gz_b and gz_b[2] - gz_a[2] < 0.005:
                released = True
                break
            self.log(f'box still locked to the gripper (try {k + 1}); detaching again')
            self.arm.move_line([make_pose(x, y, zc + 0.007, q)], vel=0.05)
            self.gz_unlock(topic)
        if not released:
            return False, 'could not release the box (detach not acknowledged by Gazebo)'
        self.held = None
        self.arm.detach_box(oid)
        self.arm.remove(oid)
        self.arm.move_line([make_pose(x, y, min(zc + 0.04, 0.205), q)], vel=0.1)
        for s in surfaces:
            self.arm.remove(s)
        ok2, why2 = self.arm.move_joints(NAMED['tuck'], vel=0.4)
        time.sleep(1.0)
        gzp = self.gz_pose(model)
        if gzp is None:
            return False, 'released, but no simulator pose to verify'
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
