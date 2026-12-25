"""Thin client around MoveIt 2's move_group services/actions + the gripper controller.

Used by the manipulation server and the arm tests. Blocking calls; the owning node must be
spun by a MultiThreadedExecutor in another thread (see start_spinning()).

  ik(pose)                 -> joint positions or None        (/compute_ik, collision-aware)
  move_joints(q)           -> (ok, msg)                      (/move_action plan+execute)
  move_pose(pose)          -> IK then move_joints
  move_line(poses)         -> (ok, fraction)                 (/compute_cartesian_path + execute)
  halt()                   -> stop the arm at once           (/trajectory_execution_event)
  gripper(width_each)      -> command both fingers           (/gripper_controller/commands)
  add_box / remove / attach_box / detach_box                 (/apply_planning_scene)
"""
import math
import threading
import time

from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints,
                             JointConstraint, MoveItErrorCodes, PlanningScene, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float32MultiArray, Float64MultiArray, String

from amr_demo.timing import Deadline, pause
from amr_interfaces.srv import GripperCommand

ARM_JOINTS = [f'arm_joint{i}' for i in range(1, 7)]
FINGERS = ['finger_left_joint', 'finger_right_joint']
PLANNING_FRAME = 'base_footprint'
STOPPED = 'arm stopped by the emergency stop'


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def top_down_quat(yaw):
    """Tool z pointing down, fingers closing along the horizontal direction yaw + 90 deg."""
    qz = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    return quat_mul(qz, (0.0, 1.0, 0.0, 0.0))         # R_z(yaw) * R_y(pi)


def make_pose(x, y, z, q):
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, q)
    return p


def start_spinning(node, threads=4):
    ex = MultiThreadedExecutor(num_threads=threads)
    ex.add_node(node)
    t = threading.Thread(target=ex.spin, daemon=True)
    t.start()
    return ex


class ArmClient:
    def __init__(self, node):
        self.node = node
        cb = ReentrantCallbackGroup()
        self.ik_cli = node.create_client(GetPositionIK, '/compute_ik', callback_group=cb)
        self.cart_cli = node.create_client(GetCartesianPath, '/compute_cartesian_path',
                                           callback_group=cb)
        self.scene_cli = node.create_client(ApplyPlanningScene, '/apply_planning_scene',
                                            callback_group=cb)
        self.move_ac = ActionClient(node, MoveGroup, '/move_action', callback_group=cb)
        self.exec_ac = ActionClient(node, ExecuteTrajectory, '/execute_trajectory',
                                    callback_group=cb)
        # finger targets go to gripper_force_controller (force-limited position mode); it
        # owns /gripper_controller/commands, which are finger FORCES, not positions
        self.grip_pub = node.create_publisher(Float64MultiArray, '/gripper/position_command', 10)
        self.event_pub = node.create_publisher(String, '/trajectory_execution_event', 1)
        self.stopped = False                 # True: no arm motion at all (emergency stop)
        self.grasp_cli = node.create_client(GripperCommand, '/gripper/grasp', callback_group=cb)
        self.joints = {}
        node.create_subscription(JointState, '/joint_states', self._on_js, 20, callback_group=cb)
        self.force = [0.0, 0.0]              # N on the finger pads
        node.create_subscription(Float32MultiArray, '/gripper/force',
                                 lambda m: setattr(self, 'force', list(m.data)), 1,
                                 callback_group=cb)

    # ------------------------------------------------------------------ helpers
    def _on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.joints[n] = p

    def _wait(self, fut, timeout, stop=None):
        """Result of `fut`, or None when it takes too long or stop() becomes true."""
        limit = Deadline(self.node, timeout)
        while not fut.done():
            if limit.over() or (stop is not None and stop()):
                return None
            time.sleep(0.02)
        return fut.result()

    def halt(self):
        """The arm stops where it is. Cancelling an ExecuteTrajectory goal is not enough: MoveIt
        (Jazzy) accepts the cancellation and still drives the motion to its end."""
        self.event_pub.publish(String(data='stop'))

    def _motion(self, handle, timeout, stop=None):
        """Wait for a running motion. Too long, stop() true, or emergency stop: halt the arm."""
        done = handle.get_result_async()
        r = self._wait(done, timeout, lambda: self.stopped or (stop is not None and stop()))
        if r is None:
            self.halt()
            handle.cancel_goal_async()       # in case it is still planning
            self._wait(done, 5.0)
        return r

    def wait_ready(self, timeout=60.0):
        t0 = time.monotonic()
        ok = (self.ik_cli.wait_for_service(timeout_sec=timeout)
              and self.move_ac.wait_for_server(timeout_sec=timeout)
              and self.exec_ac.wait_for_server(timeout_sec=timeout)
              and self.cart_cli.wait_for_service(timeout_sec=timeout)
              and self.scene_cli.wait_for_service(timeout_sec=timeout))
        while ok and not all(j in self.joints for j in ARM_JOINTS + FINGERS):
            if time.monotonic() - t0 > timeout:
                return False
            time.sleep(0.1)
        return ok

    def current_state(self):
        rs = RobotState()
        rs.joint_state.name = list(self.joints.keys())
        rs.joint_state.position = [float(v) for v in self.joints.values()]
        return rs

    def arm_positions(self):
        return [self.joints.get(j, 0.0) for j in ARM_JOINTS]

    # ------------------------------------------------------------------ IK / motion
    def ik(self, pose, avoid_collisions=True, timeout=1.0, attempts=8):
        for i in range(attempts):
            req = GetPositionIK.Request()
            r = req.ik_request
            r.group_name = 'arm'
            r.robot_state = self.current_state()
            if i > 0:   # perturb the seed to escape local minima of the numeric solver
                import random
                seed = list(r.robot_state.joint_state.position)
                for k, n in enumerate(r.robot_state.joint_state.name):
                    if n in ARM_JOINTS:
                        seed[k] += random.uniform(-1.0, 1.0)
                r.robot_state.joint_state.position = seed
            r.avoid_collisions = avoid_collisions
            r.ik_link_name = 'tcp'
            r.pose_stamped = PoseStamped()
            r.pose_stamped.header.frame_id = PLANNING_FRAME
            r.pose_stamped.pose = pose
            r.timeout = Duration(seconds=timeout).to_msg()
            res = self._wait(self.ik_cli.call_async(req), timeout + 5.0)
            if res is not None and res.error_code.val == MoveItErrorCodes.SUCCESS:
                js = res.solution.joint_state
                return [js.position[js.name.index(j)] for j in ARM_JOINTS]
        return None

    def move_joints(self, q, vel=0.4, plan_time=5.0):
        if self.stopped:
            return False, STOPPED
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = 'arm'
        req.num_planning_attempts = 3
        req.allowed_planning_time = plan_time
        req.max_velocity_scaling_factor = vel
        req.max_acceleration_scaling_factor = vel
        req.start_state.is_diff = True
        c = Constraints()
        for name, val in zip(ARM_JOINTS, q):
            jc = JointConstraint()
            jc.joint_name, jc.position = name, float(val)
            jc.tolerance_above = jc.tolerance_below = 0.01
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        req.goal_constraints.append(c)
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 2
        h = self._wait(self.move_ac.send_goal_async(goal), 10.0)
        if h is None or not h.accepted:
            return False, 'move_group rejected the goal'
        res = self._motion(h, 90.0)
        if res is None:
            return False, STOPPED if self.stopped else 'move_group timed out'
        code = res.result.error_code.val
        return code == MoveItErrorCodes.SUCCESS, f'MoveIt error code {code}'

    def move_pose(self, pose, vel=0.4):
        q = self.ik(pose)
        if q is None:
            return False, 'no collision-free IK solution'
        return self.move_joints(q, vel=vel)

    def move_line(self, poses, vel=0.15, min_fraction=0.95, avoid_collisions=True, max_force=None):
        """Straight tool path. max_force (N): stop as soon as a finger pad feels more than this.
        Returns (reached, share of the path that is possible; -1 = stopped by the force)."""
        req = GetCartesianPath.Request()
        req.header.frame_id = PLANNING_FRAME
        req.start_state = self.current_state()
        req.group_name = 'arm'
        req.link_name = 'tcp'
        req.waypoints = list(poses)
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = avoid_collisions
        req.max_velocity_scaling_factor = vel
        req.max_acceleration_scaling_factor = vel
        res = self._wait(self.cart_cli.call_async(req), 15.0)
        if res is None:
            return False, 0.0
        if res.fraction < min_fraction or self.stopped:
            return False, res.fraction
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = res.solution
        h = self._wait(self.exec_ac.send_goal_async(goal), 10.0)
        if h is None or not h.accepted:
            return False, res.fraction
        touched = []

        def touch():
            if max_force is not None and max(self.force) > max_force:
                touched.append(True)
            return bool(touched)
        r = self._motion(h, 60.0, touch)
        if touched:
            return False, -1.0
        ok = r is not None and r.result.error_code.val == MoveItErrorCodes.SUCCESS
        return ok, res.fraction

    # ------------------------------------------------------------------ gripper
    def gripper(self, each, settle=2.5):
        """each: finger joint target (m); 0 = 40 mm opening, +0.015 = 70 mm, -0.02 closed."""
        self.grip_pub.publish(Float64MultiArray(data=[float(each), float(each)]))
        pause(self.node, settle)
        return self.joints.get(FINGERS[0]), self.joints.get(FINGERS[1])

    def grasp(self, force_n=0.0, timeout=20.0):
        """Force-controlled close. Returns (ok, message, (force_left, force_right), gap_mm)."""
        if not self.grasp_cli.wait_for_service(timeout_sec=5.0):
            return False, 'gripper_force_controller (/gripper/grasp) not running', (0.0, 0.0), 0.0
        r = self._wait(self.grasp_cli.call_async(
            GripperCommand.Request(mode='grasp', force_n=float(force_n))), timeout)
        if r is None:
            return False, 'gripper grasp timed out', (0.0, 0.0), 0.0
        return r.success, r.message, (r.force_left, r.force_right), r.gap_mm

    def grip_hold(self):
        """Freeze the fingers at their current positions (position hold)."""
        if not self.grasp_cli.wait_for_service(timeout_sec=2.0):
            return False
        r = self._wait(self.grasp_cli.call_async(GripperCommand.Request(mode='hold')), 5.0)
        return r is not None and r.success

    def grip_status(self):
        """(force_left, force_right, gap_mm) measured now, or None."""
        if not self.grasp_cli.wait_for_service(timeout_sec=2.0):
            return None
        r = self._wait(self.grasp_cli.call_async(GripperCommand.Request(mode='status')), 5.0)
        return None if r is None else (r.force_left, r.force_right, r.gap_mm)

    # ------------------------------------------------------------------ planning scene
    def _box(self, oid, frame, xyz, size, op=CollisionObject.ADD):
        co = CollisionObject()
        co.id, co.header.frame_id, co.operation = oid, frame, op
        prim = SolidPrimitive()
        prim.type, prim.dimensions = SolidPrimitive.BOX, [float(s) for s in size]
        co.primitives.append(prim)
        co.primitive_poses.append(make_pose(*xyz, (0, 0, 0, 1)))
        return co

    def _apply(self, scene):
        scene.is_diff = True
        scene.robot_state.is_diff = True
        res = self._wait(self.scene_cli.call_async(ApplyPlanningScene.Request(scene=scene)), 10.0)
        return res is not None and res.success

    def add_box(self, oid, xyz, size, frame=PLANNING_FRAME):
        s = PlanningScene()
        s.world.collision_objects.append(self._box(oid, frame, xyz, size))
        return self._apply(s)

    def remove(self, oid):
        s = PlanningScene()
        co = CollisionObject()
        co.id, co.operation = oid, CollisionObject.REMOVE
        s.world.collision_objects.append(co)
        return self._apply(s)

    def attach_box(self, oid, size, below=0.0):
        """Attach a box (the grasped object) to the gripper; its centre is `below` metres
        further out than the TCP."""
        s = PlanningScene()
        aco = AttachedCollisionObject()
        aco.link_name = 'tcp'
        aco.object = self._box(oid, 'tcp', (0, 0, below), size)
        aco.touch_links = ['link6', 'finger_left', 'finger_right', 'tcp']
        s.robot_state.attached_collision_objects.append(aco)
        s.world.collision_objects.append(self._box(oid, PLANNING_FRAME, (0, 0, 0), size,
                                                   op=CollisionObject.REMOVE))
        return self._apply(s)

    def detach_box(self, oid):
        s = PlanningScene()
        aco = AttachedCollisionObject()
        aco.link_name = 'tcp'
        aco.object.id = oid
        aco.object.operation = CollisionObject.REMOVE
        s.robot_state.attached_collision_objects.append(aco)
        return self._apply(s)
