#!/usr/bin/env python3
"""Force-controlled gripper with contact-force sensing.

What is simulated and what is real
  * The two finger joints are driven through the *effort* interface of ros2_control
    (gripper_controller = ForwardCommandController on `effort`), i.e. this node sets the
    finger force directly, like current control of a real gripper motor.
  * The grip force is MEASURED, not assumed: each finger pad has a Gazebo contact sensor
    (gz-sim-contact-system, physics engine contact wrench). ros_gz_bridge brings the
    contacts to /gripper/{left,right}_contacts and this node reduces them to a normal
    force per finger.
  * This is a simulated contact-force measurement, NOT a physical pressure sensor. On
    hardware the same number comes from an FSR / load cell / motor-current estimate.
    HARDWARE SEAM: anything that publishes std_msgs/Float32MultiArray [left_N, right_N]
    on /gripper/force_raw replaces the simulated source (parameter force_source:=topic),
    and nothing above this node changes.

Grasp sequence (service /gripper/grasp, amr_interfaces/GripperCommand, mode "grasp")
  1 fingers close under position control at `close_speed` (default 10 mm/s)
  2 contact: measured pad force > contact_threshold on a finger -> that finger stops
    advancing and only presses lightly until the other one touches too
  3 both in contact -> force control: the commanded finger force is adjusted until the
    MEASURED force equals the requested grip force (integral action), never above
    `max_force` (safe limit for the object)
  4 success when both measured forces stay within tolerance for `settle_time`
  no contact before the fingers reach `empty_position` -> "nothing between the fingers"
While holding, the force and the finger gap are monitored: if the force disappears or the
fingers collapse, /gripper/state reports holding=false with event "object lost".
A measured force above `hard_limit` at any time opens the gripper (fault).

Topics
  /gripper/force      std_msgs/Float32MultiArray  [left_N, right_N] filtered measurement
  /gripper/state      std_msgs/String JSON  mode, gap_mm, force_n, target_n, in_contact,
                      holding, event, source
  /gripper/position_command  std_msgs/Float64MultiArray [left, right] finger targets (m)
                      (open / pre-shape; force-limited to `move_force`)
Services
  /gripper/grasp      amr_interfaces/GripperCommand   mode: grasp | hold | open | status
"""
import json
import math
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32MultiArray, Float64MultiArray, String

from amr_demo.timing import Deadline
from amr_interfaces.srv import GripperCommand

try:
    from ros_gz_interfaces.msg import Contacts
except ImportError:      # hardware build without Gazebo
    Contacts = None

FINGERS = ['finger_left_joint', 'finger_right_joint']
OPEN_POS = 0.014          # 68 mm opening
PAD_GAP_AT_ZERO = 40.0    # mm between the pads when both finger joints are at 0


class GripperForceController(Node):
    def __init__(self):
        super().__init__('gripper_force_controller')
        d = self.declare_parameter
        d('force_source', 'gazebo_contact')    # gazebo_contact | topic (/gripper/force_raw)
        d('rate_hz', 100.0)
        d('kp', 100.0)                         # N/m   position mode (plant: v = F / damping)
        d('kd', 0.0)                           # N s/m (the joint damping does this job)
        d('ki', 100.0)                         # N/(m s)
        d('move_force', 4.0)                   # N     cap while moving without an object
        d('close_speed', 0.010)                # m/s   approach speed of each finger
        d('contact_threshold', 0.25)           # N     measured force that counts as contact
        d('touch_force', 1.0)                  # N     press of the first finger to touch
        d('default_force', 3.0)                # N     grip force when the request gives 0
        d('max_force', 6.0)                    # N     safe limit for the object
        d('hard_limit', 12.0)                  # N     fault: open the gripper
        d('force_tolerance', 0.5)              # N
        d('settle_time', 0.4)                  # s
        d('force_ki', 3.0)                     # 1/s   integral gain of the force loop
        d('empty_position', -0.006)            # m     fingers past this: nothing held
        d('filter_tau', 0.05)                  # s     low-pass on the measured force
        d('lost_force', 0.3)                   # N     below this while holding = lost
        d('centre_k', 200.0)                   # N/m   centring of the finger pair when holding
        self.cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.pos = {}
        self.vel = {}
        self.raw = [0.0, 0.0]                  # latest measurement per finger (N)
        self.raw_t = [0.0, 0.0]                # node time of the latest contact message
        self.force = [0.0, 0.0]                # filtered
        self.mode = 'position'                 # position | closing | force | fault
        self.target_pos = [OPEN_POS, OPEN_POS]
        self.ramp_pos = [None, None]
        self.integ = [0.0, 0.0]
        self.f_cmd = [0.0, 0.0]
        self.f_target = 0.0
        self.touched = [False, False]
        self.holding = False
        self.event = ''
        self.lost_since = None
        self.over_since = None
        self.hold_gap = 0.0
        self.raw_info = [None, None]
        self.trace = []
        self.estop = False
        self.last_t = None

        self.cmd_pub = self.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)
        self.force_pub = self.create_publisher(Float32MultiArray, '/gripper/force', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/gripper/state', latched)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 20,
                                 callback_group=self.cb)
        self.create_subscription(Float64MultiArray, '/gripper/position_command',
                                 self.on_position, 10, callback_group=self.cb)
        self.create_subscription(Bool, '/estop', self.on_estop, latched, callback_group=self.cb)
        src = self.get_parameter('force_source').value
        if src == 'gazebo_contact' and Contacts is not None:
            for i, side in enumerate(('left', 'right')):
                self.create_subscription(Contacts, f'/gripper/{side}_contacts',
                                         lambda m, i=i: self.on_contacts(i, m), 20,
                                         callback_group=self.cb)
        else:
            self.create_subscription(Float32MultiArray, '/gripper/force_raw', self.on_raw, 20,
                                     callback_group=self.cb)
        self.create_service(GripperCommand, '/gripper/grasp', self.on_command,
                            callback_group=self.cb)
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self.control,
                          callback_group=self.cb)
        self.create_timer(0.1, self.publish_state, callback_group=self.cb)
        self.get_logger().info(f'gripper_force_controller ready (force source: {src})')

    # ------------------------------------------------------------------ inputs
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_joints(self, msg):
        for i, n in enumerate(msg.name):
            if n in FINGERS:
                self.pos[n] = msg.position[i]
                if i < len(msg.velocity):
                    self.vel[n] = msg.velocity[i]

    def on_contacts(self, i, msg):
        """Normal force on one pad: sum of the contact forces projected on the contact
        normals (falls back to the magnitude of the summed force)."""
        fn, fx, fy, fz = 0.0, 0.0, 0.0, 0.0
        for c in msg.contacts:
            for k, w in enumerate(c.wrenches):
                f = w.body_1_wrench.force
                fx, fy, fz = fx + f.x, fy + f.y, fz + f.z
                if k < len(c.normals):
                    n = c.normals[k]
                    fn += abs(f.x * n.x + f.y * n.y + f.z * n.z)
        mag = math.sqrt(fx * fx + fy * fy + fz * fz)
        self.raw[i] = fn if fn > 0.0 else mag
        self.raw_t[i] = self.now()
        self.raw_info[i] = (len(msg.contacts), sum(len(c.wrenches) for c in msg.contacts),
                            round(mag, 2),
                            sorted({c.collision2.name.split('::')[0] for c in msg.contacts}
                                   | {c.collision1.name.split('::')[0] for c in msg.contacts}))

    def on_raw(self, msg):
        t = self.now()
        for i in range(min(2, len(msg.data))):
            self.raw[i], self.raw_t[i] = float(msg.data[i]), t

    def on_estop(self, msg):
        self.estop = bool(msg.data)      # the gripper keeps holding: opening would drop
        # the object; only new motions are refused while the stop is active

    def on_position(self, msg):
        if len(msg.data) < 2 or self.estop:
            return
        with self.lock:
            self.start_position([float(msg.data[0]), float(msg.data[1])])

    def start_position(self, target):
        self.mode = 'position'
        self.target_pos = target
        self.ramp_pos = [self.pos.get(f, target[i]) for i, f in enumerate(FINGERS)]
        self.integ = [0.0, 0.0]
        self.holding = False
        self.touched = [False, False]
        self.event = ''

    # ------------------------------------------------------------------ control loop
    def control(self):
        if not all(f in self.pos for f in FINGERS):
            return
        t = self.now()
        dt = 0.0 if self.last_t is None else max(0.0, min(0.1, t - self.last_t))
        self.last_t = t
        p = self.get_parameter
        # measurement: a contact sensor stops publishing when nothing touches the pad
        alpha = 1.0 if p('filter_tau').value <= 0 else min(1.0, dt / p('filter_tau').value)
        for i in range(2):
            raw = self.raw[i] if t - self.raw_t[i] < 0.1 else 0.0
            self.force[i] += alpha * (raw - self.force[i])
        self.force_pub.publish(Float32MultiArray(data=[float(v) for v in self.force]))

        with self.lock:
            over = max(self.force) > p('hard_limit').value
            self.over_since = (self.over_since or t) if over else None
            if over and t - self.over_since > 0.15 and self.mode != 'fault':
                self.get_logger().error(f'grip force {max(self.force):.1f} N above the hard '
                                        f'limit: opening')
                self.start_position([OPEN_POS, OPEN_POS])
                self.mode, self.event = 'fault', 'over-force fault: gripper opened'
            eff = [0.0, 0.0]
            for i, f in enumerate(FINGERS):
                pos, vel = self.pos[f], self.vel.get(f, 0.0)
                if self.mode in ('position', 'fault', 'closing') and not \
                        (self.mode == 'closing' and self.touched[i]):
                    goal = self.target_pos[i]
                    r = self.ramp_pos[i] if self.ramp_pos[i] is not None else pos
                    step = p('close_speed').value * dt * (4.0 if self.mode != 'closing' else 1.0)
                    r += max(-step, min(step, goal - r))
                    self.ramp_pos[i] = r
                    err = r - pos
                    self.integ[i] = max(-0.02, min(0.02, self.integ[i] + err * dt))
                    u = p('kp').value * err - p('kd').value * vel + p('ki').value * self.integ[i]
                    lim = p('move_force').value
                    eff[i] = max(-lim, min(lim, u))
                    if self.mode == 'closing' and self.force[i] > p('contact_threshold').value:
                        self.touched[i] = True
                        self.f_cmd[i] = p('touch_force').value
                elif self.mode == 'closing':               # touched, waiting for the other
                    eff[i] = -p('touch_force').value
                elif self.mode == 'force':
                    e = self.f_target - self.force[i]
                    self.f_cmd[i] += p('force_ki').value * e * dt
                    self.f_cmd[i] = max(0.3, min(p('max_force').value, self.f_cmd[i]))
                    # squeeze + weak centring (equal and opposite on the two fingers, so
                    # the grip force is unchanged but the pair cannot drift to one side)
                    other = self.pos[FINGERS[1 - i]]
                    eff[i] = -self.f_cmd[i] + p('centre_k').value * (other - pos) / 2.0
            if self.mode == 'closing' and all(self.touched):
                self.mode = 'force'
                self.f_cmd = [self.f_target, self.f_target]
            if self.mode == 'force' and self.holding:
                lost = min(self.force) < p('lost_force').value or \
                    self.gap_mm() < self.hold_gap - 5.0
                if not lost:
                    self.lost_since = None
                elif self.lost_since is None:
                    self.lost_since = t
                elif t - self.lost_since > 1.0:
                    self.holding = False
                    self.event = 'object lost'
                    self.get_logger().warn('grip force disappeared: object lost')
        self.cmd_pub.publish(Float64MultiArray(data=eff))
        if self.mode in ('closing', 'force', 'fault') and len(self.trace) < 400:
            self.trace.append((round(t, 2), self.mode, [round(self.pos[f] * 1000, 1) for f in FINGERS],
                               [round(v, 2) for v in self.force], [round(v, 2) for v in eff],
                               list(self.raw_info)))

    def dump_trace(self, every=8):
        for row in self.trace[::every]:
            self.get_logger().info(f'trace {row}')
        self.trace = []

    def gap_mm(self):
        return PAD_GAP_AT_ZERO + 1000.0 * sum(self.pos.get(f, 0.0) for f in FINGERS)

    def publish_state(self):
        self.state_pub.publish(String(data=json.dumps({
            'mode': self.mode, 'gap_mm': round(self.gap_mm(), 1),
            'force_n': [round(v, 2) for v in self.force], 'target_n': round(self.f_target, 2),
            'commanded_n': [round(v, 2) for v in self.f_cmd],
            'in_contact': [bool(v > self.get_parameter('contact_threshold').value)
                           for v in self.force],
            'holding': self.holding, 'event': self.event,
            'source': self.get_parameter('force_source').value})))

    # ------------------------------------------------------------------ service
    def result(self, res, ok, msg):
        res.success, res.message = bool(ok), str(msg)
        res.force_left, res.force_right = float(self.force[0]), float(self.force[1])
        res.gap_mm = float(self.gap_mm())
        self.get_logger().info(f'{"OK" if ok else "FAIL"}: {msg}')
        return res

    def on_command(self, req, res):
        p = self.get_parameter
        mode = req.mode.strip().lower()
        if mode == 'status':
            return self.result(res, True, f'mode {self.mode}, holding {self.holding}')
        if self.estop:
            return self.result(res, False, 'emergency stop active')
        if mode == 'open':
            with self.lock:
                self.start_position([OPEN_POS, OPEN_POS])
            limit = Deadline(self, 4.0)
            while not limit.over() and \
                    min(self.pos.get(f, 0.0) for f in FINGERS) < OPEN_POS - 0.002:
                time.sleep(0.05)
            return self.result(res, True, f'open, gap {self.gap_mm():.1f} mm')
        if mode == 'hold':
            # keep the fingers where they are (stiff position hold, like a self-locking
            # gripper drive). Used while the simulator grasp lock carries the object:
            # Gazebo reports no finger-object contact then, so the force is not monitored.
            with self.lock:
                keep = [self.pos[f] for f in FINGERS]
                self.start_position(keep)
                self.holding = True
                self.event = 'position hold: grip force not monitored'
            return self.result(res, True, f'holding position, gap {self.gap_mm():.1f} mm')
        if mode != 'grasp':
            return self.result(res, False,
                               f'unknown mode {req.mode!r}: grasp | hold | open | status')
        want = req.force_n if req.force_n > 0 else p('default_force').value
        if want > p('max_force').value:
            return self.result(res, False, f'requested {want:.1f} N is above the safe limit '
                                           f'{p("max_force").value:.1f} N')
        with self.lock:
            self.f_target = float(want)
            self.mode = 'closing'
            self.target_pos = [-0.012, -0.012]
            self.ramp_pos = [self.pos[f] for f in FINGERS]
            self.integ = [0.0, 0.0]
            self.touched = [False, False]
            self.holding, self.event, self.lost_since = False, '', None
            self.trace = []
        t0, limit = self.now(), Deadline(self, 12.0)
        t_contact = None
        ok_since = None
        peak = 0.0
        while not limit.over():
            time.sleep(0.02)
            peak = max(peak, max(self.force))
            if self.mode == 'fault':
                self.dump_trace()
                return self.result(res, False, f'over-force fault (peak {peak:.1f} N)')
            if self.estop:
                return self.result(res, False, 'emergency stop during the grasp')
            if min(self.pos[f] for f in FINGERS) < p('empty_position').value:
                with self.lock:
                    self.start_position([OPEN_POS, OPEN_POS])
                return self.result(res, False, 'nothing between the fingers (closed to '
                                               f'{self.gap_mm():.1f} mm without contact force)')
            if self.mode == 'force':
                if t_contact is None:
                    t_contact = self.now() - t0
                good = all(abs(f - want) < p('force_tolerance').value for f in self.force)
                ok_since = (ok_since or self.now()) if good else None
                if ok_since and self.now() - ok_since > p('settle_time').value:
                    with self.lock:
                        self.holding = True
                        self.hold_gap = self.gap_mm()
                    return self.result(res, True, (
                        f'holding: contact after {t_contact:.2f} s, measured force '
                        f'{self.force[0]:.2f} / {self.force[1]:.2f} N (target {want:.1f} N, '
                        f'peak {peak:.2f} N, limit {p("max_force").value:.1f} N), gap '
                        f'{self.gap_mm():.1f} mm'))
        f = self.force
        with self.lock:
            self.start_position([OPEN_POS, OPEN_POS])
        return self.result(res, False, f'grip force did not settle: {f[0]:.2f} / {f[1]:.2f} N '
                                       f'for a {want:.1f} N target (touched: {self.touched})')


def main():
    rclpy.init()
    node = GripperForceController()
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
