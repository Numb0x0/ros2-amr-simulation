"""Connects FloorCoverage (pure geometry) to the running robot.

While a search is active, a camera frame adds floor to the "seen" map only if
  1. the detector has processed exactly this frame: it passes on a reduced copy of the
     depth image it has just examined (looked_image). "Seen" therefore means "looked at by
     the detector", not just "the camera pointed there",
  2. the robot was not turning faster than `max_turn_rate` (blurred, and the pose is less
     certain),
  3. the poses of the base in the map and of the camera on the arm are known at the time
     stamp of the image. (Reading the camera pose only once, when the arm reported that it
     had arrived, was 0.8 deg wrong: it was still settling. At 2.9 m that is 7 % in depth,
     and distant floor was taken for blocked.)

Publishes
  /coverage/floor    nav_msgs/OccupancyGrid (latched)  1 = seen, 98 = left, 0 = other.
                     RViz: Map display, colour scheme "costmap": blue = seen, red = left
  /coverage/status   std_msgs/String JSON (latched)    share seen and what is left, per room
  /coverage/keep_out nav_msgs/OccupancyGrid (latched)  no-go zones around small objects on the
                     floor, for the keepout filter in both Nav2 costmaps. The lidar passes over
                     a 4 cm box and the chassis does not clear it
"""
import collections
import json
import math
import threading

import numpy as np
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String

from amr_demo.floor_coverage import Camera, FloorCoverage


LOOKED = {'objects': '/perception/looked', 'hazards': '/safety/looked'}
STEP = 3                                    # every third pixel is enough for 5 cm floor cells


def looked_image(depth, header):
    """Detector side: the depth image (HxW float32, m) it has examined, reduced for sending
    (480x360 -> 160x120, 77 kB instead of 0.7 MB)."""
    d = np.ascontiguousarray(depth[::STEP, ::STEP], np.float32)
    m = Image(header=header, height=d.shape[0], width=d.shape[1], encoding='32FC1',
              step=4 * d.shape[1])
    m.data = d.tobytes()
    return m


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class FloorWatch:
    """Helper owned by the mission executive (uses its node, TF buffer and callback group)."""

    def __init__(self, node, tf, rooms, callback_group, max_turn_rate=0.35):
        self.node, self.tf, self.rooms, self.cb = node, tf, rooms, callback_group
        self.max_turn_rate = max_turn_rate
        self.lock = threading.RLock()
        self.cov, self.cam, self.info = None, None, None
        self.source, self.looked_sub, self.scan_sub = None, None, None
        self.waiting = collections.deque(maxlen=20)       # images without a pose yet
        self.credited = collections.deque(maxlen=200)     # stamps of credited frames
        self.masks, self.active, self.last_pub, self.last_scan = {}, [], None, None
        self.report = {}                                  # room -> result of the last search
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, '/map', self.on_map, latched,
                                 callback_group=callback_group)
        node.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 5,
                                 callback_group=callback_group)
        self.pub_floor = node.create_publisher(OccupancyGrid, '/coverage/floor', latched)
        self.pub_status = node.create_publisher(String, '/coverage/status', latched)
        self.pub_keep = node.create_publisher(OccupancyGrid, '/coverage/keep_out', latched)
        self.pub_filter = node.create_publisher(CostmapFilterInfo, '/costmap_filter_info',
                                                latched)
        self.low_sent, self.keep_time = None, None

    # -------------------------------------------------------------- inputs
    def on_map(self, m):
        i = m.info
        grid = np.array(m.data, np.int16).reshape(i.height, i.width)
        with self.lock:
            self.map_info = i
            self.cov = FloorCoverage(grid, i.resolution,
                                     (i.origin.position.x, i.origin.position.y))
            self.masks = {r: self.cov.room(info['bounds']) for r, info in self.rooms.items()}
        f = CostmapFilterInfo(type=0, filter_mask_topic='/coverage/keep_out', base=0.0,
                              multiplier=1.0)             # type 0 = keepout zones
        f.header.frame_id = 'map'
        self.pub_filter.publish(f)
        self.publish_keep_out()
        self.node.get_logger().info(f'floor coverage: map {i.width} x {i.height} received')

    def on_info(self, m):
        self.info = m

    def start(self, rooms, source, max_depth, fresh=True):
        """Begin crediting floor in `rooms`. source: 'objects' or 'hazards', the detector
        that has to have processed a frame. The arm must be in a survey pose.
        Returns (ok, reason)."""
        if self.cov is None:
            return False, 'no map received on /map'
        if self.info is None:
            return False, 'no camera_info received'
        B = self.camera_at(Time())
        if B is None:
            return False, 'camera pose unknown (no TF base_footprint -> camera_optical_frame)'
        k, n = self.info.k, self.node
        with self.lock:
            self.cam = Camera(self.info.width // STEP, self.info.height // STEP, k[0] / STEP,
                              k[4] / STEP, k[2] / STEP, k[5] / STEP, B, max_depth, border=2)
            self.active = list(rooms)
            if fresh:
                self.cov.forget(self.region())
            self.waiting.clear()
            self.source = source
        if self.looked_sub is None:         # the detectors send only while somebody listens
            self.looked_sub = n.create_subscription(Image, LOOKED[source], self.on_looked, 10,
                                                    callback_group=self.cb)
            self.scan_sub = n.create_subscription(LaserScan, '/scan', self.on_scan,
                                                  qos_profile_sensor_data, callback_group=self.cb)
        return True, ''

    def stop(self):
        """Stop crediting and keep the result in `report`."""
        with self.lock:
            if self.source is None:
                return
            self.source = None
            now = self.node.get_clock().now().nanoseconds * 1e-9
            for r in self.active:
                s = self.cov.stats(self.masks[r])
                if s['seen_m2'] > 0.5:
                    self.report[r] = {**s, 'time': now}
        for s in (self.looked_sub, self.scan_sub):
            if s is not None:
                self.node.destroy_subscription(s)
        self.looked_sub = self.scan_sub = None
        self.publish_keep_out()
        self.publish()

    def region(self):
        return np.logical_or.reduce([self.masks[r] for r in self.active])

    def on_scan(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last_scan is not None and 0 <= t - self.last_scan < 0.5:
            return
        try:
            q = self.tf.lookup_transform('map', m.header.frame_id,
                                         Time.from_msg(m.header.stamp),
                                         timeout=Duration(seconds=0.2)).transform
        except Exception:  # noqa: BLE001
            return
        self.last_scan = t
        a = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
        with self.lock:
            if self.source is not None:
                self.cov.add_scan(m.ranges, a, (q.translation.x, q.translation.y,
                                                yaw_of(q.rotation)))

    # -------------------------------------------------------------- crediting
    def on_looked(self, m):
        with self.lock:
            if self.source is None:
                return
            self.waiting.append(m)
            now, keep = self.node.get_clock().now(), []
            while self.waiting:
                m = self.waiting.popleft()
                pose = self.pose_at(m.header.stamp)
                B = self.camera_at(Time.from_msg(m.header.stamp))
                if pose is None or B is None:                          # TF may still arrive
                    if (now - Time.from_msg(m.header.stamp)).nanoseconds < 1.5e9:
                        keep.append(m)
                    continue
                if pose[3] > self.max_turn_rate:
                    continue
                self.cam.base_from_cam = B
                img = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
                self.cov.add_view(img, self.cam, pose[:3])
                self.credited.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            self.waiting.extend(keep)
        self.publish_keep_out(min_interval=1.0)
        self.publish(min_interval=0.7)

    def camera_at(self, when):
        """4x4 pose of the camera on the base (moves with the arm), or None."""
        try:
            t = self.tf.lookup_transform('base_footprint', 'camera_optical_frame', when).transform
        except Exception:  # noqa: BLE001 - any TF failure means "unknown"
            return None
        B = np.eye(4)
        B[:3, :3] = quat_matrix(t.rotation)
        B[:3, 3] = (t.translation.x, t.translation.y, t.translation.z)
        return B

    def pose_at(self, stamp):
        """(x, y, yaw, turn rate) of the base in the map when the image was taken, or None."""
        t1 = Time.from_msg(stamp)
        t0 = t1 - Duration(seconds=0.1)
        try:
            m = self.tf.lookup_transform('map', 'base_footprint', t1).transform
            a = self.tf.lookup_transform('odom', 'base_footprint', t0).transform
            b = self.tf.lookup_transform('odom', 'base_footprint', t1).transform
        except Exception:  # noqa: BLE001
            return None
        d = yaw_of(b.rotation) - yaw_of(a.rotation)
        rate = abs(math.atan2(math.sin(d), math.cos(d))) / 0.1
        return m.translation.x, m.translation.y, yaw_of(m.rotation), rate

    def picked_up(self, x, y):
        """The object at (x, y) in the map is in the gripper: its no-go zone goes."""
        if self.cov is not None:
            with self.lock:
                self.cov.remove_low(x, y)
            self.publish_keep_out()

    # -------------------------------------------------------------- outputs
    def grid_msg(self, cells):
        m = OccupancyGrid()
        m.header.frame_id, m.header.stamp = 'map', self.node.get_clock().now().to_msg()
        m.info = self.map_info
        m.data = cells.ravel().tolist()
        return m

    def publish_keep_out(self, min_interval=0.0):
        now = self.node.get_clock().now()
        with self.lock:
            low = self.cov.low.tobytes()
            if low == self.low_sent or (self.keep_time is not None and min_interval and
                                        (now - self.keep_time).nanoseconds < min_interval * 1e9):
                return
            self.low_sent, self.keep_time = low, now
            grid = self.cov.keep_out()
        self.pub_keep.publish(self.grid_msg(grid))

    def status(self):
        with self.lock:
            live = {r: self.cov.stats(self.masks[r]) for r in self.active} \
                if self.source is not None else {}
        out = {}
        for r, s in {**self.report, **live}.items():
            out[r] = {'percent': round(s['percent'], 1), 'seen_m2': round(s['seen_m2'], 2),
                      'left_m2': round(s['left_m2'], 2), 'searching': r in live,
                      'left': [[round(float(v), 2) for v in p] for p in s['patches'][:6]]}
        return out

    def publish(self, min_interval=0.0):
        if self.cov is None:
            return
        now = self.node.get_clock().now()
        if self.last_pub is not None and min_interval and \
                (now - self.last_pub).nanoseconds * 1e-9 < min_interval:
            return
        self.last_pub = now
        with self.lock:
            occ = self.cov.as_occupancy(self.region() if self.active
                                        else np.zeros_like(self.cov.seen))
        self.pub_floor.publish(self.grid_msg(occ))
        self.pub_status.publish(String(data=json.dumps(self.status())))
