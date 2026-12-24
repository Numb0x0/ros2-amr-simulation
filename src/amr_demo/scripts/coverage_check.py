#!/usr/bin/env python3
"""Is the robot's floor coverage true? Independent check against Gazebo.

Runs beside a mission. Records the robot's TRUE pose (simulator) and the camera pose on the
arm, then computes with the TRUE furniture (world file) which floor was really in view, by
exact ray casting. Finally compares this with the map the robot published on
/coverage/floor. Nothing here is available to the robot.

    python3 coverage_check.py <room> <out prefix> [stop file]
Stops when the stop file appears (or after Ctrl-C) and writes <prefix>.png and a summary.
"""
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
G = 0.05                                        # raster, m


# ---------------------------------------------------------------- true world
def world_solids(path, skip=('red_', 'green_', 'blue_')):
    """Boxes and cylinders of the world: [kind, x, y, z, yaw, hx, hy, hz]."""
    def pose(e):
        p = e.find('pose')
        return [float(v) for v in p.text.split()] if p is not None and p.text else [0.0] * 6
    out = []
    for m in ET.parse(path).getroot().iter('model'):
        if m.get('name').startswith(skip):
            continue
        for v in m.findall('link/visual'):
            a, b, g = pose(m), pose(v), v.find('geometry')
            c, s = math.cos(a[5]), math.sin(a[5])
            x, y, z = a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]
            if g.find('box') is not None:
                h = [float(q) / 2 for q in g.find('box/size').text.split()]
                kind = 0
            elif g.find('cylinder') is not None:
                r = float(g.find('cylinder/radius').text)
                h, kind = [r, r, float(g.find('cylinder/length').text) / 2], 1
            else:
                continue
            if h[2] > 0.004:                      # floor tiles and markings are floor
                out.append([kind, x, y, z, a[5] + b[5], *h])
    return np.array(out)


def local(solid, x, y):
    c, s = math.cos(solid[4]), math.sin(solid[4])
    return c * (x - solid[1]) + s * (y - solid[2]), -s * (x - solid[1]) + c * (y - solid[2])


class TrueFloor:
    """The floor of a room on which a 4 cm object could lie, and what was seen of it."""

    def __init__(self, bounds, solids):
        import cv2
        x0, x1, y0, y1 = bounds
        self.X, self.Y = np.meshgrid(np.arange(x0 + 0.1 + G / 2, x1 - 0.1, G),
                                     np.arange(y0 + 0.1 + G / 2, y1 - 0.1, G))
        free = np.ones(self.X.shape, bool)
        for s in solids:
            if s[3] - s[7] > 0.06:                # raised: table tops
                continue
            lx, ly = local(s, self.X, self.Y)
            free &= ~(np.hypot(lx, ly) < s[5] + 0.02 if s[0] else
                      (np.abs(lx) < s[5] + 0.02) & (np.abs(ly) < s[6] + 0.02))
        n, lab = cv2.connectedComponents(free.astype(np.uint8), connectivity=4)
        self.free = lab == 1 + np.argmax(np.bincount(lab.ravel())[1:])   # not inside a table skirt
        self.seen = np.zeros_like(free)
        self.solids = solids

    def add(self, T, k, size, depth):
        """T: camera optical frame -> world; k: fx, fy, cx, cy; size: (w, h) in px."""
        o = T[:3, 3]
        i = np.nonzero(self.free & ~self.seen)
        q = np.stack([self.X[i], self.Y[i], np.full(len(i[0]), 0.02)], -1)
        c = (q - o) @ T[:3, :3]
        z = np.where(c[:, 2] > 0.1, c[:, 2], 1.0)
        u, v = c[:, 0] / z * k[0] + k[2], c[:, 1] / z * k[1] + k[3]
        ok = (c[:, 2] > 0.1) & (c[:, 2] < depth) & (u > 4) & (u < size[0] - 4) & (v > 4) & \
            (v < size[1] - 4)
        j = np.nonzero(ok)[0]
        d = q[j] - o
        d = np.where(np.abs(d) < 1e-9, 1e-9, d)
        vis = np.ones(len(j), bool)
        for s in self.solids:
            if math.hypot(s[1] - o[0], s[2] - o[1]) - math.hypot(s[5], s[6]) > depth * 1.4 + 0.5:
                continue
            ox, oy = local(s, o[0], o[1])
            co, si = math.cos(s[4]), math.sin(s[4])
            dx, dy = co * d[:, 0] + si * d[:, 1], -si * d[:, 0] + co * d[:, 1]
            with np.errstate(divide='ignore', invalid='ignore'):
                a, b = (s[3] - s[7] - o[2]) / d[:, 2], (s[3] + s[7] - o[2]) / d[:, 2]
                t0, t1 = np.maximum(np.minimum(a, b), 0), np.minimum(np.maximum(a, b), 1)
                if s[0]:
                    A, B, C = dx * dx + dy * dy, ox * dx + oy * dy, ox * ox + oy * oy - s[5] ** 2
                    D = B * B - A * C
                    r = np.sqrt(np.maximum(D, 0))
                    t0, t1 = np.maximum(t0, (-B - r) / A), np.minimum(t1, (-B + r) / A)
                    t1 = np.where(D < 0, -1, t1)
                else:
                    for p, e, h in ((ox, dx, s[5]), (oy, dy, s[6])):
                        a, b = (-h - p) / e, (h - p) / e
                        t0 = np.maximum(t0, np.minimum(a, b))
                        t1 = np.minimum(t1, np.maximum(a, b))
            vis &= ~(t1 - t0 > 1e-6)
        self.seen[i[0][j[vis]], i[1][j[vis]]] = True


# ---------------------------------------------------------------- recording
def record(stop):
    """[(t, base pose, base <- camera 4x4)] until `stop` exists, camera info, last floor map."""
    import rclpy
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo
    from tf2_ros import Buffer, TransformListener

    from amr_demo.floor_watch import quat_matrix, yaw_of
    from straightness_test import add_truth_publisher
    add_truth_publisher('amr_building', 'amr')
    bridge = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
                               '/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rclpy.init()
    n = Node('coverage_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
    tf = Buffer()
    TransformListener(tf, n)
    rows, box = [], {}

    def truth(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if rows and t - rows[-1][0] < 0.15:
            return
        try:
            q = tf.lookup_transform('base_footprint', 'camera_optical_frame', Time()).transform
        except Exception:  # noqa: BLE001
            return
        B = np.eye(4)
        B[:3, :3] = quat_matrix(q.rotation)
        B[:3, 3] = q.translation.x, q.translation.y, q.translation.z
        p = m.pose.pose
        rows.append((t, p.position.x, p.position.y, yaw_of(p.orientation), B))
    n.create_subscription(Odometry, '/ground_truth/odom', truth, 20)
    n.create_subscription(CameraInfo, '/camera/camera_info', lambda m: box.update(info=m), 5)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(OccupancyGrid, '/coverage/floor', lambda m: box.update(floor=m), latched)
    print('recording', flush=True)
    try:
        while not (stop and os.path.exists(stop)):
            rclpy.spin_once(n, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    bridge.terminate()
    return rows, box.get('info'), box.get('floor')


def main():
    room, prefix = sys.argv[1], sys.argv[2]
    stop = sys.argv[3] if len(sys.argv) > 3 else None
    import cv2

    from amr_demo.floor_coverage import matrix
    sem = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'rooms.yaml')))
    solids = world_solids(os.path.join(HERE, '..', 'worlds', 'amr_building.sdf'))
    floor = TrueFloor(sem['rooms'][room]['bounds'], solids)
    depth = float(os.environ.get('DEPTH', '2.9'))
    rows, info, belief = record(stop)
    if not rows or info is None or belief is None:
        sys.exit(f'nothing to compare: {len(rows)} poses, camera {info is not None}, '
                 f'floor map {belief is not None}')
    last, used, chassis = None, 0, np.zeros_like(floor.free)
    for a, b in zip(rows, rows[1:]):
        t, x, y, yaw, B = b
        lx = (floor.X - x) * math.cos(yaw) + (floor.Y - y) * math.sin(yaw)
        ly = -(floor.X - x) * math.sin(yaw) + (floor.Y - y) * math.cos(yaw)
        chassis |= (np.abs(lx) < 0.235) & (np.abs(ly) < 0.175) & floor.free
        rate = abs(math.remainder(yaw - a[3], 2 * math.pi)) / max(1e-3, t - a[0])
        level = B[2, 2] < -0.05 and B[0, 2] > 0.5 and abs(B[1, 2]) < 0.05 and 0.18 < B[0, 3] < 0.26
        if rate > 0.35 or not level:                # turning, or the arm is not in the survey pose
            continue
        if last and math.hypot(x - last[0], y - last[1]) < 0.04 and \
                abs(math.remainder(yaw - last[2], 2 * math.pi)) < 0.03:
            continue
        last = (x, y, yaw)
        used += 1
        floor.add(matrix(x, y, yaw) @ B, (info.k[0], info.k[4], info.k[2], info.k[5]),
                  (info.width, info.height), depth)
    g = np.array(belief.data, np.int8).reshape(belief.info.height, belief.info.width)
    o = belief.info.origin.position
    i = np.clip(((floor.X - o.x) / belief.info.resolution).astype(int), 0, g.shape[1] - 1)
    j = np.clip(((floor.Y - o.y) / belief.info.resolution).astype(int), 0, g.shape[0] - 1)
    said = (g[j, i] == 1) & floor.free
    true = floor.seen & floor.free
    near = cv2.dilate(true.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0   # 5 cm pose error
    a = G * G
    print(f'Room {room}: {len(rows)} poses, {used} different views, credited range {depth} m')
    print(f'  true free floor        {floor.free.sum() * a:6.2f} m2')
    print(f'  really seen            {100 * true.sum() / floor.free.sum():6.1f} %')
    print(f'  robot says seen        {100 * said.sum() / floor.free.sum():6.1f} %')
    print(f'  said seen but was not  {100 * (said & ~true).sum() / floor.free.sum():6.1f} %  '
          f'({100 * (said & ~near).sum() / floor.free.sum():.1f} % when 5 cm of position error '
          'is allowed)')
    print(f'  chassis drove over     {100 * chassis.sum() / floor.free.sum():6.1f} %')
    im = np.full((*floor.free.shape, 3), 255, np.uint8)
    im[~floor.free] = (70, 70, 70)
    im[true & said], im[true & ~said] = (205, 170, 120), (150, 220, 220)
    im[floor.free & ~true & ~said], im[said & ~true] = (70, 70, 225), (200, 60, 200)
    im = cv2.resize(im[::-1], None, fx=7, fy=7, interpolation=cv2.INTER_NEAREST)
    pts = np.array([[(x - floor.X[0, 0]) / G * 7, im.shape[0] - (y - floor.Y[0, 0]) / G * 7]
                    for _, x, y, _, _ in rows], np.int32)
    cv2.polylines(im, [pts], False, (0, 0, 0), 2, cv2.LINE_AA)
    cv2.imwrite(prefix + '.png', im)
    np.savez_compressed(prefix + '.npz', free=floor.free, true=true, said=said,
                        path=np.array([r[:4] for r in rows]))


if __name__ == '__main__':
    main()
