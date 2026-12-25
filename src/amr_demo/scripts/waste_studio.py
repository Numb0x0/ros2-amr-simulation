#!/usr/bin/env python3
"""Photo studio for generated waste items: labelled pictures without labelling by hand.

    python3 gen_waste_models.py --studio /tmp/studio/models 12
    python3 waste_studio.py /tmp/studio/models out.npz --views 4 --light 0
    python3 waste_studio.py /tmp/studio/models range.csv --range-test 60     (see range_test)

Every item stands on its own piece of floor (random colour, random direction). Cameras with
the settings of the robot's wrist camera fly around it. Each picture goes through the code
that also runs on the robot (small_objects.py: depth -> region -> cut-out), so the classifier
is trained on exactly the kind of picture it will get. The label is known because the studio
knows which item stands where ("domain randomisation": light, floor, direction, distance).

Output npz: img, msk (JPEG / PNG bytes one after the other, img_end = where each one ends),
family, seed, material, px (true size of the cut-out in pixels), range_m, pitch. Needs ROS 2 + Gazebo; nothing else may use the topics
/studio/*.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import CameraInfo, Image

from amr_demo.small_objects import BACKGROUND, DepthRays, cut_out, find_small_objects

W, H, FOV = 480, 360, 1.204                     # as in urdf/amr_cad.urdf.xacro
CELL, CAMS, STORE = 0.62, 4, 144


def floor_texture(rng, path):
    base = np.array([rng.uniform(60, 240) for _ in range(3)])
    if rng.random() < 0.6:                      # mostly dull floors
        base = base.mean() + (base - base.mean()) * rng.uniform(0.05, 0.5)
    t = np.full((128, 128, 3), base, np.float32)
    kind = rng.integers(4)
    if kind == 0:                               # tiles
        for k in range(0, 128, 32):
            t[k:k + 2] *= 0.75
            t[:, k:k + 2] *= 0.75
    elif kind == 1:                             # boards
        for k in range(0, 128, 21):
            t[k:k + 21] *= rng.uniform(0.86, 1.1)
            t[k] *= 0.6
    t += rng.normal(0, rng.uniform(1, 10), t.shape[:2] + (1,))
    if kind == 2:
        t += cv2.GaussianBlur(rng.normal(0, 60, t.shape[:2]).astype(np.float32), (0, 0), 5)[:, :, None]
    cv2.imwrite(path, np.clip(t, 0, 255).astype(np.uint8))


def make_world(models, items, rng, path, plain):
    n = len(items)
    cols = int(math.ceil(math.sqrt(n)))
    place = []
    if plain:                                   # light of the building world
        amb, sun, dr, shadow = 0.6, 0.8, (-0.4, 0.2, -0.9), False
    else:
        amb, sun = rng.uniform(0.35, 0.85), rng.uniform(0.35, 1.0)
        a, e = rng.uniform(0, 2 * math.pi), rng.uniform(0.0, 0.9)
        dr, shadow = (e * math.cos(a), e * math.sin(a), -1.0), False    # shadows: 15 times slower
    warm = rng.uniform(0.88, 1.0, 3) if not plain else np.ones(3)
    tex = os.path.dirname(path)
    for k in range(10):
        floor_texture(rng, f'{tex}/floor{k}.png')
    body = ''
    for k, it in enumerate(items):
        x, y = (k % cols) * CELL, (k // cols) * CELL
        yaw = rng.uniform(-math.pi, math.pi)
        place.append((x, y, yaw))
        body += (f'\n<model name="f{k}"><static>true</static><pose>{x} {y} -0.005 0 0 0</pose><link name="l">'
                 f'<visual name="v"><geometry><box><size>{CELL} {CELL} 0.01</size></box></geometry><material>'
                 f'<diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular><pbr><metal><albedo_map>{tex}/floor{rng.integers(10)}.png'
                 '</albedo_map><roughness>0.9</roughness><metalness>0</metalness></metal></pbr></material></visual>'
                 '</link></model>'
                 f'\n<include><uri>file://{models}/{it["name"]}</uri><name>i{k}</name>'
                 f'<pose>{x} {y} {it["size"][2] / 2 + 0.0003} 0 0 {yaw}</pose></include>')
    for c in range(CAMS):
        body += (f'\n<model name="cam{c}"><static>true</static><pose>{-1 - c} -1 1 0 0 0</pose><link name="l">'
                 f'<sensor name="s" type="rgbd_camera"><topic>studio/cam{c}</topic><update_rate>12</update_rate>'
                 f'<always_on>true</always_on><camera><horizontal_fov>{FOV}</horizontal_fov><image><width>{W}</width>'
                 f'<height>{H}</height><format>R8G8B8</format></image><clip><near>0.07</near><far>6.0</far></clip>'
                 '<depth_camera><clip><near>0.07</near><far>6.0</far></clip></depth_camera></camera></sensor></link></model>')
    s = ' '.join(f'{sun * w:.3f}' for w in warm)
    with open(path, 'w') as fh:
        fh.write(f'''<?xml version="1.0"?><sdf version="1.9"><world name="studio">
<physics name="p" type="ignored"><max_step_size>0.01</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<scene><ambient>{amb:.3f} {amb:.3f} {amb:.3f} 1</ambient><background>0.7 0.75 0.8 1</background><shadows>{str(shadow).lower()}</shadows></scene>
<light type="directional" name="sun"><cast_shadows>{str(shadow).lower()}</cast_shadows><pose>0 0 10 0 0 0</pose>
<diffuse>{s} 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>{dr[0]:.3f} {dr[1]:.3f} {dr[2]:.3f}</direction></light>
{body}
</world></sdf>''')
    return place


def rpy_matrix(pitch, yaw):
    cp, sp, cy, sy = math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, -sy, cy * sp], [sy * cp, cy, sy * sp], [-sp, 0, cp]])


OPTICAL = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)       # camera link <- optical frame


class Studio(Node):
    def __init__(self):
        super().__init__('waste_studio')
        self.rgb, self.dep, self.info = {}, {}, None
        for c in range(CAMS):
            self.create_subscription(Image, f'/studio/cam{c}/image', lambda m, c=c: self.rgb.__setitem__(c, m),
                                     qos_profile_sensor_data)
            self.create_subscription(Image, f'/studio/cam{c}/depth_image', lambda m, c=c: self.dep.__setitem__(c, m),
                                     qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/studio/cam0/camera_info', lambda m: setattr(self, 'info', m), 5)
        self.cli = self.create_client(SetEntityPose, '/world/studio/set_pose')

    def spin(self, cond, timeout):
        t = time.monotonic()
        while not cond() and time.monotonic() - t < timeout:
            rclpy.spin_once(self, timeout_sec=0.02)
        return cond()

    def move(self, poses):
        fs = []
        for c, (p, pitch, yaw) in enumerate(poses):
            r = SetEntityPose.Request()
            r.entity.name, r.entity.type = f'cam{c}', 2
            r.pose.position.x, r.pose.position.y, r.pose.position.z = map(float, p)
            cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
            q = r.pose.orientation
            q.w, q.x, q.y, q.z = cy * cp, -sy * sp, cy * sp, sy * cp
            fs.append(self.cli.call_async(r))
        return self.spin(lambda: all(f.done() for f in fs), 10) and all(f.result().success for f in fs)


def range_test(n, items, place, rays, rng, shots, out):
    """How far away does depth alone find an item? Camera height and angle as in the survey pose
    of the robot (0.555 m, 35 deg down). Every item that must be in the picture is looked up in
    the result; the share found is the sensor model for counting floor as searched."""
    rows, false = [], 0
    xs, ys = [p[0] for p in place], [p[1] for p in place]
    for s in range(shots):
        poses = [((rng.uniform(min(xs), max(xs)), rng.uniform(min(ys), max(ys)), 0.555), math.radians(35),
                  rng.uniform(-math.pi, math.pi)) for _ in range(CAMS)]
        if not n.move(poses):
            continue
        t_now = max(stamp(m) for m in n.dep.values())
        if not n.spin(lambda: all(c in n.dep and stamp(n.dep[c]) > t_now + 0.25 for c in range(CAMS)), 20):
            continue
        for c, (p, pitch, yaw) in enumerate(poses):
            B = np.eye(4)
            B[:3, :3], B[:3, 3] = rpy_matrix(pitch, yaw) @ OPTICAL, p
            obs = find_small_objects(image(n.dep[c]), rays, B, max_range=3.2)
            left = list(obs)
            for it, (x, y, _) in zip(items, place):
                q = B[:3, :3].T @ (np.array([x, y, it['size'][2] / 2]) - B[:3, 3])
                if not 0.5 < q[2] < 3.2:
                    continue
                u, v = rays.cx + rays.fx * q[0] / q[2], rays.cy + rays.fy * q[1] / q[2]
                m = 6 + rays.fx * 0.07 / q[2]
                if not (m < u < W - m and m < v < H - m):
                    continue
                near = [o for o in left if math.hypot(o.x - x, o.y - y) < 0.10]
                rows.append((it['family'], round(float(q[2]), 3), int(bool(near)),
                             round(math.hypot(near[0].x - x, near[0].y - y), 4) if near else '',
                             it['size'][2]))
                for o in near:
                    left.remove(o)
            false += sum(1 for o in left if all(math.hypot(o.x - x, o.y - y) > 0.25 for x, y, _ in place))
    with open(out, 'w') as fh:
        fh.write('family,depth_m,found,position_error_m,height_m\n')
        fh.writelines(','.join(map(str, r)) + '\n' for r in rows)
    d, f = np.array([r[1] for r in rows]), np.array([r[2] for r in rows])
    print('depth (m)   looked for   found')
    for a in np.arange(0.6, 3.2, 0.2):
        k = (d >= a) & (d < a + 0.2)
        if k.sum():
            miss = sorted({r[0] for r, kk in zip(rows, k) if kk and not r[2]})
            print(f'{a:.1f} - {a + 0.2:.1f}   {k.sum():6d}      {100 * f[k].mean():5.1f} %   missed: {", ".join(miss)}')
    print(f'{false} detections where nothing stands, in {shots * CAMS} pictures')


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def unpack(z):
    """npz -> N x S x S x 4 (BGR + mask)."""
    out = []
    for name, flag in (('img', cv2.IMREAD_COLOR), ('msk', cv2.IMREAD_GRAYSCALE)):
        e = np.concatenate([[0], z[name + '_end']])
        b = z[name]
        out.append(np.stack([cv2.imdecode(b[i:j], flag) for i, j in zip(e[:-1], e[1:])]))
    return np.concatenate([out[0], out[1][..., None]], axis=3)


def image(m):
    a = np.frombuffer(m.data, np.uint8)
    if m.encoding == '32FC1':
        return np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
    return cv2.cvtColor(a.reshape(m.height, m.width, 3), cv2.COLOR_RGB2BGR)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('models')
    ap.add_argument('out')
    ap.add_argument('--views', type=int, default=4)
    ap.add_argument('--light', type=int, default=0, help='random seed; -1 = light of the building')
    ap.add_argument('--near', type=float, default=0.15)
    ap.add_argument('--far', type=float, default=0.60)
    ap.add_argument('--pitch', type=float, nargs=2, default=(25, 88))
    ap.add_argument('--save-frames', default='')
    ap.add_argument('--range-test', type=int, default=0, metavar='SHOTS')
    a = ap.parse_args()
    items = json.load(open(os.path.join(a.models, 'index.json')))
    rng = np.random.default_rng(1000 + a.light)
    work = os.path.abspath(a.out) + '.work'
    os.makedirs(work, exist_ok=True)
    place = make_world(os.path.abspath(a.models), items, rng, f'{work}/studio.sdf', a.light < 0)
    log = open(f'{work}/gz.log', 'w')
    ps = [subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', f'{work}/studio.sdf'], stdout=log, stderr=log,
                           start_new_session=True)]
    br = ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', '/world/studio/set_pose@ros_gz_interfaces/srv/SetEntityPose',
          '/studio/cam0/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']
    for c in range(CAMS):
        br += [f'/studio/cam{c}/image@sensor_msgs/msg/Image[gz.msgs.Image',
               f'/studio/cam{c}/depth_image@sensor_msgs/msg/Image[gz.msgs.Image']
    ps.append(subprocess.Popen(br, stdout=log, stderr=log, start_new_session=True))
    rclpy.init()
    n = Studio()
    img, msk = [], []
    data = {k: [] for k in ('family', 'seed', 'material', 'px', 'range_m', 'pitch', 'pos_err', 'size_err', 'yaw_err')}
    miss = wrong = 0
    try:
        if not (n.cli.wait_for_service(60) and n.spin(lambda: n.info is not None and len(n.dep) == CAMS, 120)):
            sys.exit(f'studio did not start: see {work}/gz.log')
        rays = DepthRays.from_info(n.info)
        if a.range_test:
            range_test(n, items, place, rays, rng, a.range_test, a.out)
            return
        jobs = [(k, v) for v in range(a.views) for k in range(len(items))]
        t0 = time.time()
        for s in range(0, len(jobs), CAMS):
            part = jobs[s:s + CAMS]
            poses = []
            for k, _ in part:
                x, y, _ = place[k]
                d = math.exp(rng.uniform(math.log(a.near), math.log(a.far)))
                pitch, az = math.radians(rng.uniform(*a.pitch)), rng.uniform(-math.pi, math.pi)
                aim = np.array([x + rng.normal(0, 0.012), y + rng.normal(0, 0.012), items[k]['size'][2] / 2])
                R = rpy_matrix(pitch, az)
                poses.append((aim - d * R[:, 0], pitch, az))
            if not n.move(poses):
                print('set_pose failed', flush=True)
                continue
            # Pictures already on their way still show the old view (that gave wrong labels when the
            # simulation ran at full speed): wait for time stamps well after the move.
            t_now = max(stamp(m) for m in n.dep.values())
            ok = n.spin(lambda: all(c in n.rgb and c in n.dep and stamp(n.rgb[c]) > t_now + 0.25
                                    and stamp(n.rgb[c]) == stamp(n.dep[c]) for c in range(len(part))), 20)
            if not ok:
                print('no fresh picture', flush=True)
                continue
            for c, (k, _) in enumerate(part):
                bgr, dep = image(n.rgb[c]), image(n.dep[c])
                p, pitch, yaw = poses[c]
                B = np.eye(4)
                B[:3, :3], B[:3, 3] = rpy_matrix(pitch, yaw) @ OPTICAL, p
                x, y, th = place[k]
                obs = [o for o in find_small_objects(dep, rays, B) if math.hypot(o.x - x, o.y - y) < 0.05]
                if a.save_frames and s < 400:
                    dbg = bgr.copy()
                    for o in obs:
                        cv2.rectangle(dbg, o.box[:2], (o.box[0] + o.box[2], o.box[1] + o.box[3]),
                                      (0, 0, 255) if o.complete else (0, 160, 255), 1)
                    cv2.putText(dbg, items[k]['name'], (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
                    os.makedirs(a.save_frames, exist_ok=True)
                    cv2.imwrite(f'{a.save_frames}/{s + c:05d}.jpg', dbg)
                if not obs:
                    miss += 1
                    continue
                o = obs[0]
                it, w = items[k], items[k]['size']
                if o.complete and (abs(o.top - w[2]) > 0.008 or o.length > math.hypot(w[0], w[1]) + 0.01):
                    wrong += 1                  # not the item that should stand here
                    continue
                full = cut_out(bgr, o, fill=False)
                one = cut_out(np.full_like(bgr, 255), o, background=(0, 0, 0))[:, :, 0]
                px = full.shape[0]
                S = STORE
                f = cv2.INTER_AREA if px > S else cv2.INTER_LINEAR
                img.append(cv2.imencode('.jpg', cv2.resize(full, (S, S), interpolation=f),
                                        [cv2.IMWRITE_JPEG_QUALITY, 93])[1].tobytes())
                msk.append(cv2.imencode('.png', cv2.resize(one, (S, S), interpolation=f))[1].tobytes())
                dy = (o.yaw - th + math.pi / 2) % math.pi - math.pi / 2
                for key, val in (('family', it['family']), ('seed', int(it['name'].rsplit('_', 1)[1])),
                                 ('material', it['material']), ('px', max(o.box[2:])), ('range_m', o.range_m),
                                 ('pitch', math.degrees(pitch)), ('pos_err', math.hypot(o.x - x, o.y - y)),
                                 ('size_err', (o.length - w[0], o.width - w[1], o.top - w[2])),
                                 ('yaw_err', math.degrees(dy) if w[0] > 1.25 * w[1] else np.nan)):
                    data[key].append(val)
            if (s // CAMS) % 50 == 0:
                print(f'{s}/{len(jobs)}  {time.time() - t0:.0f} s, not found {miss}', flush=True)
    finally:
        for p in ps:
            try:
                os.killpg(p.pid, 15)
            except ProcessLookupError:
                pass
        subprocess.run(['pkill', '-9', '-f', f'{work}/studio.sdf'])
    np.savez(a.out, **{k: np.array(v) for k, v in data.items()}, background=np.array(BACKGROUND),
             img=np.frombuffer(b''.join(img), np.uint8), img_end=np.cumsum([len(b) for b in img]),
             msk=np.frombuffer(b''.join(msk), np.uint8), msk_end=np.cumsum([len(b) for b in msk]))
    print(f'{len(img)} pictures; item not found in {miss}, unexpected size in {wrong} of {len(jobs)}')


if __name__ == '__main__':
    main()
