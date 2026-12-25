"""Sorting waste: find every small object in a room, name its material, put it into the right
compartment of the sorting station. Helper owned by the mission executive.

  SURVEY    look at all floor (floor_coverage.py); the waste detector reports every small object
            it sees by depth, whatever it is; sightings within 0.25 m are one object
  APPROACH  nearest object first; stand 0.345 m in front of it
  IDENTIFY  hold the camera 0.2 m above it and let the network name the material. Below the
            threshold turn the hand by 90 deg and look from another side, up to three views
  DECIDE    sure and one of the four materials -> pick it; not sure, not waste, too wide or
            perhaps a small animal (hazard_detector.py) -> leave it where it is and say so.
            A wrong item spoils a whole compartment of clean material, an item left behind
            costs one more walk, so doubt means "leave it"
  PICK      hand across the short side, height and force by shape and material
  DOCK      square to the station with the lidar, slide sideways to the compartment (mecanum
            wheels), raise the hand before driving up
  DROP      release, then look into the compartment with the camera
  AGAIN     objects that something stood in front of are tried again after others are gone; if
            one is no longer where it was, the robot looks at the whole room once more
  REPORT    what went where, what is left and why; also as JSON on /waste/report

Nothing here uses the simulator's positions or labels.
"""
import collections
import json
import math
import os
import statistics
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from amr_demo.timing import Deadline
from amr_demo.waste_classifier import STREAMS, fuse

SAME = 0.25             # m   sightings closer than this are one object
VIEWS = ('over', 'over_left', 'over_right')
GONE = ('sorted', 'lost', 'unconfirmed')            # no longer at the place where it was seen
RGB = {'paper': (0.8, 0.6, 0.3), 'plastic': (0.9, 0.8, 0.1), 'metal': (0.4, 0.5, 0.8),
       'glass': (0.3, 0.7, 0.4), 'other': (0.5, 0.5, 0.5), None: (1.0, 1.0, 1.0)}


def merge_sightings(known, seen, same=SAME):
    """Add one frame of sightings [(x, y, range)] to the list of known objects (dicts with x, y,
    n, w). Near sightings count more: the position error grows with the distance."""
    for x, y, r in seen:
        w = 1.0 / max(r, 0.3) ** 2
        here = [k for k in known if k['status'] not in GONE]       # what lies there now is new
        best = min(here, key=lambda k: math.hypot(k['x'] - x, k['y'] - y), default=None)
        if best is not None and math.hypot(best['x'] - x, best['y'] - y) < same:
            best['n'] += 1
            if best['status'] == 'found':
                best['w'] += w
                best['x'] += (x - best['x']) * w / best['w']
                best['y'] += (y - best['y']) * w / best['w']
        else:
            known.append({'x': x, 'y': y, 'n': 1, 'w': w, 'status': 'found', 'material': None,
                          'p': None, 'note': ''})
    return known


def add_neighbours(known, seen, apart=0.045):
    """From a distance two things side by side look like one, so sightings within SAME count as
    one object. The view from above tells them apart: everything seen there [(x, y)] that is not
    on the list yet gets its own entry."""
    for x, y in seen:
        if all(k['status'] in GONE or math.hypot(k['x'] - x, k['y'] - y) > apart for k in known):
            known.append({'x': x, 'y': y, 'n': 3, 'w': 1.0 / 0.3 ** 2, 'status': 'found',
                          'material': None, 'p': None, 'note': ''})
    return known


def alive(views, enough=2):
    """Is the small thing in front of the camera an animal? views: one list per direction from
    which the robot looked; it holds the highest confidence of the animal detector at that place
    for every picture (0 = nothing). True / False / None = look from another side first.

    One look can deceive: from straight above a bottle was once a "bird, 52 %", with the material
    network at "plastic, 100 %". A false alarm depends on the view, an animal does not. So any
    suspicion asks for a second direction, and two directions have to agree."""
    suspicious = sum(1 for v in views if any(v))
    clear = sum(1 for v in views if len(v) >= enough and not any(v))
    if suspicious >= 2:
        return True
    return None if suspicious and not clear else False


class WasteSorter:
    def __init__(self, ex):
        self.ex = ex
        self.station = ex.sem.get('station')
        share = get_package_share_directory('amr_demo')
        with open(os.path.join(share, 'config', 'waste.yaml')) as fh:
            self.cfg = yaml.safe_load(fh)
        try:
            with open(os.path.join(share, 'models', 'waste_lite0.json')) as fh:
                self.sure = json.load(fh)['threshold']
        except OSError:
            self.sure = 0.8
        self.frames = collections.deque(maxlen=60)
        self.known, self.rooms = [], []
        self.collecting = False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        ex.create_subscription(String, '/perception/items', self.on_items, 10,
                               callback_group=ex.cb)
        self.pub_target = ex.create_publisher(PointStamped, '/perception/target_item', latched)
        self.pub_inside = ex.create_publisher(Float32MultiArray, '/perception/look_inside', latched)
        self.pub_report = ex.create_publisher(String, '/waste/report', latched)
        self.pub_marks = ex.create_publisher(MarkerArray, '/waste/markers', latched)
        self.release_cli = ex.create_client(Trigger, '/manipulation/release',
                                            callback_group=ex.cb)

    # ------------------------------------------------------------------ sightings
    def on_items(self, msg):
        try:
            f = json.loads(msg.data)
        except ValueError:
            return
        self.frames.append(f)
        if self.collecting:
            merge_sightings(self.known, [
                (*i['map'], i['range_m']) for i in f['items']
                if i['complete'] and 'map' in i and self.ex.room_of(*i['map']) in self.rooms])

    def aim(self, odom_xy):
        """Tell the detector which object the pose topics are about (None: no object)."""
        m = PointStamped()
        m.header.frame_id = 'odom'
        m.point.x, m.point.y = map(float, odom_xy) if odom_xy else (math.nan, math.nan)
        self.pub_target.publish(m)
        self.ex.dets = []

    def to_odom(self, x, y):
        try:
            p = self.ex.tf.transform(self.ex.pose_stamped('map', x, y, 0.0), 'odom').pose.position
            return p.x, p.y
        except Exception:  # noqa: BLE001
            return None

    def fresh(self, n, settle=0.4, timeout=8.0):
        """The next n detector frames taken after the robot has come to rest."""
        since = self.ex.get_clock().now().nanoseconds * 1e-9 + settle
        limit = Deadline(self.ex, timeout)
        while not limit.over():
            self.ex.check_estop()
            out = [f for f in list(self.frames) if f['stamp'] > since]
            if len(out) >= n:
                return out[:n]
            time.sleep(0.05)
        return [f for f in list(self.frames) if f['stamp'] > since]

    # ------------------------------------------------------------------ mission
    def run(self, task, step, fail, t_start):
        ex, rooms, only, pick = self.ex, task['rooms'], task['only'], task['pick']
        if ex.holding:
            return fail('PICK', f'I am already holding the {ex.holding}')
        if pick and not self.station:
            return fail('STATION', 'no sorting station in the building plan')
        self.known, self.rooms = [], rooms
        ex.set_target('none')
        self.aim(None)
        self.collecting = True
        looks, moved = 1, False
        try:
            why = self.look(rooms, step)
            done = [r for r in rooms if r in ex.floor.status()]
            if not done:
                ex.arm_pose('tuck')
                return fail('SEARCH', why or 'no room could be searched')
            while True:
                left = [k for k in self.known if k['status'] == 'found' and k['n'] >= 3]
                blocked = [k for k in self.known if k['status'] == 'blocked']
                if not left and blocked and moved:   # something is gone: the way may be free now
                    for k in blocked:
                        k['status'] = 'found'
                    moved = False
                    continue
                if not left and looks < 2 and any(k['status'] in ('lost', 'unconfirmed')
                                                  for k in self.known):
                    looks += 1
                    step('SEARCH', 'an object is not where it should be, looking again')
                    self.look(rooms, step)
                    continue
                if not left:
                    break
                p = ex.robot_pose() or (0.0, 0.0, 0.0)
                here = ex.room_of(p[0], p[1])
                it = min(left, key=lambda k: (ex.room_of(k['x'], k['y']) != here,
                                              math.hypot(k['x'] - p[0], k['y'] - p[1])))
                self.handle(it, only, pick, step)
                moved = moved or it['status'] in GONE
                self.publish()
                if ex.holding:                       # still in the gripper: stop here
                    return fail('DROP', f'{it["note"]}; I am still holding the {ex.holding}. '
                                + self.summary(done, t_start))
        finally:
            self.collecting = False
            self.aim(None)
            self.pub_inside.publish(Float32MultiArray())
        ex.arm_pose('tuck')
        msg = self.summary(done, t_start) + (f' Problems: {why}.' if why else '')
        step('DONE', msg)
        return True, msg

    def look(self, rooms, step):
        """Look at all floor of `rooms` and list the small objects there. Returns problems."""
        _, why = self.ex.survey(rooms, step, lambda: None, lambda: None, 'looking for waste',
                                source='items')
        self.known = [k for k in self.known if k['n'] >= 3 or k['status'] != 'found']
        new = [k for k in self.known if k['status'] == 'found']
        step('FOUND', f'{len(new)} small objects: ' + ', '.join(
            f'({k["x"]:.2f}, {k["y"]:.2f})' for k in new))
        self.publish()
        return why

    def summary(self, rooms, t_start):
        ks = [k for k in self.known if k['n'] >= 3]
        out = [self.ex.coverage_text(rooms), f'{len(ks)} small objects found.']
        done = [k for k in ks if k['status'] == 'sorted']
        if done:
            n = collections.Counter(k['compartment'] for k in done)
            out.append(f'Sorted {len(done)}: ' + ', '.join(f'{v} {m}' for m, v in n.items()) + '.')
        lost = [k for k in ks if k['status'] == 'unconfirmed']
        if lost:
            out.append('Brought to the station, but not seen in the compartment: ' + ', '.join(
                k['material'] for k in lost) + '.')
        named = [k for k in ks if k['status'] == 'named']
        if named:
            out.append('Identified: ' + '; '.join(
                f'{k["material"]} ({100 * max(k["p"]):.0f}%) at ({k["x"]:.2f}, {k["y"]:.2f})'
                for k in named) + '.')
        rest = [k for k in ks if k['status'] in ('left', 'failed', 'blocked', 'lost')]
        if rest:
            out.append('Not taken: ' + '; '.join(
                f'({k["x"]:.2f}, {k["y"]:.2f}): {k["note"]}' for k in rest) + '.')
        out.append(f'Took {time.monotonic() - t_start:.0f} s.')
        return ' '.join(out)

    # ------------------------------------------------------------------ one object
    def handle(self, it, only, pick, step):
        """Approach, identify and, if it is wanted, sort one object. Sets it['status']."""
        ex = self.ex
        number = self.known.index(it) + 1

        def end(status, note):
            it['status'], it['note'] = status, note
            step('ITEM', f'object {number}: {note}')
            ex.stop()
            q = ex.robot_pose()
            if status not in GONE and q and math.hypot(it['x'] - q[0], it['y'] - q[1]) < 0.5:
                ex.move_rel(-0.20, 0.0)                      # it stays: back off before turning

        room = ex.room_of(it['x'], it['y'])
        step('APPROACH_OBJECT', f'object {number} at ({it["x"]:.2f}, {it["y"]:.2f}) in Room {room}')
        ok, why = ex.arm_pose('survey')
        if not ok:
            return end('failed', f'arm: {why}')
        goal, why = ex.way_to((it['x'], it['y']), room)
        if goal is None:
            return end('blocked', why)
        # keep the map of small objects up to date on the way (the gripper is empty)
        ex.floor.start([room], 'items', ex.get_parameter('item_range_m').value, fresh=False)
        try:
            ok, why = ex.go(*goal, patience=4, near=0.2)
            if not ok:
                return end('blocked', f'could not drive there ({why})')
            o = self.to_odom(it['x'], it['y'])
            if o is None:
                return end('failed', 'no map->odom transform')
            self.aim(o)
            det = ex.detect(wait=6.0)
            if det is None:
                return end('lost', 'no longer there')
            self.aim(det[:2])
            ok, why, det = ex.approach_object(det, 0.0)
            if not ok:
                return end('failed', f'approach: {why}')
            self.aim(det[:2])
        finally:
            ex.floor.stop()

        shape = self.identify(it, det, number, step)
        if shape is None:
            return end('failed', 'the camera does not see it from above')
        p = it['p']
        k = max(range(5), key=lambda j: p[j])
        name, conf = STREAMS[k], p[k]
        it['material'] = name if conf >= self.sure else None
        if it.get('animal'):
            return end('left', f'could be a small animal ({it["animal"]}), not touching it')
        if conf < self.sure:
            second = sorted(range(5), key=lambda j: -p[j])[1]
            return end('left', f'not sure what it is ({name} {100 * conf:.0f}%, '
                               f'{STREAMS[second]} {100 * p[second]:.0f}%)')
        if name == 'other':
            return end('left', f'not one of my four kinds of waste ({100 * conf:.0f}%)')
        if only and name not in only:
            return end('left', f'{name} ({100 * conf:.0f}%), not asked for')
        if not pick:
            return end('named', f'{name} ({100 * conf:.0f}%)')
        if shape['w'] > self.cfg['max_width_m']:
            return end('left', f'{name}, but too wide for the gripper ({1000 * shape["w"]:.0f} mm)')

        ok, why = self.pick(it, shape, name, number, step)
        if not ok and why.startswith('no room'):
            return end('blocked', f'{name}, {why}')
        if not ok:
            return end('failed', f'{name}, grasp failed: {why}')
        ok, why = self.deliver(it, name, number, step)
        if not ok:
            it['note'] = why
            return end('failed', f'{name}: {why}')
        return end('sorted' if it['confirmed'] else 'unconfirmed',
                   f'{name} ({100 * conf:.0f}%) -> compartment {it["compartment"].upper()}; {why}')

    def identify(self, it, det, number, step):
        """Look at the object from above, from up to three sides. Fills it['p']; returns its
        measured shape {x, y (odom), top, l, w, yaw} or None."""
        ex, views, shape, animal, seen = self.ex, [], None, [], []
        for pose in VIEWS:
            ok, _ = ex.arm_pose(pose)
            if not ok:
                continue
            start = ex.get_clock().now().nanoseconds * 1e-9
            hits, around = [], []
            for f in self.fresh(4):
                around += [i['map'] for i in f['items'] if i['complete'] and 'map' in i]
                c = [i for i in f['items'] if 'odom' in i and
                     math.hypot(i['odom'][0] - det[0], i['odom'][1] - det[1]) < 0.09]
                if c:
                    hits.append(min(c, key=lambda i: math.hypot(i['odom'][0] - det[0],
                                                                i['odom'][1] - det[1])))
            if not hits:
                continue
            if 'map' in hits[-1]:                        # the best view of it and of its neighbours
                it['x'], it['y'] = hits[-1]['map']
                add_neighbours(self.known, around)
            whole = [h for h in hits if h['complete']] or hits
            if shape is None or not shape['complete']:
                y0 = whole[0]['yaw']
                shape = {'x': statistics.median(h['odom'][0] for h in whole),
                         'y': statistics.median(h['odom'][1] for h in whole),
                         'top': statistics.median(h['top'] for h in whole),
                         'l': statistics.median(h['size'][0] for h in whole),
                         'w': statistics.median(h['size'][1] for h in whole),
                         'yaw': y0 + statistics.median(
                             (h['yaw'] - y0 + math.pi / 2) % math.pi - math.pi / 2 for h in whole),
                         'complete': whole[0]['complete']}
            named = [h['p'] for h in hits if h['p']]
            if named:
                views.append(named)
                it['p'] = [float(v) for v in fuse(views)]
                k = max(range(5), key=lambda j: it['p'][j])
                step('IDENTIFY', f'object {number}, view {len(views)}: '
                                 f'{STREAMS[k]} {100 * it["p"][k]:.0f}%, '
                                 f'{1000 * shape["l"]:.0f} x {1000 * shape["w"]:.0f} x '
                                 f'{1000 * shape["top"]:.0f} mm')
            looks = self.animal_looks(start, it)
            seen += [d for v in looks for d in v]
            animal.append([max((d['confidence'] for d in v), default=0.0) for v in looks])
            verdict = alive(animal)
            if verdict or (verdict is False and it['p'] and max(it['p']) >= self.sure):
                break
            if verdict is None:
                step('IDENTIFY', f'object {number}: could be an animal '
                                 f'({100 * max(animal[-1] + [0]):.0f}%), looking from another side')
        it['views'] = len(views)
        if alive(animal) is not False:
            best = max(seen, key=lambda d: d['confidence'])
            it['animal'] = f'{best["label"]} {100 * best["confidence"]:.0f}%'
        if shape is None or it['p'] is None:
            return None
        it['size'] = [round(shape[k], 3) for k in ('l', 'w', 'top')]
        return shape

    def animal_looks(self, start, it, n=2, timeout=2.5):
        """What the animal detector saw at the object's place since `start` (image time): one
        list of detections per picture. Waits for n pictures; [] if the detector does not run."""
        limit = Deadline(self.ex, timeout)
        while True:
            self.ex.check_estop()
            f = [dets for _, dets, stamp in list(self.ex.haz_frames) if stamp > start]
            if len(f) >= n or limit.over():
                return [[d for d in dets if d.get('map') and math.hypot(
                    d['map'][0] - it['x'], d['map'][1] - it['y']) < 0.3] for dets in f]
            time.sleep(0.05)

    def pick(self, it, shape, name, number, step):
        ex = self.ex
        force = self.cfg['grip_force_n'][name]
        x, y, yaw = shape['x'], shape['y'], shape['yaw']
        why = ''
        for attempt in range(1, 4):
            ex.check_estop()
            step('PICK', f'object {number} ({name}), {force:.1f} N per finger, attempt {attempt}')
            ok, why = ex.call_pick(f'item_{number}', (x, y, shape['top']),
                                   (shape['l'], shape['w'], shape['top']), yaw, force)
            if ok:
                ex.holding = f'{name} item'
                ex.floor.picked_up(*ex.to_map((x, y, 0.0))[:2])
                it['attempts'] = attempt
                step('PICKED', why)
                return True, why
            if why.startswith('no room'):                 # perhaps later, without its neighbour
                ex.arm_pose('over')
                return False, why
            step('PICK_RETRY', why)
            base = ex.refined_position(why)
            if base:                                  # out of reach: shift the base by the error
                ex.arm_pose('over')
                ex.move_rel(base[0] - ex.GRASP_STANDOFF, base[1])
            else:
                ex.arm_pose('over')
            hits = [i for f in self.fresh(3) for i in f['items'] if 'odom' in i and
                    math.hypot(i['odom'][0] - x, i['odom'][1] - y) < 0.12]
            if not hits:
                return False, f'{why}; it is no longer where it was'
            x = statistics.median(h['odom'][0] for h in hits)
            y = statistics.median(h['odom'][1] for h in hits)
            yaw = hits[-1]['yaw']
            self.aim((x, y))
        return False, why

    def deliver(self, it, name, number, step):
        """Carry the object to the station and drop it into its compartment."""
        ex, st = self.ex, self.station
        comp = st['streams'].get(name, name)
        self.aim(None)
        step('NAV_TO_STATION', f'compartment {comp.upper()}')
        ok, why = ex.go(*st['pre_approach_pose'], step=step)
        if not ok:
            return False, f'station not reached ({why})'
        step('DOCK', 'lidar fit of the station front')
        w = st['width']
        ok, why = ex.approach_surface(width=(w - 0.15, w + 0.12), side=st['compartments'][comp],
                                      raise_arm='drop')
        if not ok:
            return False, f'docking failed ({why})'
        step('ALIGNED', why)
        # the inside of the compartment ahead, in the base frame
        x0 = ex.EDGE_STOP
        self.pub_inside.publish(Float32MultiArray(data=[
            x0 + 0.02, x0 + st['depth'] - 0.02, -0.09, 0.09, 0.016, st['rim_height'] - 0.05]))
        if not self.release_cli.wait_for_service(timeout_sec=5.0):
            return False, 'manipulation server (/manipulation/release) not running'
        ok, why = ex.call(self.release_cli, Trigger.Request(), 'release', 60.0)
        if not ok:
            return False, why
        ex.holding = None
        it['compartment'] = comp
        step('DROPPED', why)
        seen = [f['inside'] for f in self.fresh(4, settle=0.8) if f.get('inside')]
        self.pub_inside.publish(Float32MultiArray())
        n = statistics.median(s['pixels'] for s in seen) if seen else 0
        it['confirmed'] = bool(n > 150)
        ex.move_rel(-0.45, 0.0)
        ex.arm_pose('survey')
        return True, ('camera sees it in the compartment' if it['confirmed'] else
                      'gripper empty, but the camera sees nothing in the compartment')

    # ------------------------------------------------------------------ output
    def publish(self):
        ks = [k for k in self.known if k['n'] >= 3]
        self.pub_report.publish(String(data=json.dumps([
            {'x': round(k['x'], 3), 'y': round(k['y'], 3), 'sightings': k['n'],
             **{q: k[q] for q in ('status', 'material', 'note')},
             **{q: k[q] for q in ('size', 'views', 'compartment', 'confirmed', 'attempts') if q in k},
             'p': [round(v, 3) for v in k['p']] if k['p'] else None} for k in ks])))
        arr = MarkerArray()
        wipe = Marker()
        wipe.action = Marker.DELETEALL
        arr.markers.append(wipe)
        for i, k in enumerate(ks):
            for j, kind in enumerate((Marker.SPHERE, Marker.TEXT_VIEW_FACING)):
                m = Marker()
                m.header.frame_id, m.ns, m.id, m.type = 'map', 'waste', 2 * i + j, kind
                m.pose.position.x, m.pose.position.y = k['x'], k['y']
                m.pose.position.z = 0.05 + 0.25 * j
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = 0.12 if j == 0 else 0.18
                r, g, b = RGB[k['material']]
                m.color.r, m.color.g, m.color.b = r, g, b
                m.color.a = 0.25 if k['status'] == 'sorted' else 1.0
                m.text = f'{i + 1}: {k["material"] or "?"}'
                arr.markers.append(m)
        self.pub_marks.publish(arr)
