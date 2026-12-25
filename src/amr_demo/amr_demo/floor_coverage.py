"""Floor coverage: which floor has the camera really seen, what is left, where to look next.

No ROS in this file: plain numpy/OpenCV on grids, so it is unit-tested and simulated
offline (test/test_floor_coverage.py). mission_executive feeds it images and poses.

State, one value per 5 cm map cell
  obstacle   from the map (lidar height) plus what the depth camera and lidar add later
  open       known to be free at lidar height: the robot may drive there
  low        something small on the floor (2 to 8 cm high) that the lidar passes over and the
             chassis does not clear: it does not hide floor, but the robot must not drive there
  seen       the camera had this piece of floor in view, close enough to detect the object
Everything inside a room that is neither obstacle nor seen is LEFT, also where the map is
unknown: the SLAM tour never looked behind the cabinets of Room C, and floor that was never
mapped must not count as covered.

Measuring (add_view). A floor cell is projected into the depth image. The camera ray that
passes through it should hit the ground at a known depth z. If the measured depth is at
least that long, the ray reached the floor: seen. If it is shorter, something stands in the
way: not seen. Furniture needs no model, and a wrong map cannot fake coverage.

Planning (next_view). Next-best-view: for every reachable standing point (0.3 m raster) and
24 headings, predict the unseen floor in view by casting rays on the grid, and take the view
with the most new floor per second,
    rate = new floor / (driving + turning + looking time).
If the object is equally likely anywhere on the unseen floor, this is the greedy choice for
finding it soon. Prediction only ranks the views; coverage counts measurements only.

Stopping. Every view either sees new floor or adds a miss to the cells it promised. Missed
cells count less in later plans, a view is never repeated, and a cell with MAX_MISS misses
is no longer planned for, but still reported as left. So the search always ends, and it ends
with a list of what it could not see.
"""
import heapq
import math
from dataclasses import dataclass, field

import cv2
import numpy as np

MAX_OBJECT_M2 = 1.6        # footprint of the largest piece of furniture (desk 1.6 x 0.7 m)
MAX_MISS = 3
MISS_WEIGHT = np.array([1.0, 0.4, 0.15, 0.0])     # worth of a cell after 0, 1, 2, 3 misses


@dataclass
class Camera:
    """Pinhole camera on the arm; base_from_cam is updated with every image."""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    base_from_cam: np.ndarray            # 4x4, camera optical frame -> base_footprint
    max_depth: float                     # m along the optical axis: detection range
    min_depth: float = 0.10
    border: int = 4                      # px; an object at the very edge is cut off


@dataclass
class View:
    """A pose of base_footprint in the map from which to look."""
    x: float
    y: float
    yaw: float
    gain: float                          # m2 of unseen floor expected
    cost: float                          # s
    drive: float                         # m, 0 = turn on the spot
    cells: np.ndarray = field(repr=False, default=None)     # flat indices expected in view


@dataclass
class Motion:
    """Times used to rank views (measured on the simulated robot)."""
    speed: float = 0.40                  # m/s, average over a short drive
    turn: float = 0.45                   # rad/s, average including acceleration
    drive_overhead: float = 2.0          # s, goal handling, start and stop
    look: float = 1.2                    # s, settle and collect images


def matrix(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class FloorCoverage:
    def __init__(self, grid, resolution, origin, clearance=0.42, passage=0.35):
        """grid: HxW int array as in nav_msgs/OccupancyGrid (-1 unknown, 0..100), row 0 at
        the smallest y. origin: map position (x, y) of the corner of cell (0, 0).
        clearance: distance to obstacles at a standing point. It has to stay well above the
        0.29 m at which Nav2 sees a collision: at 0.35 m in the gap between two cabinets the
        controller could not set off again ("Failed to make progress").
        passage: the same on the way there. A gap that is just wide enough for the planner
        closes again when the robot comes nearer and the lidar moves an edge by one cell."""
        g = np.asarray(grid, np.int16)
        self.res, self.origin = float(resolution), (float(origin[0]), float(origin[1]))
        self.h, self.w = g.shape
        self.map_obstacle = g >= 65
        free = (g >= 0) & (g < 25)
        # single unknown cells inside free floor are lidar speckle, not unknown rooms
        closed = cv2.morphologyEx(free.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        self.open = (closed > 0) & ~self.map_obstacle
        self.block = np.zeros_like(self.map_obstacle)      # obstacles found after mapping
        self.low = np.zeros_like(self.map_obstacle)
        self.seen = np.zeros_like(self.map_obstacle)
        self.miss = np.zeros(g.shape, np.uint8)
        # map specks of one or two cells do not hide floor (they still count for driving)
        _, lab, st, _ = cv2.connectedComponentsWithStats(self.map_obstacle.astype(np.uint8),
                                                         connectivity=8)
        self.map_opaque = self.map_obstacle & (st[lab, cv2.CC_STAT_AREA] >= 3)
        self.near_map_obstacle = cv2.dilate(self.map_obstacle.astype(np.uint8),
                                            np.ones((5, 5), np.uint8)) > 0
        self.clearance, self.passage = clearance, passage
        self.bad = []                                      # (x, y) that navigation refused
        self.done = []                                     # (x, y, yaw) of the views taken
        ys, xs = np.mgrid[0:self.h, 0:self.w]
        self.X = self.origin[0] + (xs + 0.5) * self.res
        self.Y = self.origin[1] + (ys + 0.5) * self.res

    # -------------------------------------------------------------- regions
    def room(self, bounds, inset=0.10):
        """Mask of a rectangular room; bounds are wall centre lines, inset leaves the walls out."""
        x0, x1, y0, y1 = bounds
        return ((self.X > x0 + inset) & (self.X < x1 - inset) &
                (self.Y > y0 + inset) & (self.Y < y1 - inset))

    @property
    def obstacle(self):
        return self.map_obstacle | self.block

    def _inside_objects(self, region):
        """The inside of furniture: patches of furniture size, not seen, that cannot be reached
        from the floor of the room. Outlines have holes of a cell or two, and lidar beams that
        are off by a cell "open" some cells inside. So only openings of at least three cells
        (15 cm) count, and only floor that belongs to a large piece. A larger enclosed space
        could be a closed-off part of the room and stays 'left'."""
        rest = region & ~self.obstacle & ~self.seen
        if not rest.any():
            return rest
        k = np.ones((3, 3), np.uint8)
        floor = (self.seen | self.open) & ~self.obstacle
        core = (cv2.dilate(self.obstacle.astype(np.uint8), k) == 0) & (floor | rest)
        n, lab = cv2.connectedComponents(core.astype(np.uint8), connectivity=4)
        size = np.bincount(lab[floor], minlength=n) * self.res ** 2
        size[0] = 0.0
        room = cv2.dilate((size > 1.0)[lab].astype(np.uint8), k) > 0
        n, lab, st, _ = cv2.connectedComponentsWithStats((rest & ~room).astype(np.uint8),
                                                         connectivity=4)
        small = st[:, cv2.CC_STAT_AREA] * self.res ** 2 <= MAX_OBJECT_M2
        small[0] = False
        return small[lab]

    def left(self, region):
        """Mask of floor in `region` that still has to be looked at."""
        return region & ~self.obstacle & ~self.seen & ~self._inside_objects(region)

    def patches(self, region, min_side=0.15):
        """Connected patches of left floor that contain a min_side square, largest first:
        [(area m2, x, y)]. Thinner slivers along walls are below the map accuracy."""
        left = self.left(region)
        k = max(1, int(round(min_side / self.res)))
        core = cv2.morphologyEx(left.astype(np.uint8), cv2.MORPH_OPEN, np.ones((k, k), np.uint8))
        n, lab, st, _ = cv2.connectedComponentsWithStats(core, connectivity=8)
        out = []
        for i in range(1, n):
            ys, xs = np.nonzero(lab == i)
            j = np.argmin((xs - xs.mean()) ** 2 + (ys - ys.mean()) ** 2)
            out.append((st[i, cv2.CC_STAT_AREA] * self.res ** 2,
                        self.X[ys[j], xs[j]], self.Y[ys[j], xs[j]]))
        return sorted(out, reverse=True)

    def stats(self, region):
        """{'seen_m2', 'left_m2', 'percent', 'patches'}; percent = seen / (seen + left)."""
        a = self.res ** 2
        seen = float((region & self.seen & ~self.obstacle).sum()) * a
        p = self.patches(region)
        left = float(sum(q[0] for q in p))
        return {'seen_m2': seen, 'left_m2': left, 'patches': p,
                'percent': 100.0 * seen / max(1e-9, seen + left)}

    def forget(self, region):
        """Start over in `region`: objects may have moved since. Obstacles stay known."""
        self.seen &= ~region
        self.miss[region] = 0
        self.done, self.bad = [], []

    # -------------------------------------------------------------- measuring
    def add_view(self, depth, cam, pose):
        """Update from one depth image (m) taken with the base at `pose` (x, y, yaw) in the
        map. Returns the newly seen area in m2."""
        T = matrix(*pose) @ cam.base_from_cam
        ox, oy, oz = T[:3, 3]
        reach = cam.max_depth * 1.35 + 0.3
        i0, i1 = self._col(ox - reach), self._col(ox + reach) + 1
        j0, j1 = self._row(oy - reach), self._row(oy + reach) + 1
        i0, j0, i1, j1 = max(0, i0), max(0, j0), min(self.w, i1), min(self.h, j1)
        if i0 >= i1 or j0 >= j1:
            return 0.0
        P = np.stack([self.X[j0:j1, i0:i1] - ox, self.Y[j0:j1, i0:i1] - oy,
                      np.full((j1 - j0, i1 - i0), -oz)], -1) @ T[:3, :3]
        z = P[..., 2]
        ok = (z > cam.min_depth) & (z < cam.max_depth)
        zz = np.where(ok, z, 1.0)
        u = np.round(P[..., 0] / zz * cam.fx + cam.cx).astype(int)
        v = np.round(P[..., 1] / zz * cam.fy + cam.cy).astype(int)
        b = cam.border
        ok &= (u >= b) & (u < cam.width - b) & (v >= b) & (v < cam.height - b)
        d = np.asarray(depth, np.float32)
        m = np.zeros_like(z)
        m[ok] = d[v[ok], u[ok]]
        # 2 cm + 3 %: an object 3 cm tall in the way shortens the ray by more than that
        reached = ok & np.isfinite(m) & (m >= z - (0.02 + 0.03 * z))
        win = (slice(j0, j1), slice(i0, i1))
        # walls and furniture of the map stay obstacles: a pose error of a few cm would
        # otherwise turn their edge cells into floor
        new = reached & ~self.map_obstacle[win]
        gained = float((new & ~self.seen[win]).sum()) * self.res ** 2
        self.seen[win] |= new
        self.open[win] |= new
        self.block[win] &= ~new                            # an obstacle that is gone again
        self.low[win] &= ~new
        self._add_depth_obstacles(d, cam, T)
        return gained

    def _add_depth_obstacles(self, d, cam, T):
        """Mark cells where the camera sees something between 8 cm and its own height: sides
        and tops of furniture. Higher surfaces (table tops) do not hide the floor."""
        step = max(1, cam.width // 160)
        v, u = np.mgrid[0:cam.height:step, 0:cam.width:step]
        z = d[v, u]
        ok = np.isfinite(z) & (z > cam.min_depth) & (z < cam.max_depth + 0.7)
        z, u, v = z[ok], u[ok], v[ok]
        p = np.stack([(u - cam.cx) / cam.fx * z, (v - cam.cy) / cam.fy * z, z, np.ones_like(z)])
        q = T @ p
        hi = (q[2] > 0.08) & (q[2] < T[2, 3] - 0.03)
        self.block |= self._cells(q[0][hi], q[1][hi], hits=2) & ~self.seen
        # low objects only nearby: further away a small pitch error lifts the floor itself
        lo = (q[2] > 0.022) & (q[2] <= 0.08) & (z < 2.2)
        # Not the feet of walls and furniture (the lidar sees those). This has to be decided
        # within one picture: with the localisation 6 deg off for a moment, the foot of a wall
        # landed on floor seen before, `block` ignored its upper part there, and a 2 m long
        # "low object" closed the way for the rest of the mission.
        tall = self._cells(q[0][hi], q[1][hi], hits=1, everywhere=True)
        foot = cv2.dilate((self.block | tall).astype(np.uint8), np.ones((7, 7), np.uint8)) > 0
        self.low |= self._cells(q[0][lo], q[1][lo], hits=2) & ~foot
        self.low &= cv2.dilate(self.block.astype(np.uint8), np.ones((7, 7), np.uint8)) == 0

    def _cells(self, x, y, hits, everywhere=False):
        """Mask of cells with at least `hits` of the points (x, y). everywhere: also next to
        obstacles of the map."""
        i = np.floor((x - self.origin[0]) / self.res).astype(int)
        j = np.floor((y - self.origin[1]) / self.res).astype(int)
        ok = (i >= 0) & (i < self.w) & (j >= 0) & (j < self.h)
        n = np.bincount(j[ok] * self.w + i[ok], minlength=self.w * self.h).reshape(self.h, self.w)
        # next to a mapped obstacle this is the same wall, shifted by the pose error
        return (n >= hits) if everywhere else (n >= hits) & ~self.near_map_obstacle

    def remove_low(self, x, y, radius=0.12):
        """The object at (x, y) was picked up."""
        self.low[np.hypot(self.X - x, self.Y - y) < radius] = False

    def low_objects(self):
        """int8 grid for the low-objects layer of both Nav2 costmaps: 100 = an object the lidar
        passes over, -1 = nothing to add. Only the object itself: Nav2 inflates it like any
        other obstacle, so that its planner keeps the robot's centre 0.29 m away."""
        return np.where(self.low, 100, -1).astype(np.int8)

    def add_scan(self, ranges, angles, pose, max_range=6.0):
        """Lidar scan taken at `pose` (x, y, yaw of the lidar in the map): opens unknown
        cells along the beams and adds obstacles that are not on the map."""
        r = np.asarray(ranges, np.float32)
        a = np.asarray(angles, np.float32) + pose[2]
        hit = np.isfinite(r) & (r > 0.05) & (r < max_range)
        free_to = np.where(hit, r - 0.10, np.where(np.isfinite(r), 0.0, max_range))
        s = np.arange(0.0, max_range, self.res)
        keep = s[None, :] < free_to[:, None]
        x = pose[0] + np.cos(a)[:, None] * s
        y = pose[1] + np.sin(a)[:, None] * s
        i = np.floor((x[keep] - self.origin[0]) / self.res).astype(int)
        j = np.floor((y[keep] - self.origin[1]) / self.res).astype(int)
        ok = (i >= 0) & (i < self.w) & (j >= 0) & (j < self.h)
        free = np.zeros((self.h, self.w), np.uint8)
        free[j[ok], i[ok]] = 1
        free = cv2.morphologyEx(free, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)) > 0
        self.open |= free & ~self.map_obstacle
        self.block |= self._cells(pose[0] + np.cos(a[hit]) * r[hit],
                                  pose[1] + np.sin(a[hit]) * r[hit], hits=1) & ~self.seen

    # -------------------------------------------------------------- planning
    def next_view(self, pose, region, cam, motion=Motion(), stand=None, min_gain=0.08,
                  raster=0.30, headings=24, score=None):
        """Best next View from `pose`, or None when nothing worth a look is left.
        stand: mask of cells where the robot may stand (default: `region`)."""
        want = self.left(region) & (self.miss < MAX_MISS)
        # slivers thinner than 10 cm are not worth a stop
        want &= cv2.dilate(cv2.erode(want.astype(np.uint8), np.ones((2, 2), np.uint8)),
                           np.ones((3, 3), np.uint8)) > 0
        if want.sum() * self.res ** 2 < min_gain:
            return None
        stand = region if stand is None else stand
        dist = self._distances(pose, stand)
        cand = self._standing_points(pose, stand, dist, raster)
        rays = self._ray_template(cam, headings)
        gain = self._gains(cand, rays, want * MISS_WEIGHT[np.minimum(self.miss, MAX_MISS)])
        yaws = np.arange(headings) * 2 * math.pi / headings
        for x, y, a in self.done:                          # never the same view twice
            for k, c in enumerate(cand):
                if math.hypot(c[0] - x, c[1] - y) < 0.25:
                    gain[k, np.abs(wrap(yaws - a)) < 0.2] = 0.0
        # cost of every (point, heading)
        t = np.empty_like(gain)
        for k, (x, y, d, course) in enumerate(cand):
            if d == 0.0:
                t[k] = np.abs(wrap(yaws - pose[2])) / motion.turn + motion.look
            else:
                t[k] = (motion.drive_overhead + d / motion.speed + motion.look +
                        (abs(wrap(course - pose[2])) + np.abs(wrap(yaws - course))) / motion.turn)
        u = np.where(gain >= min_gain, gain / t if score is None else score(gain, t), -1.0)
        k, h = np.unravel_index(int(np.argmax(u)), u.shape)
        if u[k, h] <= 0:
            return None
        x, y, d, _ = cand[k]
        return View(x, y, float(wrap(yaws[h])), float(gain[k, h]), float(t[k, h]), float(d),
                    self._cells_in_view((x, y), rays, h, want))

    def finish_view(self, view):
        """Call after looking from `view`: expected cells that stayed unseen get a miss."""
        self.done.append((view.x, view.y, view.yaw))
        c = view.cells
        if c is not None and len(c):
            bad = c[~self.seen.ravel()[c]]
            self.miss.ravel()[bad] = np.minimum(self.miss.ravel()[bad] + 1, 250)

    def _room_around(self, ignore=None):
        """Distance (m) of every cell to what the robot must not touch. ignore: (x, y) of a
        low object that it is about to pick."""
        low = self.low
        if ignore is not None:
            low = low & (np.hypot(self.X - ignore[0], self.Y - ignore[1]) > 0.12)
        return cv2.distanceTransform((~(self.obstacle | low)).astype(np.uint8), cv2.DIST_L2,
                                     5) * self.res

    def segment_clear(self, x0, y0, x1, y1, radius, ignore=None):
        """True if a disc of `radius` can move straight from (x0, y0) to (x1, y1)."""
        d = self._room_around(ignore)
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / self.res) + 1)
        i = ((np.linspace(x0, x1, n) - self.origin[0]) / self.res).astype(int)
        j = ((np.linspace(y0, y1, n) - self.origin[1]) / self.res).astype(int)
        i, j = np.clip(i, 0, self.w - 1), np.clip(j, 0, self.h - 1)
        return bool((d[j, i] >= radius).all())

    def approach_poses(self, obj, pose, stand, far=0.80, near=0.345, radius=0.27, most=6):
        """Poses (x, y, yaw) `far` metres from the object, facing it, from which the robot can
        drive straight up to `near` metres; best first. Points it can reach according to this
        map come before the others (the map may be out of date: ask the path planner), roomy
        ones before tight ones, near ones before far ones."""
        dist = self._distances(pose, stand)
        room, out = self._room_around(), []
        for a in np.arange(36) * math.pi / 18:
            x, y = obj[0] + far * math.cos(a), obj[1] + far * math.sin(a)
            i, j = self._col(x), self._row(y)
            if not (0 <= i < self.w and 0 <= j < self.h) or room[j, i] < 0.35 or \
                    not (stand[j, i] and self.open[j, i]):
                continue
            if self.segment_clear(x, y, obj[0] + near * math.cos(a),
                                  obj[1] + near * math.sin(a), radius, ignore=obj):
                far_off = not np.isfinite(dist[j, i])
                d = math.hypot(x - pose[0], y - pose[1]) if far_off else dist[j, i]
                out.append((far_off, room[j, i] < self.clearance, d,
                            (x, y, float(wrap(a + math.pi)))))
        out.sort(key=lambda q: q[:3])
        best = []
        for *_, q in out:                                  # 20 deg apart: really different ones
            if all(abs(wrap(q[2] - k[2])) > 0.34 for k in best):
                best.append(q)
        return best[:most]

    def room_at(self, x, y):
        """Distance (m) from (x, y) to the nearest thing the robot must not touch, as known now."""
        i, j = self._col(x), self._row(y)
        return float(self._room_around()[j, i]) if 0 <= i < self.w and 0 <= j < self.h else 0.0

    def escape(self, pose, ignore=None, need=0.40, farthest=0.6):
        """Way out when the robot stands so close to something that Nav2 finds no path: the
        shortest straight move that ends with `need` metres of room and never comes closer to
        anything than now. (x, y) or None."""
        d = self._room_around(ignore)

        def room(x, y):
            i, j = self._col(x), self._row(y)
            return d[j, i] if 0 <= i < self.w and 0 <= j < self.h else 0.0
        now = room(pose[0], pose[1])
        if now >= need:
            return None
        best = None
        for a in np.arange(24) * math.pi / 12:
            low = now
            for r in np.arange(0.05, farthest + 0.01, 0.05):
                c = room(pose[0] + r * math.cos(a), pose[1] + r * math.sin(a))
                if c < low - 0.03:
                    break
                low = max(low, c)
                if c >= need or c >= now + 0.12:
                    if best is None or (c >= need, -r, c) > best[0]:
                        best = ((c >= need, -r, c), (pose[0] + r * math.cos(a),
                                                     pose[1] + r * math.sin(a)))
                    if c >= need:
                        break
        return best and best[1]

    def refuse(self, x, y):
        """Navigation could not reach (x, y): do not plan views within 0.35 m of it."""
        self.bad.append((x, y))

    def _col(self, x):
        return int(math.floor((x - self.origin[0]) / self.res))

    def _row(self, y):
        return int(math.floor((y - self.origin[1]) / self.res))

    def _clear(self, dist_m):
        return (self._room_around() >= dist_m) & self.open

    def _distances(self, pose, stand):
        """Dijkstra from the robot over cells with room for the robot: driving distance (m)."""
        ok = self._clear(self.passage) & cv2.dilate(
            stand.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        D = np.full((self.h, self.w), np.inf)
        si, sj = self._col(pose[0]), self._row(pose[1])
        if not (0 <= si < self.w and 0 <= sj < self.h):
            return D
        ok[max(0, sj - 3):sj + 4, max(0, si - 3):si + 4] |= \
            self.open[max(0, sj - 3):sj + 4, max(0, si - 3):si + 4]     # the robot IS here
        D[sj, si] = 0.0
        q = [(0.0, sj, si)]
        steps = [(a, b, math.hypot(a, b) * self.res)
                 for a in (-1, 0, 1) for b in (-1, 0, 1) if a or b]
        while q:
            d, j, i = heapq.heappop(q)
            if d > D[j, i]:
                continue
            for a, b, c in steps:
                jj, ii = j + a, i + b
                if 0 <= jj < self.h and 0 <= ii < self.w and ok[jj, ii] and \
                        d + c < D[jj, ii] - 1e-9:
                    D[jj, ii] = d + c
                    heapq.heappush(q, (d + c, jj, ii))
        return D

    def _standing_points(self, pose, stand, dist, raster):
        """[(x, y, driving distance, course)], the present pose first."""
        out = [(pose[0], pose[1], 0.0, 0.0)]
        good = self._clear(self.clearance) & stand & np.isfinite(dist)
        for x, y in self.bad:
            good &= np.hypot(self.X - x, self.Y - y) > 0.35
        n = max(1, int(round(raster / self.res)))
        jj, ii = np.nonzero(good)
        if not len(jj):
            return out
        # one point per raster square: the one with the most room around it
        room = self._room_around()[jj, ii]
        order = np.lexsort((-room, (jj // n) * 100000 + ii // n))
        key = ((jj // n) * 100000 + ii // n)[order]
        pick = order[np.r_[True, key[1:] != key[:-1]]]
        for j, i in zip(jj[pick], ii[pick]):
            d = float(dist[j, i])
            if d > 0.25:
                a = math.atan2(self.Y[j, i] - pose[1], self.X[j, i] - pose[0])
                out.append((float(self.X[j, i]), float(self.Y[j, i]), d, a))
        return out

    def _ray_template(self, cam, headings):
        """Floor points in the camera's view, as rays in the base frame: arrays
        [heading, ray, step] of x and y offsets, and the floor area each point stands for."""
        T = cam.base_from_cam
        c = T[:3, 3]
        R = T[:3, :3]
        half = math.atan2(cam.width / 2.0 - cam.border, cam.fx)
        az0 = math.atan2(R[1, 2], R[0, 2])
        az = az0 + np.linspace(-1.6 * half, 1.6 * half, 64)
        az = az[np.abs(az - az0) < 1.35]
        s = np.arange(0.10, cam.max_depth * 1.5, self.res)
        px = c[0] + np.cos(az)[:, None] * s
        py = c[1] + np.sin(az)[:, None] * s
        P = np.stack([px - c[0], py - c[1], np.full_like(px, -c[2])], -1) @ R
        z = np.where(P[..., 2] > 1e-3, P[..., 2], 1e-3)
        u = P[..., 0] / z * cam.fx + cam.cx
        v = P[..., 1] / z * cam.fy + cam.cy
        b = cam.border
        inside = ((P[..., 2] > cam.min_depth) & (P[..., 2] < cam.max_depth) & (u >= b) &
                  (u < cam.width - b) & (v >= b) & (v < cam.height - b))
        last = np.max(np.where(inside, np.arange(len(s))[None, :], -1))
        px, py, inside, s = px[:, :last + 1], py[:, :last + 1], inside[:, :last + 1], s[:last + 1]
        area = np.where(inside, s[None, :] * self.res * abs(az[1] - az[0]), 0.0)
        yaw = np.arange(headings) * 2 * math.pi / headings
        cs, sn = np.cos(yaw)[:, None, None], np.sin(yaw)[:, None, None]
        return cs * px - sn * py, sn * px + cs * py, area

    def _look_up(self, xy, rays, h=None):
        rx, ry, area = rays
        if h is not None:
            rx, ry = rx[h:h + 1], ry[h:h + 1]
        i = np.floor((xy[0] + rx - self.origin[0]) / self.res).astype(np.int32)
        j = np.floor((xy[1] + ry - self.origin[1]) / self.res).astype(np.int32)
        inside = (i >= 0) & (i < self.w) & (j >= 0) & (j < self.h)
        flat = np.where(inside, j * self.w + i, 0)
        free = ~np.logical_or.accumulate(~inside | self.opaque_flat[flat], axis=2)
        return flat, free & (area > 0)

    def _gains(self, cand, rays, want):
        self.opaque_flat = (self.map_opaque | self.block).ravel()
        w = want.ravel()
        out = np.zeros((len(cand), rays[0].shape[0]))
        for k, c in enumerate(cand):
            flat, vis = self._look_up(c, rays)
            out[k] = (vis * w[flat] * rays[2]).sum(axis=(1, 2))
        return out

    def _cells_in_view(self, xy, rays, h, want):
        flat, vis = self._look_up(xy, rays, h)
        c = np.unique(flat[vis])
        return c[want.ravel()[c] > 0]

    # -------------------------------------------------------------- output
    def as_occupancy(self, region):
        """int8 grid for nav_msgs/OccupancyGrid: 1 = seen, 98 = left, 0 = everything else.
        RViz colour scheme 'costmap' shows this as blue, red and transparent."""
        out = np.zeros((self.h, self.w), np.int8)
        out[region & self.seen & ~self.obstacle] = 1
        out[self.left(region)] = 98
        return out
