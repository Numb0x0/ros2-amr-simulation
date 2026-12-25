"""Floor coverage tests in a small simulated room (no ROS, no Gazebo).

A tiny ray caster renders depth images of boxes on a flat floor. The robot's map can be
given on purpose wrong or incomplete, and the result is compared with the true geometry.

    python3 src/amr_demo/test/test_floor_coverage.py
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from amr_demo.floor_coverage import Camera, FloorCoverage, matrix  # noqa: E402

RES = 0.05
ROOM = (0.0, 5.0, 0.0, 4.0)                    # wall centre lines, walls 0.10 m thick
WALLS = [(-0.05, 0.05, -0.05, 4.05, 1.0), (4.95, 5.05, -0.05, 4.05, 1.0),
         (-0.05, 5.05, -0.05, 0.05, 1.0), (-0.05, 5.05, 3.95, 4.05, 1.0)]
CABINET = (2.0, 3.0, 1.8, 2.2, 1.0)            # x0, x1, y0, y1, height


def camera(max_depth=2.9, w=160, h=120):
    a = math.radians(35)
    fwd, right = np.array([math.cos(a), 0, -math.sin(a)]), np.array([0, -1.0, 0])
    B = np.eye(4)
    B[:3, 0], B[:3, 1], B[:3, 2], B[:3, 3] = right, np.cross(fwd, right), fwd, (0.23, 0, 0.56)
    f = w / 2 / math.tan(0.602)
    return Camera(w, h, f, f, w / 2, h / 2, B, max_depth, border=2)


def render(cam, pose, boxes):
    """Depth image (m along the optical axis) of boxes standing on the floor."""
    T = matrix(*pose) @ cam.base_from_cam
    v, u = np.mgrid[0:cam.height, 0:cam.width]
    d = np.stack([(u - cam.cx) / cam.fx, (v - cam.cy) / cam.fy, np.ones(u.shape)], -1) @ T[:3, :3].T
    d = np.where(np.abs(d) < 1e-9, 1e-9, d)
    o = T[:3, 3]
    depth = np.where(d[..., 2] < 0, -o[2] / d[..., 2], np.inf)
    for x0, x1, y0, y1, z1 in boxes:
        a = (np.array([x0, y0, 0]) - o) / d
        b = (np.array([x1, y1, z1]) - o) / d
        t0, t1 = np.minimum(a, b).max(-1), np.maximum(a, b).min(-1)
        depth = np.where((t1 >= t0) & (t0 > 0) & (t0 < depth), t0, depth)
    return depth.astype(np.float32)


def grid(boxes, unknown=()):
    """Occupancy grid of the room as a lidar map would show it: outlines occupied, the
    inside of objects unknown."""
    g = np.full((int(4.6 / RES), int(5.6 / RES)), -1, np.int8)
    ys, xs = np.mgrid[0:g.shape[0], 0:g.shape[1]]
    X, Y = -0.3 + (xs + 0.5) * RES, -0.3 + (ys + 0.5) * RES
    g[(X > 0) & (X < 5) & (Y > 0) & (Y < 4)] = 0
    for x0, x1, y0, y1, _ in boxes:
        box = (X > x0) & (X < x1) & (Y > y0) & (Y < y1)
        core = (X > x0 + RES) & (X < x1 - RES) & (Y > y0 + RES) & (Y < y1 - RES)
        g[box] = 100
        g[core] = -1
    for x0, x1, y0, y1 in unknown:
        g[(X > x0) & (X < x1) & (Y > y0) & (Y < y1)] = -1
    return g


def make(mapped, unknown=()):
    c = FloorCoverage(grid(WALLS + list(mapped), unknown), RES, (-0.3, -0.3))
    return c, c.room(ROOM)


def at(c, x, y):
    return c._row(y), c._col(x)


def survey(c, region, cam, boxes, pose, limit=60, on_view=None):
    c.add_view(render(cam, pose, boxes), cam, pose)
    views = [pose]
    while len(views) < limit:
        v = c.next_view(pose, region, cam)
        if v is None:
            return views
        if on_view and on_view(v):
            continue
        pose = (v.x, v.y, v.yaw)
        views.append(pose)
        c.add_view(render(cam, pose, boxes), cam, pose)
        c.finish_view(v)
    raise AssertionError('the survey does not end')


def test_only_floor_in_view_and_in_range_counts():
    c, _ = make([])
    cam = camera(max_depth=2.0)
    area = c.add_view(render(cam, (0.6, 2.0, 0.0), WALLS), cam, (0.6, 2.0, 0.0))
    assert 1.5 < area < 4.0
    assert c.seen[at(c, 1.8, 2.0)]                    # ahead
    assert not c.seen[at(c, 4.0, 2.0)]                # further than the detection range
    assert not c.seen[at(c, 0.3, 2.0)]                # behind the robot
    assert not c.seen[at(c, 1.0, 3.6)]                # beside the image


def test_floor_behind_an_unmapped_box_is_not_seen():
    box = (1.6, 2.0, 1.8, 2.2, 0.4)
    c, region = make([])                              # the map does not know the box
    cam, pose = camera(), (0.6, 2.0, 0.0)
    c.add_view(render(cam, pose, WALLS + [box]), cam, pose)
    assert c.seen[at(c, 1.4, 2.0)]
    assert not c.seen[at(c, 2.4, 2.0)]
    assert c.block[c._row(1.8):c._row(2.2), c._col(1.6):c._col(2.0)].any()   # and is learned
    # once it is taken away, the floor counts and the obstacle is forgotten
    c.add_view(render(cam, pose, WALLS), cam, pose)
    assert c.seen[at(c, 2.4, 2.0)] and not c.block[at(c, 1.8, 2.0)]


def test_unknown_floor_counts_as_left_but_a_cabinet_inside_does_not():
    c, region = make([CABINET], unknown=[(2.0, 3.0, 2.3, 3.9)])
    left = c.left(region)
    assert left[at(c, 2.5, 3.2)]                      # never mapped: still to look at
    assert not left[at(c, 2.5, 2.0)]                  # enclosed by its own walls


def test_survey_sees_the_whole_room_and_ends():
    boxes = WALLS + [CABINET]
    c, region = make([CABINET], unknown=[(2.0, 3.0, 2.3, 3.9)])
    views = survey(c, region, camera(), boxes, (0.6, 0.6, 0.8))
    s = c.stats(region)
    assert s['percent'] > 97, s
    assert c.seen[at(c, 2.5, 3.2)]                    # also behind the cabinet
    assert len(views) < 30
    for i, a in enumerate(views):                     # no view is taken twice
        for b in views[:i]:
            assert math.hypot(a[0] - b[0], a[1] - b[1]) > 0.2 or \
                abs(math.remainder(a[2] - b[2], 2 * math.pi)) > 0.1


def test_closed_off_space_is_reported_as_left_and_the_survey_still_ends():
    # a wall across the room that the map does not know: nobody can look behind it
    wall = (3.5, 3.6, 0.0, 4.0, 1.0)
    c, region = make([], unknown=[(3.5, 5.0, 0.0, 4.0)])
    survey(c, region, camera(), WALLS + [wall], (0.8, 2.0, 0.0))
    s = c.stats(region)
    assert not c.seen[at(c, 4.3, 2.0)]
    area, x, _ = s['patches'][0]
    assert area > 4.0 and x > 3.6 and s['percent'] < 80, s


def test_robot_stands_only_where_it_fits_and_not_at_refused_places():
    c, region = make([CABINET])
    cam, refused = camera(), []

    def refuse_first(v):
        if len(refused) < 3 and v.drive > 0:
            refused.append((v.x, v.y))
            c.refuse(v.x, v.y)
            return True
        x0, x1, y0, y1, _ = CABINET
        gap = math.hypot(max(x0 - v.x, 0, v.x - x1), max(y0 - v.y, 0, v.y - y1))
        assert gap >= 0.30 and 0.3 < v.x < 4.7 and 0.3 < v.y < 3.7
        if v.drive > 0:
            assert all(math.hypot(v.x - x, v.y - y) > 0.34 for x, y in refused)
        return False
    survey(c, region, cam, WALLS + [CABINET], (0.6, 0.6, 0.8), on_view=refuse_first)
    assert len(refused) == 3


def test_small_object_is_an_obstacle_but_hides_no_floor():
    box = (1.98, 2.02, 1.98, 2.02, 0.04)              # 4 cm: lidar and map know nothing of it
    c, region = make([])
    cam, pose = camera(), (0.6, 2.0, 0.0)
    c.add_view(render(cam, pose, WALLS), cam, pose)
    assert not c.low.any()                            # empty floor gives no false object
    c.add_view(render(cam, pose, WALLS + [box]), cam, pose)
    ys, xs = np.nonzero(c.low)
    assert len(xs) and np.hypot(c.X[ys, xs] - 2.0, c.Y[ys, xs] - 2.0).max() < 0.12
    assert c.seen[at(c, 2.4, 2.0)]                    # the floor behind it is seen
    k = c.low_objects()                               # Nav2 inflates it, see test_costmaps.py
    assert k[at(c, 2.0, 2.0)] == 100 and k[at(c, 2.0, 2.2)] == -1
    assert not c.segment_clear(1.0, 2.0, 3.0, 2.0, 0.27)
    assert c.segment_clear(1.0, 2.0, 1.66, 2.0, 0.27, ignore=(2.0, 2.0))      # to pick it
    x, y, _ = c.approach_poses((2.0, 2.0), pose, region)[0]
    assert math.hypot(x - 2.0, y - 2.0) == pytest.approx(0.80, abs=0.01)
    for v in survey(c, region, cam, WALLS + [box], pose)[1:]:
        assert math.hypot(v[0] - 2.0, v[1] - 2.0) > 0.35
    c.remove_low(2.0, 2.0)                            # picked up
    assert (c.low_objects() == -1).all()


def test_foot_of_a_wall_is_not_a_small_object_even_with_a_wrong_pose():
    """24 December: localisation 6 deg off for a moment, the wall landed on floor seen before,
    and its foot was kept as a 2 m long "low object" that closed the way."""
    cam = camera()
    cov = FloorCoverage(grid(WALLS), RES, (-0.3, -0.3))
    for yaw in (0.3, 0.0, -0.3):
        cov.add_view(render(cam, (3.2, 2.0, yaw), WALLS), cam, (3.2, 2.0, yaw))
    true = (3.3, 2.0, 0.0)
    for err in (0.10, -0.10, 0.06):
        cov.add_view(render(cam, true, WALLS), cam, (true[0] - 0.15, true[1], err))
    assert not cov.low.any()
    box = [(4.0, 4.05, 2.0, 2.05, 0.045)]                  # a real one is still noticed
    cov.add_view(render(cam, (3.2, 2.0, 0.0), WALLS + box), cam, (3.2, 2.0, 0.0))
    assert cov.low.any()


def test_escape_from_a_tight_spot():
    cov = FloorCoverage(grid(WALLS + [CABINET]), RES, (-0.3, -0.3))
    cov.low |= np.hypot(cov.X - 2.5, cov.Y - 1.35) < 0.04
    p = (2.5, 1.06, 0.0)                                   # 0.29 m from the object
    q = cov.escape(p)
    assert q is not None
    d0, d1 = math.hypot(p[0] - 2.5, p[1] - 1.35), math.hypot(q[0] - 2.5, q[1] - 1.35)
    assert d1 > d0 + 0.08 and math.hypot(q[0] - p[0], q[1] - p[1]) < 0.4
    assert cov.escape((1.2, 1.0, 0.0)) is None             # plenty of room: nothing to do


def test_approach_goes_round_an_obstacle():
    c, region = make([CABINET])
    robot, obj = (2.5, 0.8, 1.57), (2.5, 2.7)         # the cabinet stands in between
    assert not c.segment_clear(*robot[:2], 2.5, 2.4, 0.27)
    x, y, yaw = c.approach_poses(obj, robot, region)[0]
    assert math.hypot(x - obj[0], y - obj[1]) == pytest.approx(0.80, abs=0.01)
    assert abs(math.remainder(math.atan2(obj[1] - y, obj[0] - x) - yaw, 2 * math.pi)) < 0.01
    assert c.segment_clear(x, y, obj[0] - 0.345 * math.cos(yaw), obj[1] - 0.345 * math.sin(yaw), 0.27)


def test_approach_poses_are_offered_even_if_this_map_shows_no_way():
    """24 December: an object that was no longer there closed the way out of a corner, and all
    seven objects of the room were reported as "too close to furniture". The path planner, which
    sees the present state, has the last word now."""
    c, region = make([])
    obj = (1.0, 1.0)
    first = c.approach_poses(obj, (3.0, 2.0, 0.0), region)
    c.low |= (np.abs(c.X - 2.0) < 0.03) & (c.Y > 0.0) & (c.Y < 4.0)      # across the whole room
    then = c.approach_poses(obj, (3.0, 2.0, 0.0), region)
    assert first and then
    turns = [q[2] for q in first]
    assert all(abs(math.remainder(a - b, 2 * math.pi)) > 0.34
               for i, a in enumerate(turns) for b in turns[:i])          # really different ones


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
