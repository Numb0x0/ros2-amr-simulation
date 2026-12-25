"""Finding small objects by depth, tested on pictures made by ray casting (no simulator)."""
import math
import sys

import numpy as np
import pytest

from amr_demo.small_objects import DepthRays, cut_out, find_small_objects

W, H, F = 480, 360, 349.0
RAYS = DepthRays(W, H, F, F, W / 2, H / 2)


def camera(height, down_deg, x=0.0):
    """4x4 pose of the camera on the base, looking forward and `down_deg` below the horizon."""
    a = math.radians(down_deg)
    B = np.eye(4)
    B[:3, 0] = (0, -1, 0)                                   # picture right = base right
    B[:3, 1] = (-math.sin(a), 0, -math.cos(a))              # picture down
    B[:3, 2] = (math.cos(a), 0, -math.sin(a))               # optical axis
    B[:3, 3] = (x, 0, height)
    return B


def render(B, boxes):
    """Depth picture of the floor z = 0 and of boxes (x, y, yaw, length, width, z0, z1)."""
    d = np.stack([np.broadcast_to(RAYS.xn, (H, W)), np.broadcast_to(RAYS.yn, (H, W)),
                  np.ones((H, W))], -1) @ B[:3, :3].T
    o = B[:3, 3]
    with np.errstate(divide='ignore', invalid='ignore'):
        best = np.where(d[..., 2] < -1e-9, -o[2] / d[..., 2], np.inf)
        for x, y, yaw, ln, wd, z0, z1 in boxes:
            c, s = math.cos(yaw), math.sin(yaw)
            R = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
            oo, dd = R @ (o - [x, y, 0]), d @ R.T
            lo, hi = np.array([-ln / 2, -wd / 2, z0]), np.array([ln / 2, wd / 2, z1])
            t1, t2 = (lo - oo) / dd, (hi - oo) / dd
            near, far = np.minimum(t1, t2).max(-1), np.maximum(t1, t2).min(-1)
            best = np.where((near < far) & (near > 0), np.minimum(best, near), best)
    return np.where(best < 6.0, best, np.inf).astype(np.float32)


def test_position_size_and_direction():
    B = camera(0.555, 35)
    truth = [(0.8, 0.10, 0.5, 0.110, 0.046, 0, 0.046), (1.2, -0.3, -1.0, 0.055, 0.052, 0, 0.05)]
    found = find_small_objects(render(B, truth), RAYS, B)
    assert len(found) == 2
    for o, t in zip(found, truth):
        assert math.hypot(o.x - t[0], o.y - t[1]) < 0.012
        assert abs(o.top - t[6]) < 0.004
        assert abs(o.length - t[3]) < 0.02 and o.complete
    d = (found[0].yaw - 0.5 + math.pi / 2) % math.pi - math.pi / 2
    assert abs(math.degrees(d)) < 6


@pytest.mark.parametrize('error_deg', [-1.0, 0.7, 1.0])
def test_wrong_camera_angle_is_corrected(error_deg):
    """1 deg at 2 m is 3.5 cm: without fitting the floor again it would look like an object,
    or hide one."""
    boxes = [(1.9, 0.2, 0.3, 0.08, 0.05, 0, 0.05)]
    found = find_small_objects(render(camera(0.555, 35 + error_deg), boxes), RAYS,
                               camera(0.555, 35))
    assert len(found) == 1
    assert math.hypot(found[0].x - 1.9, found[0].y - 0.2) < 0.10


def test_furniture_and_empty_floor_give_nothing():
    B = camera(0.555, 35)
    assert find_small_objects(render(B, []), RAYS, B) == []
    big = [(1.4, 0.0, 0.0, 0.4, 0.4, 0, 0.4), (1.0, 0.5, 0.0, 0.05, 0.05, 0, 0.7)]
    assert find_small_objects(render(B, big), RAYS, B) == []


def test_object_in_front_of_a_cabinet_is_still_found():
    B = camera(0.555, 35)
    found = find_small_objects(render(B, [(1.0, 0.0, 0.2, 0.09, 0.05, 0, 0.05),
                                          (1.55, 0.0, 0.0, 0.5, 1.5, 0, 1.0)]), RAYS, B)
    assert len(found) == 1 and abs(found[0].x - 1.0) < 0.02


def test_cut_by_the_picture_border_is_marked():
    B = camera(0.22, 65)
    d = render(B, [(0.12, 0.16, 0.0, 0.10, 0.05, 0, 0.05)])
    found = find_small_objects(d, RAYS, B)
    assert found and not found[0].complete


def test_cut_out_replaces_the_floor():
    B = camera(0.555, 35)
    o = find_small_objects(render(B, [(0.8, 0.0, 0.3, 0.09, 0.05, 0, 0.05)]), RAYS, B)[0]
    picture = np.full((H, W, 3), (200, 0, 200), np.uint8)            # purple floor
    c = cut_out(picture, o)
    assert c.shape[0] == c.shape[1]
    assert (c[0, 0] > 215).all()                                     # corner = plain background
    assert tuple(c[c.shape[0] // 2, c.shape[1] // 2]) == (200, 0, 200)


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
