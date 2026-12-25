"""Room for the fingers beside an object: height maps made by hand."""
import math
import sys

import numpy as np
import pytest
from amr_demo.hand_room import HeightMap

TIPS, PALM = 0.012, 0.045                # m: a 35 mm tin, 54 mm wide


def scene(*boxes, x=1.0, y=2.0):
    """Floor with the tin at (x, y) and boxes (dx, dy, size x, size y, height), 1 mm raster."""
    g = np.arange(-0.13, 0.13, 0.001)
    X, Y = np.meshgrid(g, g)
    H = np.where(np.hypot(X, Y) < 0.027, 0.035, 0.0)
    for bx, by, sx, sy, h in boxes:
        H[(abs(X - bx) < sx / 2) & (abs(Y - by) < sy / 2)] = h
    m = HeightMap(x, y)
    m.add((X + x).ravel(), (Y + y).ravel(), H.ravel())
    return m


def way(m, yaw):
    return m.in_the_way(1.0, 2.0, yaw, 0.054, TIPS, PALM)


def test_a_tin_alone_can_be_taken_from_any_side():
    m = scene()
    assert all(way(m, a) == 0.0 for a in np.arange(0, math.pi, 0.2))


def test_a_post_beside_it_leaves_the_other_direction():
    m = scene((0.0, 0.045, 0.03, 0.012, 0.06))               # where a finger lands at yaw 0
    assert way(m, 0.0) == pytest.approx(0.06, abs=0.001)
    assert way(m, math.pi) == pytest.approx(0.06, abs=0.001)
    low = scene((0.0, 0.045, 0.03, 0.012, 0.03))             # lower than the palm
    assert way(low, 0.0) == pytest.approx(0.03, abs=0.001) and way(low, math.pi / 2) == 0.0


def test_something_high_is_in_the_way_of_the_palm():
    m = scene((-0.03, 0.055, 0.01, 0.01, 0.06))              # beside the finger, under the palm
    assert way(m, 0.0) > 0.05
    assert way(scene((-0.03, 0.055, 0.01, 0.01, 0.03)), 0.0) == 0.0


def test_the_camera_side_of_the_palm_is_longer():
    m = scene((0.06, 0.04, 0.012, 0.012, 0.06))              # 6 cm away along the pads
    assert way(m, 0.0) > 0.05 and way(m, math.pi) == 0.0


def test_newest_picture_wins_and_unseen_cells_forbid_nothing():
    m = HeightMap(1.0, 2.0)
    assert way(m, 0.0) == 0.0
    X, Y = np.meshgrid(np.arange(0.95, 1.05, 0.001), np.arange(2.04, 2.06, 0.001))
    m.add(X.ravel(), Y.ravel(), np.full(X.size, 0.05))
    assert way(m, 0.0) == pytest.approx(0.05, abs=0.001)
    m.add(X.ravel(), Y.ravel(), np.zeros(X.size))            # it has been taken away
    assert way(m, 0.0) == 0.0


def test_the_message_keeps_the_map():
    m = scene((0.0, 0.045, 0.03, 0.012, 0.03))
    m.h[0, 0] = np.nan
    r = HeightMap.from_bytes(m.to_bytes().ravel().tolist(), m.x0, m.y0)
    assert np.isnan(r.h[0, 0]) and np.nanmax(abs(r.h - m.h)) < 0.0006
    assert way(r, 0.0) == pytest.approx(0.03, abs=0.001)


if __name__ == '__main__':
    sys.exit(pytest.main([__file__, '-q']))
