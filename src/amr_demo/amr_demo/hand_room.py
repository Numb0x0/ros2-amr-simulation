"""Is there room for the hand? A height map of the surroundings of one object, and the check
whether fingers and palm fit into it.

Finding and naming look at the object itself. The hand also needs space beside it: each finger
pad comes down 34 to 60 mm from the middle, and the palm is 132 mm wide. Two cans side by side,
a table leg, a kerb: the object alone looks easy to take, and a finger lands on its neighbour.

  1 while the camera looks down on the object, every pixel puts its height above the floor into
    a 5 mm cell. The newest picture wins, so several views complete each other
  2 for a grasp direction, the cells under both fingers must be lower than the fingertips, and
    the cells under the palm lower than the palm
  3 cells that no picture has shown do not forbid anything: the hand feels its way down
    (ArmClient.move_line, max_force) and stops if a finger touches something

Tested without ROS in test/test_hand_room.py.
"""
import math

import numpy as np

CELL = 0.005                            # m
CELLS = 44                              # 22 x 22 cm around the object
# the hand, measured in the CAD model (m); along = direction of the pads, across = of closing
PAD_ALONG = 0.012                       # half length of a pad
PAD_OUTER = 0.060                       # outer edge of an open finger
PALM_ALONG = (-0.036, 0.073)            # the camera sticks out on one side
PALM_ACROSS = 0.066
GAP = 0.003                             # to spare on every side


class HeightMap:
    """Highest point above the floor in every cell around (x, y); NaN = not seen."""

    def __init__(self, x, y):
        self.x, self.y = x, y
        self.x0, self.y0 = x - CELL * CELLS / 2, y - CELL * CELLS / 2
        self.h = np.full((CELLS, CELLS), np.nan, np.float32)

    def add(self, X, Y, H):
        """Points of one picture (same frame as x, y) and their heights above the floor."""
        i = np.floor((X - self.x0) / CELL).astype(np.int32)
        j = np.floor((Y - self.y0) / CELL).astype(np.int32)
        k = (i >= 0) & (i < CELLS) & (j >= 0) & (j < CELLS)
        new = np.full(CELLS * CELLS, -np.inf, np.float32)
        np.maximum.at(new, j[k] * CELLS + i[k], H[k].astype(np.float32))
        new = new.reshape(CELLS, CELLS)
        seen = np.isfinite(new)
        self.h[seen] = new[seen]

    def to_bytes(self):
        """Millimetres, 0 to 100; -1 = not seen (for a nav_msgs/OccupancyGrid)."""
        mm = np.where(np.isnan(self.h), -1, np.clip(np.nan_to_num(self.h) * 1000, 0, 100))
        return mm.round().astype(np.int8)

    @classmethod
    def from_bytes(cls, data, x0, y0):
        m = cls(x0 + CELL * CELLS / 2, y0 + CELL * CELLS / 2)
        mm = np.asarray(data, np.float32).reshape(CELLS, CELLS)
        m.h = np.where(mm < 0, np.nan, mm / 1000)
        return m

    def in_the_way(self, x, y, yaw, width, tips, palm):
        """Height (m) of the highest thing under the open hand, 0.0 if there is room.
        yaw: grasp direction as in top_down_quat (the pads lie along it), width: of the object
        between the pads, tips / palm: heights of fingertips and palm at the grasp."""
        g = CELL * (np.arange(CELLS) + 0.5)
        gx, gy = np.meshgrid(self.x0 + g - x, self.y0 + g - y)
        along = math.cos(yaw) * gx + math.sin(yaw) * gy
        across = np.abs(-math.sin(yaw) * gx + math.cos(yaw) * gy)
        beside = across > width / 2 + CELL                   # not the object itself
        finger = beside & (across < PAD_OUTER + GAP) & (np.abs(along) < PAD_ALONG + GAP)
        hand = beside & (across < PALM_ACROSS + GAP) & \
            (along > PALM_ALONG[0] - GAP) & (along < PALM_ALONG[1] + GAP)
        h = np.nan_to_num(self.h)
        worst = 0.0
        for zone, limit in ((finger, max(tips, 0.008)), (hand, palm)):
            k = zone & (h > limit)
            if k.sum() >= 2:                                 # one cell alone may be noise
                worst = max(worst, float(h[k].max()))
        return worst
