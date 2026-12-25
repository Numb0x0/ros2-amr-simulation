"""Time limits that also hold in a slow simulation."""
import math
import time


class Deadline:
    """Is over after `seconds` on both clocks, the robot's and the one on the wall.

    A motion takes its time on the robot's clock, a calculation on the wall clock. At 20 % of
    real time, limits in wall-clock seconds gave up before the camera images arrived and in the
    middle of a grasp. `wall_factor` is only the way out when the simulation has died."""

    def __init__(self, node, seconds, wall_factor=12.0):
        self.clock, self.seconds, self.factor = node.get_clock(), seconds, wall_factor
        self.t0, self.w0 = self.clock.now(), time.monotonic()

    def over(self):
        wall = time.monotonic() - self.w0
        return wall > self.factor * self.seconds or (
            wall > self.seconds and
            (self.clock.now() - self.t0).nanoseconds * 1e-9 > self.seconds)


def pause(node, seconds):
    """Let `seconds` pass on both clocks, e.g. until a motion has settled."""
    limit = Deadline(node, seconds)
    while not limit.over():
        time.sleep(0.02)


class Standstill:
    """For how long has the robot stood still? Call it again and again with the time (s) and the
    pose (x, y, yaw); small movements such as noise of the localisation do not count."""

    def __init__(self, xy=0.03, yaw=0.09):
        self.xy, self.yaw, self.ref, self.t = xy, yaw, None, 0.0

    def __call__(self, t, pose):
        r = self.ref
        if r is None or math.hypot(pose[0] - r[0], pose[1] - r[1]) > self.xy or \
                abs(math.remainder(pose[2] - r[2], math.tau)) > self.yaw:
            self.ref, self.t = pose, t
        return t - self.t
