"""Find small objects on the floor in one depth image. Geometry only: no colour, no training.

Division of labour for unknown waste: *depth says that something is there*, where, how large
and which way it lies; *the network* (waste_classifier.py) *says what it is made of*. A thing
the network has never seen is therefore still found, and can be reported as "not sure".

  1 height of every pixel above the floor = camera pose (from the arm) + depth
  2 the floor plane is fitted again in every image, because 0.5 deg of camera tilt is already
    2.5 cm at 2.9 m, more than half the height of a can
  3 pixels higher than a threshold that grows with distance, cut apart at depth jumps, are
    joined to regions
  4 a region is a small object if it is lower than 13 cm, no longer than 18 cm, complete in the
    picture and not the lower part of something tall (furniture, walls, animals)
  5 smallest rectangle around its points seen from above = centre, length, width, direction

Tested without ROS in test/test_small_objects.py.
"""
import math
from dataclasses import dataclass, field

import cv2
import numpy as np

MAX_HEIGHT = 0.13           # m   higher things are furniture
MAX_LENGTH = 0.18           # m   longer things do not fit the gripper or a compartment
MIN_LENGTH = 0.018          # m
BACKGROUND = (222, 224, 226)    # BGR behind a cut-out object, like the white board of the photos


@dataclass
class SmallObject:
    x: float                # centre in the base frame (m), floor plane
    y: float
    top: float              # highest point above the floor (m)
    length: float           # longer side of the footprint (m)
    width: float            # shorter side (m)
    yaw: float              # direction of the longer side in the base frame (rad, mod pi)
    range_m: float          # distance along the optical axis (m)
    box: tuple              # x, y, w, h in the picture (pixels)
    pixels: int
    complete: bool          # nothing in front of it, not cut by the picture border
    mask: np.ndarray = field(repr=False, default=None)      # inside `box`, uint8 0/255


class DepthRays:
    """Pixel directions of one camera, computed once."""

    def __init__(self, width, height, fx, fy, cx, cy):
        self.shape, self.fx, self.fy, self.cx, self.cy = (height, width), fx, fy, cx, cy
        self.xn = ((np.arange(width) - cx) / fx).astype(np.float32)[None, :]
        self.yn = ((np.arange(height) - cy) / fy).astype(np.float32)[:, None]

    @classmethod
    def from_info(cls, info):
        return cls(info.width, info.height, info.k[0], info.k[4], info.k[2], info.k[5])

    def to_base(self, depth, B):
        """Points in the base frame: three HxW float32 arrays. B: 4x4 camera -> base."""
        B = np.asarray(B, np.float32)
        px, py = depth * self.xn, depth * self.yn
        return tuple(B[i, 0] * px + B[i, 1] * py + B[i, 2] * depth + B[i, 3] for i in range(3))


def floor_plane(X, Y, Z, ok, max_tilt=0.03, max_shift=0.05):
    """Least-squares plane z = a + b x + c y through the floor pixels near z = 0 (trimmed,
    three rounds). Returns (a, b, c); (0, 0, 0) if there is too little floor in view."""
    p = np.zeros(3)
    r = np.hypot(X, Y)
    for band in (0.035, 0.020, 0.010):
        k = ok & (np.abs(Z - (p[0] + p[1] * X + p[2] * Y)) < band * (0.5 + 0.35 * r))
        n = int(k.sum())
        if n < 400:
            return np.zeros(3)
        x, y, z = X[k], Y[k], Z[k]
        step = max(1, n // 20000)
        x, y, z = x[::step], y[::step], z[::step]
        A = np.stack([np.ones_like(x), x, y], 1).astype(np.float64)
        try:
            p = np.linalg.solve(A.T @ A + np.diag([1e-6, 1e-6, 1e-6]), A.T @ z)
        except np.linalg.LinAlgError:
            return np.zeros(3)
    if math.hypot(p[1], p[2]) > max_tilt or abs(p[0]) > max_shift:
        return np.zeros(3)                  # not the floor (a table top fills the view)
    return p


def heights(depth, rays, B, max_range, near):
    """Depth image -> depth without gaps, usable pixels, base coordinates X, Y and height H above
    the floor plane fitted in this picture."""
    d = np.where(np.isfinite(depth), depth, 0.0).astype(np.float32)
    ok = (d > near) & (d < max_range)
    X, Y, Z = rays.to_base(d, B)
    a, b, c = floor_plane(X[::2, ::2], Y[::2, ::2], Z[::2, ::2], ok[::2, ::2])
    return d, ok, X, Y, Z - (a + b * X + c * Y).astype(np.float32)


def find_small_objects(depth, rays, B, max_range=2.6, min_pixels=9, near=0.075):
    """depth: HxW float32 along the optical axis (m). Returns [SmallObject], nearest first."""
    d, ok, X, Y, H = heights(depth, rays, B, max_range + 0.6, near)
    # height threshold: 6 mm close by; far away one pixel row of floor spans several cm
    up = ok & (H > 0.006 + 0.0035 * d * d)
    # cut where the depth jumps more than along any floor or box surface
    cam_h = max(0.05, float(B[2][3]))
    jump = np.maximum(0.018, 1.6 * d * d / (rays.fy * cam_h))
    cut = np.zeros_like(up)
    dx = np.abs(np.diff(d, axis=1)) > np.minimum(jump[:, 1:], jump[:, :-1])
    dy = np.abs(np.diff(d, axis=0)) > np.minimum(jump[1:], jump[:-1])
    far_x, far_y = d[:, 1:] > d[:, :-1], d[1:] > d[:-1]
    cut[:, 1:] |= dx & far_x                # only the farther pixel is taken out, so the
    cut[:, :-1] |= dx & ~far_x              # nearer object keeps its full outline
    cut[1:] |= dy & far_y
    cut[:-1] |= dy & ~far_y
    n, lab, stats, _ = cv2.connectedComponentsWithStats((up & ~cut).astype(np.uint8),
                                                        connectivity=8)
    h, w = d.shape
    tall = ok & (H > MAX_HEIGHT)
    out = []
    for i in range(1, n):
        x0, y0, bw, bh, area = (int(v) for v in stats[i])
        if area < min_pixels or bw > 0.9 * w:
            continue
        win = (slice(y0, y0 + bh), slice(x0, x0 + bw))
        m = lab[win] == i
        z = d[win][m]
        rng = float(np.median(z))
        if rng > max_range:
            continue
        top = float(np.percentile(H[win][m], 97))
        if top > MAX_HEIGHT or top < 0.012:
            continue
        pts = np.stack([X[win][m], Y[win][m]], 1)
        (cx, cy), (s1, s2), ang = cv2.minAreaRect((pts * 1000.0).astype(np.float32))
        length, width = max(s1, s2) / 1000.0, min(s1, s2) / 1000.0
        if not MIN_LENGTH < length < MAX_LENGTH:
            continue
        yaw = math.radians(ang) + (0.0 if s1 >= s2 else math.pi / 2)
        yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2
        # ring of 3 pixels around it: something tall touching it, or something nearer in front?
        gx0, gy0, gx1, gy1 = max(0, x0 - 3), max(0, y0 - 3), min(w, x0 + bw + 3), min(h, y0 + bh + 3)
        big = np.zeros((gy1 - gy0, gx1 - gx0), np.uint8)
        big[y0 - gy0:y0 - gy0 + bh, x0 - gx0:x0 - gx0 + bw] = m
        ring = (cv2.dilate(big, np.ones((7, 7), np.uint8)) > 0) & (big == 0)
        g = (slice(gy0, gy1), slice(gx0, gx1))
        nearer = ring & ok[g] & up[g] & (d[g] < rng - 0.05)
        touching = ring & tall[g] & (np.abs(d[g] - rng) < 0.06)
        if touching.sum() > 0.25 * ring.sum():
            continue                        # foot of a cabinet, a table leg, a wall
        cut_off = x0 <= 1 or y0 <= 1 or x0 + bw >= w - 1 or y0 + bh >= h - 1
        # outline filled: the open end of a tube or the inside of a jar belongs to the object
        full = np.zeros((bh, bw), np.uint8)
        cs, _ = cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        cv2.drawContours(full, cs, -1, 255, -1)
        out.append(SmallObject(cx / 1000.0, cy / 1000.0, top, length, width, yaw, rng,
                               (x0, y0, bw, bh), area,
                               not cut_off and nearer.sum() < 0.12 * ring.sum(), full))
    return sorted(out, key=lambda o: o.range_m)


def cut_out(bgr, obj, margin=0.14, fill=True, background=BACKGROUND):
    """Square picture of one object for the classifier. fill: everything that is not the object
    becomes a plain light background, as in the photos the network was trained on; the colour of
    the floor then cannot influence the answer."""
    x, y, w, h = obj.box
    side = int(round(max(w, h) * (1 + 2 * margin))) + 2
    cx, cy = x + w / 2.0, y + h / 2.0
    x0, y0 = int(round(cx - side / 2.0)), int(round(cy - side / 2.0))
    out = np.empty((side, side, 3), np.uint8)
    out[:] = background
    H, W = bgr.shape[:2]
    sx0, sy0, sx1, sy1 = max(0, x0), max(0, y0), min(W, x0 + side), min(H, y0 + side)
    if sx1 <= sx0 or sy1 <= sy0:
        return out
    src = bgr[sy0:sy1, sx0:sx1]
    dst = out[sy0 - y0:sy1 - y0, sx0 - x0:sx1 - x0]
    if not fill:
        dst[:] = src
        return out
    a = np.zeros((side, side), np.uint8)
    ax, ay = x - x0, y - y0
    a[ay:ay + h, ax:ax + w] = obj.mask[:a.shape[0] - ay, :a.shape[1] - ax]
    k = a[sy0 - y0:sy1 - y0, sx0 - x0:sx1 - x0] > 0
    dst[k] = src[k]
    return out
