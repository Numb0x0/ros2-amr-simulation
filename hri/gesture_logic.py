"""Hand-gesture classification from MediaPipe hand landmarks (pure Python, no camera).

Static gestures from one frame of 21 landmarks (x, y normalised image coordinates, y down):
    fist        no finger extended
    open_palm   all four fingers and the thumb extended
    victory     index and middle extended, ring and pinky folded
Dynamic gestures from a short history of positions:
    wave        open palm whose x position reverses direction at least 3 times in 1.5 s
    circle      index fingertip (index finger extended alone) travels at least 300 degrees
                around the centre of its recent path
A gesture is only reported after it was seen in `hold_frames` consecutive frames
(debouncing) and not again within `cooldown_s` (no command repeats while the hand stays
up). The emergency-stop gesture (fist) uses its own shorter hold and no cooldown.
"""
import math
import time
from collections import deque

TIPS = {'index': 8, 'middle': 12, 'ring': 16, 'pinky': 20}
PIPS = {'index': 6, 'middle': 10, 'ring': 14, 'pinky': 18}
WRIST, THUMB_TIP, THUMB_IP, INDEX_MCP, PINKY_MCP, MIDDLE_MCP = 0, 4, 3, 5, 17, 9


def _d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def fingers_extended(lm):
    """{'index': bool, ..., 'thumb': bool}. A finger is extended when its tip is clearly
    farther from the wrist than its middle joint (works for any hand rotation)."""
    out = {f: _d(lm[TIPS[f]], lm[WRIST]) > 1.15 * _d(lm[PIPS[f]], lm[WRIST]) for f in TIPS}
    palm = _d(lm[INDEX_MCP], lm[PINKY_MCP]) or 1e-6
    out['thumb'] = _d(lm[THUMB_TIP], lm[PINKY_MCP]) > 1.25 * palm and \
        _d(lm[THUMB_TIP], lm[INDEX_MCP]) > 0.6 * palm
    return out


def static_gesture(lm):
    """'fist' | 'open_palm' | 'victory' | 'point' | None for one hand."""
    e = fingers_extended(lm)
    four = [e['index'], e['middle'], e['ring'], e['pinky']]
    if not any(four):
        return 'fist'
    if all(four) and e['thumb']:
        return 'open_palm'
    if e['index'] and e['middle'] and not e['ring'] and not e['pinky']:
        return 'victory'
    if e['index'] and not e['middle'] and not e['ring'] and not e['pinky']:
        return 'point'
    return None


class GestureTracker:
    """Feed one hand's landmarks per frame; get debounced gesture events back."""

    def __init__(self, hold_frames=6, estop_hold_frames=3, cooldown_s=2.0, history_s=1.5,
                 clock=time.monotonic):
        self.hold_frames, self.estop_hold = hold_frames, estop_hold_frames
        self.cooldown, self.history_s, self.clock = cooldown_s, history_s, clock
        self.last, self.count = None, 0
        self.fired = {}                       # gesture -> time it was last reported
        self.active = None                    # gesture being held (fires once)
        self.palm_x = deque()                 # (t, x) of the palm centre while open
        self.tip = deque()                    # (t, x, y) of the index tip while pointing

    def _fire(self, g, now, cooldown=None):
        cd = self.cooldown if cooldown is None else cooldown
        if now - self.fired.get(g, -1e9) < cd:
            return None
        self.fired[g] = now
        return g

    def update(self, lm):
        """lm: 21 (x, y) tuples, or None when no hand is visible. Returns a gesture name
        ('fist', 'open_palm', 'victory', 'wave', 'circle') or None."""
        now = self.clock()
        if lm is None:
            self.last, self.count, self.active = None, 0, None
            self.palm_x.clear()
            self.tip.clear()
            return None
        g = static_gesture(lm)
        self.count = self.count + 1 if g == self.last else 1
        self.last = g
        if g != self.active:
            self.active = None
        # ---- dynamic: wave (open palm moving side to side)
        if g == 'open_palm':
            self.palm_x.append((now, lm[MIDDLE_MCP][0]))
            while self.palm_x and now - self.palm_x[0][0] > self.history_s:
                self.palm_x.popleft()
            xs = [x for _, x in self.palm_x]
            if len(xs) >= 8 and max(xs) - min(xs) > 0.08:
                turns, direction = 0, 0
                for a, b in zip(xs, xs[1:]):
                    d = (b > a + 0.004) - (b < a - 0.004)
                    if d and direction and d != direction:
                        turns += 1
                    direction = d or direction
                if turns >= 3:
                    self.palm_x.clear()
                    self.active = 'open_palm'          # do not also report "open palm"
                    return self._fire('wave', now)
        else:
            self.palm_x.clear()
        # ---- dynamic: circle (index fingertip drawing a circle)
        if g == 'point':
            self.tip.append((now, lm[TIPS['index']][0], lm[TIPS['index']][1]))
            while self.tip and now - self.tip[0][0] > 2.5:
                self.tip.popleft()
            if len(self.tip) >= 12:
                cx = sum(p[1] for p in self.tip) / len(self.tip)
                cy = sum(p[2] for p in self.tip) / len(self.tip)
                r = [math.hypot(p[1] - cx, p[2] - cy) for p in self.tip]
                if min(r) > 0.02 and max(r) < 3.5 * min(r):       # roughly a ring
                    total = 0.0
                    ang = [math.atan2(p[2] - cy, p[1] - cx) for p in self.tip]
                    for a, b in zip(ang, ang[1:]):
                        total += math.atan2(math.sin(b - a), math.cos(b - a))
                    if abs(total) > math.radians(300):
                        self.tip.clear()
                        # image y is down: positive angle = clockwise on screen
                        return self._fire('circle_cw' if total > 0 else 'circle_ccw', now)
        else:
            self.tip.clear()
        # ---- static gestures, debounced; each fires once per hold
        if g in ('fist', 'open_palm', 'victory') and self.active != g:
            need = self.estop_hold if g == 'fist' else self.hold_frames
            if g == 'open_palm':
                need = max(need, 12)          # give a wave time to be recognised first
            if self.count >= need:
                self.active = g
                return self._fire(g, now, cooldown=0.0 if g == 'fist' else None)
        return None
