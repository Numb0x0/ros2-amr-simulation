"""Unit tests for gesture_logic with synthetic hand landmarks (no camera needed).
    python3 hri/test_gesture_logic.py"""
import math

from gesture_logic import GestureTracker, static_gesture


def hand(index=True, middle=True, ring=True, pinky=True, thumb=True, cx=0.5, cy=0.6, s=0.1):
    """A schematic upright right hand: wrist at the bottom, fingers pointing up."""
    lm = [(0.0, 0.0)] * 21
    lm[0] = (cx, cy + 1.0 * s)                                  # wrist
    cols = {'index': -0.45, 'middle': -0.15, 'ring': 0.15, 'pinky': 0.45}
    base = {'index': 5, 'middle': 9, 'ring': 13, 'pinky': 17}
    ext = {'index': index, 'middle': middle, 'ring': ring, 'pinky': pinky}
    for f, col in cols.items():
        b = base[f]
        x = cx + col * s
        lm[b] = (x, cy)                                         # MCP
        lm[b + 1] = (x, cy - 0.45 * s)                          # PIP
        if ext[f]:
            lm[b + 2] = (x, cy - 0.8 * s)
            lm[b + 3] = (x, cy - 1.1 * s)                       # tip far from the wrist
        else:
            lm[b + 2] = (x, cy - 0.3 * s)
            lm[b + 3] = (x, cy + 0.1 * s)                       # tip curled to the palm
    lm[1] = (cx - 0.5 * s, cy + 0.7 * s)
    lm[2] = (cx - 0.7 * s, cy + 0.45 * s)
    lm[3] = (cx - 0.9 * s, cy + 0.25 * s) if thumb else (cx - 0.5 * s, cy + 0.3 * s)
    lm[4] = (cx - 1.15 * s, cy + 0.05 * s) if thumb else (cx - 0.2 * s, cy + 0.2 * s)
    return lm


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


def run(frames, dt=1 / 15, **kw):
    c = Clock()
    tr = GestureTracker(clock=c, **kw)
    out = []
    for lm in frames:
        g = tr.update(lm)
        if g:
            out.append(g)
        c.t += dt
    return out


FIST = hand(False, False, False, False, False)
PALM = hand()
VICTORY = hand(True, True, False, False, False)
POINT = hand(True, False, False, False, False)
checks = [
    ('static fist', static_gesture(FIST) == 'fist'),
    ('static open palm', static_gesture(PALM) == 'open_palm'),
    ('static victory', static_gesture(VICTORY) == 'victory'),
    ('static point', static_gesture(POINT) == 'point'),
    ('three fingers is no gesture', static_gesture(hand(True, True, True, False, False)) is None),
    ('fist fires after 3 frames, once per hold', run([FIST] * 30) == ['fist']),
    ('2 fist frames (a flicker) do not fire', run([FIST] * 2 + [None] * 5) == []),
    ('fist fires again after the hand was lowered', run([FIST] * 5 + [None] * 3 + [FIST] * 5)
     == ['fist', 'fist']),
    ('victory needs 6 frames', run([VICTORY] * 5 + [None]) == [] and run([VICTORY] * 8) == ['victory']),
    ('held palm = open_palm (pause)', run([PALM] * 20) == ['open_palm']),
    ('waving palm = wave, not pause',
     run([hand(cx=0.5 + 0.12 * math.sin(2 * math.pi * 2.0 * i / 15)) for i in range(40)])[:1]
     == ['wave']),
    ('index circle = circle',
     run([hand(True, False, False, False, False, cx=0.5 + 0.08 * math.cos(2 * math.pi * i / 25),
               cy=0.5 + 0.08 * math.sin(2 * math.pi * i / 25)) for i in range(40)])[:1]
     == ['circle_cw']),
    ('still pointing finger is not a circle', run([POINT] * 40) == []),
    ('no hand = nothing', run([None] * 20) == []),
]
bad = [name for name, ok in checks if not ok]
for name, ok in checks:
    print('PASS' if ok else 'FAIL', name)
print(f'{len(checks) - len(bad)}/{len(checks)} passed')
raise SystemExit(1 if bad else 0)
