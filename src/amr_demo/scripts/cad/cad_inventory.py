#!/usr/bin/env python3
"""Inventory a STEP assembly: every part occurrence with its global bounding box (mm)."""
import sys
import numpy as np
from step_tools import read_step, occurrences, bbox, tessellate

path = sys.argv[1]
doc, st = read_step(path)
occ = occurrences(st)
print(f'{len(occ)} leaf occurrences in {path}')
rows = []
for names, shape in occ:
    (x0, y0, z0), (x1, y1, z1) = bbox(shape)
    rows.append((' / '.join(n for n in names if n), x0, y0, z0, x1, y1, z1))
for r in rows:
    if 'Roller' in r[0]:
        continue
    print(f'{r[0][:70]:70s} x[{r[1]:8.1f},{r[4]:8.1f}] y[{r[2]:8.1f},{r[5]:8.1f}] z[{r[3]:7.1f},{r[6]:7.1f}]')
print('rollers:', sum('Roller' in r[0] for r in rows))
# roller axis of the lowest roller of each wheel (principal direction of its vertices)
for names, shape in occ:
    full = ' / '.join(names)
    if 'Roller' not in full:
        continue
    (x0, y0, z0), (x1, y1, z1) = bbox(shape)
    if z0 < 3.0:
        v, _ = tessellate(shape, 0.3)
        v = np.array(v); v -= v.mean(0)
        w, vec = np.linalg.eigh(v.T @ v)
        ax = vec[:, -1]; ax = ax * np.sign(ax[0] if abs(ax[0]) > 1e-6 else 1)
        print(f'LOWEST ROLLER {full[:60]:60s} centre ({(x0+x1)/2:7.1f},{(y0+y1)/2:7.1f}) axis {np.round(ax, 3)}')
