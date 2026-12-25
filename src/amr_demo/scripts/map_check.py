#!/usr/bin/env python3
"""How true and how complete is a lidar map? Comparison with the furniture of the world file.

    python3 map_check.py [map.yaml ...]

Prints, per room, the share of the free floor that is missing from the map (unknown or taken for
an obstacle) and the distance between mapped walls and the true outlines at lidar height.
A gap matters: where the robot drives through floor that is not on the map, the lidar sees
furniture that the localisation cannot match, and the estimated position drifts away.
"""
import os
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from coverage_check import local, world_solids  # noqa: E402

LIDAR_Z = 0.14


def outlines(solids, X, Y):
    """(distance to the nearest outline, inside or within 5 cm of something)."""
    dist, inside = np.full(X.shape, 9.0), np.zeros(X.shape, bool)
    for s in solids:
        x, y = local(s, X, Y)
        if s[0]:                                                            # cylinder
            d, near = np.abs(np.hypot(x, y) - s[5]), np.hypot(x, y) < s[5] + 0.05
        else:
            qx, qy = np.abs(x) - s[5], np.abs(y) - s[6]
            d = np.where((qx < 0) & (qy < 0), np.minimum(-qx, -qy),
                         np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)))
            near = (qx < 0.05) & (qy < 0.05)
        dist, inside = np.minimum(dist, d), inside | near
    return dist, inside


def main():
    files = sys.argv[1:] or [os.path.join(HERE, '..', '..', '..', 'maps', 'building_map_cad.yaml')]
    sem = yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'rooms.yaml')))
    solids = [s for s in world_solids(os.path.join(HERE, '..', 'worlds', 'amr_building.sdf'))
              if s[3] - s[7] <= LIDAR_Z <= s[3] + s[7]]
    st = sem['station']
    solids.append([0, st['front_x'] + st['depth'] / 2, st['centre_y'], 0.0, 0.0, st['depth'] / 2,
                   st['width'] / 2, 0.1])
    for f in files:
        meta = yaml.safe_load(open(f))
        img = cv2.imread(os.path.join(os.path.dirname(f), meta['image']), 0)[::-1]
        X, Y = np.meshgrid(meta['origin'][0] + (np.arange(img.shape[1]) + 0.5) * meta['resolution'],
                           meta['origin'][1] + (np.arange(img.shape[0]) + 0.5) * meta['resolution'])
        dist, inside = outlines(solids, X, Y)
        wall, free = img < 100, img == 254
        print(f'{os.path.basename(f)}: walls {100 * np.median(dist[wall]):.1f} cm from the truth '
              f'(median), {100 * np.percentile(dist[wall], 90):.1f} cm (90 % of the cells)')
        for r, info in sem['rooms'].items():
            x0, x1, y0, y1 = info['bounds']
            room = (X > x0 + 0.1) & (X < x1 - 0.1) & (Y > y0 + 0.1) & (Y < y1 - 0.1)
            floor = room & ~inside
            print(f'  Room {r}: {100 * (floor & ~free).sum() / floor.sum():4.1f} % of the free '
                  f'floor missing, walls {100 * np.median(dist[wall & room]):.1f} cm')


if __name__ == '__main__':
    main()
