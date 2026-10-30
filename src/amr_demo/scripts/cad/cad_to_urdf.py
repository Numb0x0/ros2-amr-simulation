#!/usr/bin/env python3
"""Convert the Fusion 360 STEP assembly (robot + 6-DOF arm, candle pose) into per-link
meshes and physically meaningful inertial data for the URDF.

  - Every part occurrence is assigned to one URDF link (LINK_RULES; default base_link).
  - Visual mesh per link: tessellated CAD, mm -> m, expressed in the link frame.
  - Collision mesh per arm link: convex hull of the visual mesh (simplified).
  - Mass per part: CAD/BOM masses (inspect log + arm BOM); servos use datasheet masses
    (the CAD servo bodies are envelope models). Unknown parts: volume x Al density.
  - Inertia per link: each part's mesh inertia scaled to its mass, combined with the
    parallel-axis theorem about the link centre of mass.
Outputs: meshes/<link>.stl, meshes/<link>_collision.stl, config/cad_links.yaml
Usage: cad_to_urdf.py <assembly.step> <cad_export_dir> <package_dir>
"""
import csv
import os
import re
import sys

import numpy as np
import trimesh
import yaml

from step_tools import read_step, occurrences, tessellate

MM = 0.001
AXLE_Z = 48.5            # wheel axle height = base_link origin (mm, from Parameters.csv)
# link frame origins in the candle pose, world coords (mm). Rotation = identity.
FRAMES = {
    'base_link': (0, 0, AXLE_Z),
    'wheel_fl': (145, 150, AXLE_Z), 'wheel_fr': (145, -150, AXLE_Z),
    'wheel_rl': (-145, 150, AXLE_Z), 'wheel_rr': (-145, -150, AXLE_Z),
    'link1': (125, 0, 177.0), 'link2': (125, 0, 257.25), 'link3': (125, 0, 407.25),
    'link4': (125, 0, 547.25), 'link5': (125, 0, 608.75), 'link6': (125, 0, 669.75),
    'finger_left': (125, 0, 721.25), 'finger_right': (125, 0, 721.25),
}


def has(*keys):
    return lambda n: any(k in n for k in keys)


def fs07(ids):
    return lambda n: 'FS-07' in n and n.rsplit(':', 1)[-1] in ids


LINK_RULES = [
    ('wheel_fl', has('Mecanum_Wheel_A:1')), ('wheel_rr', has('Mecanum_Wheel_A:2')),
    ('wheel_rl', has('Mecanum_Wheel_B:1')), ('wheel_fr', has('Mecanum_Wheel_B:2')),
    ('link1', has('AR-05 ', 'PUR-13 ', 'AR-06 ', 'REF-ACT-J2A', 'REF-ACT-J2B', 'FS-06 ')),
    ('link2', lambda n: has('AR-08 ', 'AR-09 ', 'AR-28A', 'AR-28B', 'AR-10 ', 'REF-ACT-J3',
                            'Cable_Clip:1')(n) or fs07({'1', '2', '3', '4'})(n)),
    ('link3', lambda n: has('AR-11 ', 'AR-12 ', 'AR-29A', 'AR-29B', 'AR-13 ', 'REF-ACT-J4',
                            'Cable_Clip:2', 'Cable_Clip:3')(n) or fs07({'5', '6', '7', '8'})(n)),
    ('link4', has('AR-14 ', 'REF-ACT-J5')),
    ('link5', has('AR-15 ', 'REF-ACT-J6')),
    ('finger_left', has('AR-19 ', 'AR-21 Finger:1', 'AR-23 Finger_Pad:1', 'Rack_m1_6x6x55:1',
                        'Bushing_Bronze_6x10x10:1', 'Bushing_Bronze_6x10x10:2')),
    ('finger_right', has('AR-20 ', 'AR-21 Finger:2', 'AR-23 Finger_Pad:2', 'Rack_m1_6x6x55:2',
                         'Bushing_Bronze_6x10x10:3', 'Bushing_Bronze_6x10x10:4')),
    ('link6', has('AR-16 ', 'AR-17 ', 'REF-ACT-GRIP', 'AR-18 ', 'Guide_Rod', 'AR-24 ', 'AR-25 ',
                  'REF-CAM', 'FS-08 ')),
]
DATASHEET_KG = {'XM430': 0.082, 'XM540': 0.165}
AL_DENSITY = 2.70e-6     # kg/mm^3


def link_of(name):
    for link, pred in LINK_RULES:
        if pred(name):
            return link
    return 'base_link'


def load_masses(export_dir):
    """component name (without :n) -> kg, from the arm BOM and the chassis inspect log."""
    m = {}
    bom = os.path.join(export_dir, 'arm', 'Arm_Component_BOM_CAD.csv')
    with open(bom) as fh:
        for row in csv.DictReader(fh):
            m[row['component'].strip()] = float(row['CAD_mass_kg_each'])
    log = os.path.join(export_dir, '..', 'logs', 'inspect_for_arm.txt')
    for line in open(log):
        mm = re.match(r'^(\S.*?):\d+\s+\S+\s+bb .* m=([\d.]+)', line)
        if mm:
            m[mm.group(1).strip()] = float(mm.group(2))
    return m


def part_mass(base, masses, volume_mm3):
    for k, v in DATASHEET_KG.items():
        if k in base:
            return v, 'datasheet'
    if base in masses and masses[base] > 0:
        return masses[base], 'CAD'
    return volume_mm3 * AL_DENSITY, 'volume*Al'


def main():
    step, export_dir, pkg = sys.argv[1:4]
    masses = load_masses(export_dir)
    os.makedirs(os.path.join(pkg, 'meshes'), exist_ok=True)
    doc, st = read_step(step)
    links = {}
    report = []
    for names, shape in occurrences(st):
        full = ' / '.join(n for n in names if n)
        leaf = names[-1] if names else full
        base = leaf.rsplit(':', 1)[0].strip()
        link = link_of(full)
        v, f = tessellate(shape, deflection=0.8, angular=0.6)
        if not f:
            continue
        mesh = trimesh.Trimesh(np.array(v), np.array(f), process=True)
        vol = abs(mesh.volume) if mesh.is_volume else 0.0
        kg, src = part_mass(base, masses, vol)
        if mesh.is_volume and vol > 1e-9:
            com = mesh.center_mass
            inertia = mesh.moment_inertia * (kg / vol)        # density-scaled, about COM, kg*mm^2
        else:   # not watertight: treat as a solid box over its bounds
            lo, hi = mesh.bounds
            com = (lo + hi) / 2
            sx, sy, sz = hi - lo
            inertia = np.diag([kg * (sy**2 + sz**2), kg * (sx**2 + sz**2),
                               kg * (sx**2 + sy**2)]) / 12.0
        links.setdefault(link, []).append((mesh, kg, com, inertia, full))
        report.append((link, full, round(kg, 4), src, len(mesh.faces), mesh.is_volume))

    out = {}
    for link, parts in sorted(links.items()):
        origin = np.array(FRAMES[link])
        total = sum(p[1] for p in parts)
        com = sum(p[1] * p[2] for p in parts) / total
        I = np.zeros((3, 3))
        for mesh, kg, c, inertia, _ in parts:          # parallel-axis to the link COM
            d = c - com
            I += inertia + kg * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        merged = trimesh.util.concatenate([p[0] for p in parts])
        merged.apply_translation(-origin)
        merged.apply_scale(MM)
        merged.export(os.path.join(pkg, 'meshes', f'{link}.stl'))
        if link.startswith('link') or link.startswith('finger'):
            merged.convex_hull.export(os.path.join(pkg, 'meshes', f'{link}_collision.stl'))
        lo, hi = merged.bounds
        out[link] = {
            'mass': round(float(total), 5),
            'com': [round(float(x), 5) for x in (com - origin) * MM],
            'inertia': {k: float(f'{v:.4g}') for k, v in zip(
                ['ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'],
                [I[0, 0] * MM**2, I[0, 1] * MM**2, I[0, 2] * MM**2, I[1, 1] * MM**2,
                 I[1, 2] * MM**2, I[2, 2] * MM**2])},
            'frame_origin_world': [round(float(x) * MM, 5) for x in origin],
            'bounds_in_link': [[round(float(x), 4) for x in lo], [round(float(x), 4) for x in hi]],
            'triangles': int(len(merged.faces)), 'parts': len(parts)}
    with open(os.path.join(pkg, 'config', 'cad_links.yaml'), 'w') as fh:
        fh.write('# GENERATED by scripts/cad/cad_to_urdf.py from the Fusion 360 STEP export\n')
        yaml.safe_dump(out, fh, sort_keys=False)
    for r in sorted(report):
        print(f'{r[0]:13s} {r[2]:8.4f} kg {r[3]:10s} tris {r[4]:6d} closed={r[5]}  {r[1][:60]}')
    print('\nLINK SUMMARY')
    for link, d in out.items():
        print(f"{link:13s} m={d['mass']:7.3f} kg com={d['com']} tris={d['triangles']} parts={d['parts']}")
    print('TOTAL MASS', round(sum(d['mass'] for d in out.values()), 3), 'kg')


if __name__ == '__main__':
    main()
