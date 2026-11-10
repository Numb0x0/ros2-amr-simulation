#!/usr/bin/env python3
"""Generate the six-room indoor building world for the AMR mobile-manipulation demo.

Usage:
    python3 gen_building_world.py [--out ../worlds/amr_building.sdf]
                                  [--rooms-out ../config/rooms.yaml]

Every dimension that depends on the robot (door width, pick-stand height, place-table
height, approach distance) is a constant at the top, so the world is regenerated rather
than hand-edited when the CAD geometry changes.

Layout (metres, ROS convention: +x east/forward, +y north/left, z up):

    y= 6 +-----------+-----------+-----------+
         |  Room A   =  Room B   |  Room C   |     '=' inter-room door
         |           |           |           |
    y= 1 +---  ---------  ---------  --------+     gaps = doorways
         |            corridor (2 m)         |     robot spawns at (0, 0)
    y=-1 +---  ---------  ---------  --------+
         |  Room D   |  Room E   =  Room F   |
         |           |           |           |
    y=-6 +-----------+-----------+-----------+
       x=-9        x=-3         x=3         x=9
"""

import argparse
import math
import os

# ------------------------------------------------------------------ parameters
WALL_T = 0.15            # wall thickness
WALL_H = 1.00            # wall height
DOOR_W = 1.40            # doorway clear width (robot_radius 0.27 + inflation needs > ~1.2)
X_MIN, X_MAX = -9.0, 9.0
Y_MIN, Y_MAX = -6.0, 6.0
CORR_Y = 1.0             # corridor walls at y = +/-1
ROOM_SPLIT_X = (-3.0, 3.0)

# Arm reach (CAD 6-DOF arm, MoveIt test 2026-10-30): a top-down grasp reaches the floor at
# 0.155-0.28 m from J1, but the J4 limit caps a top-down TCP at ~0.23 m height. So the box
# lies on the floor and the destination is a low (coffee) table.
BOX_POS = (-6.3, 3.6)    # red box on the floor of Room A, ~1.4 m in front of the Room A goal
# Small graspable objects (gz model name, colour, room, x, y). Positions are used to build
# the world and are written to rooms.yaml as ground truth for the TEST VERIFIER only: the
# robot finds objects with its camera. Room B holds all three colours (selection test).
OBJECTS = [
    ('red_box', 'red', 'A', BOX_POS[0], BOX_POS[1]),
    ('red_box_b', 'red', 'B', -0.5, 3.6),
    ('green_box_b', 'green', 'B', 0.5, 3.6),
    ('blue_box_b', 'blue', 'B', 0.0, 4.2),
    ('blue_box_c', 'blue', 'C', 6.2, 3.0),
    ('green_box_f', 'green', 'F', 6.3, -3.5),
]
OBJECT_RGB = {'red': (0.9, 0.05, 0.05), 'green': (0.05, 0.8, 0.05), 'blue': (0.05, 0.1, 0.9)}
DROP_AHEAD = 0.325       # floor drop zone: this far ahead of the room's nav goal (J1 + 0.20)
DROP_PAD = 0.50          # drop-zone marker edge length (visual only)
ROOM_DOORS = {'A': (-6, 1), 'B': (0, 1), 'C': (6, 1), 'D': (-6, -1), 'E': (0, -1), 'F': (6, -1)}
PLACE_TABLE_H = 0.15     # destination table top height (Room E); lidar plane 0.139 hits the top
BOX_SIZE = 0.04          # red box edge length (gripper opens 40-70 mm)
BOX_MASS = 0.08
TABLE_E = (0.0, -4.8, 0.80, 0.60)   # x, y, lx, ly
PLACE_INSET = 0.06       # box centre this far inside the table's north edge
ROBOT_TO_TCP = 0.335     # base_footprint -> TCP forward distance used for placing (J1 + 0.21)

ROOM_COLORS = {          # floor tint per room, RGB
    'A': (0.85, 0.55, 0.55), 'B': (0.55, 0.80, 0.55), 'C': (0.55, 0.65, 0.90),
    'D': (0.90, 0.85, 0.50), 'E': (0.75, 0.60, 0.90), 'F': (0.95, 0.70, 0.45),
}
ROOM_BOUNDS = {          # (x0, x1, y0, y1) interior of each room
    'A': (-9, -3, 1, 6), 'B': (-3, 3, 1, 6), 'C': (3, 9, 1, 6),
    'D': (-9, -3, -6, -1), 'E': (-3, 3, -6, -1), 'F': (3, 9, -6, -1),
}


# ------------------------------------------------------------------ SDF helpers
def material(rgb, a=1.0):
    r, g, b = rgb
    return (f'<material><ambient>{r*0.6:.3f} {g*0.6:.3f} {b*0.6:.3f} {a}</ambient>'
            f'<diffuse>{r:.3f} {g:.3f} {b:.3f} {a}</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular></material>')


def box_geom(sx, sy, sz):
    return f'<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>'


def cyl_geom(r, h):
    return f'<geometry><cylinder><radius>{r:.4f}</radius><length>{h:.4f}</length></cylinder></geometry>'


def part(name, pose, geom, rgb, collide=True, mu=None):
    """A visual (+ collision) element at `pose` (x y z) relative to the link."""
    x, y, z = pose
    out = (f'<visual name="{name}_v"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>'
           f'{geom}{material(rgb)}</visual>')
    if collide:
        fr = ''
        if mu is not None:
            fr = (f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction>'
                  f'</surface>')
        out += (f'<collision name="{name}_c"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>'
                f'{geom}{fr}</collision>')
    return out


def static_model(name, x, y, yaw, parts):
    return (f'\n    <model name="{name}"><static>true</static>'
            f'<pose>{x:.4f} {y:.4f} 0 0 0 {yaw:.4f}</pose>'
            f'<link name="link">{"".join(parts)}</link></model>')


def box_inertia(m, sx, sy, sz):
    return (f'<inertial><mass>{m}</mass><inertia>'
            f'<ixx>{m*(sy*sy+sz*sz)/12:.6g}</ixx><iyy>{m*(sx*sx+sz*sz)/12:.6g}</iyy>'
            f'<izz>{m*(sx*sx+sy*sy)/12:.6g}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>'
            f'</inertia></inertial>')


def dynamic_box(name, x, y, sx, sy, sz, m, rgb, mu=0.8, z0=0.0):
    geom = box_geom(sx, sy, sz)
    return (f'\n    <model name="{name}"><pose>{x:.4f} {y:.4f} {z0 + sz/2:.4f} 0 0 0</pose>'
            f'<link name="link">{box_inertia(m, sx, sy, sz)}'
            f'<collision name="c">{geom}<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2>'
            f'</ode></friction></surface></collision>'
            f'<visual name="v">{geom}{material(rgb)}</visual></link></model>')


# ------------------------------------------------------------------ furniture
WOOD = (0.55, 0.38, 0.22)
GREY = (0.45, 0.45, 0.48)
DARK = (0.20, 0.20, 0.22)
WHITE = (0.85, 0.85, 0.82)


def table(name, x, y, lx, ly, h, yaw=0.0, rgb=WOOD):
    """Table top + legs + skirt panels. The skirts make the footprint visible to a 2D
    lidar at any mounting height below the top, so Nav2 never plans underneath it."""
    top_t, leg, skirt_t = 0.04, 0.05, 0.02
    p = [part('top', (0, 0, h - top_t/2), box_geom(lx, ly, top_t), rgb, mu=1.0)]
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        p.append(part(f'leg{i}', (sx*(lx/2-leg/2), sy*(ly/2-leg/2), (h-top_t)/2),
                      box_geom(leg, leg, h-top_t), rgb))
    sk_h = h - top_t - 0.05
    sk_z = 0.05 + sk_h/2
    p.append(part('sk_n', (0, ly/2-skirt_t/2, sk_z), box_geom(lx-2*leg, skirt_t, sk_h), rgb))
    p.append(part('sk_s', (0, -ly/2+skirt_t/2, sk_z), box_geom(lx-2*leg, skirt_t, sk_h), rgb))
    p.append(part('sk_e', (lx/2-skirt_t/2, 0, sk_z), box_geom(skirt_t, ly-2*leg, sk_h), rgb))
    p.append(part('sk_w', (-lx/2+skirt_t/2, 0, sk_z), box_geom(skirt_t, ly-2*leg, sk_h), rgb))
    return static_model(name, x, y, yaw, p)


def chair(name, x, y, yaw=0.0):
    s, seat_h = 0.42, 0.45
    p = [part('base', (0, 0, (seat_h-0.04)/2), box_geom(s*0.8, s*0.8, seat_h-0.04), DARK),
         part('seat', (0, 0, seat_h-0.02), box_geom(s, s, 0.04), GREY),
         part('back', (-s/2+0.02, 0, seat_h+0.22), box_geom(0.04, s, 0.44), GREY)]
    return static_model(name, x, y, yaw, p)


def cabinet(name, x, y, lx, ly, h, yaw=0.0, rgb=GREY):
    return static_model(name, x, y, yaw, [part('body', (0, 0, h/2), box_geom(lx, ly, h), rgb)])


def shelf(name, x, y, lx, ly, h, yaw=0.0):
    p = [part('body', (0, 0, h/2), box_geom(lx, ly, h), WOOD)]
    for k in range(1, 4):   # visual-only shelf lines
        p.append(part(f'line{k}', (0, -ly/2-0.002, k*h/4), box_geom(lx*0.96, 0.004, 0.02),
                      DARK, collide=False))
    return static_model(name, x, y, yaw, p)


def pillar(name, x, y, r=0.25, h=WALL_H):
    return static_model(name, x, y, 0, [part('body', (0, 0, h/2), cyl_geom(r, h), WHITE)])


def plant(name, x, y):
    p = [part('pot', (0, 0, 0.15), cyl_geom(0.18, 0.30), (0.6, 0.3, 0.2)),
         part('leaves', (0, 0, 0.55), cyl_geom(0.22, 0.50), (0.2, 0.55, 0.25), collide=False)]
    return static_model(name, x, y, 0, p)


# ------------------------------------------------------------------ walls
def wall_segments(name, axis, fixed, start, end, doors):
    """Wall along `axis` ('x' or 'y') at constant `fixed`, from start to end, with doorway
    gaps. doors: list of (centre, width)."""
    cuts = sorted((c - w/2, c + w/2) for c, w in doors)
    segs, cur = [], start
    for a, b in cuts:
        if a > cur:
            segs.append((cur, a))
        cur = max(cur, b)
    if cur < end:
        segs.append((cur, end))
    out = []
    for i, (a, b) in enumerate(segs):
        length, mid = b - a, (a + b) / 2
        if axis == 'x':
            g, pos = box_geom(length + WALL_T, WALL_T, WALL_H), (mid, fixed)
        else:
            g, pos = box_geom(WALL_T, length + WALL_T, WALL_H), (fixed, mid)
        out.append(static_model(f'{name}_{i}', pos[0], pos[1], 0,
                                [part('w', (0, 0, WALL_H/2), g, (0.92, 0.90, 0.85))]))
    return out


def build_walls():
    w = []
    w += wall_segments('wall_outer_n', 'x', Y_MAX, X_MIN, X_MAX, [])
    w += wall_segments('wall_outer_s', 'x', Y_MIN, X_MIN, X_MAX, [])
    w += wall_segments('wall_outer_w', 'y', X_MIN, Y_MIN, Y_MAX, [])
    w += wall_segments('wall_outer_e', 'y', X_MAX, Y_MIN, Y_MAX, [])
    room_doors = [(-6.0, DOOR_W), (0.0, DOOR_W), (6.0, DOOR_W)]
    w += wall_segments('wall_corr_n', 'x', CORR_Y, X_MIN, X_MAX, room_doors)
    w += wall_segments('wall_corr_s', 'x', -CORR_Y, X_MIN, X_MAX, room_doors)
    # partitions between rooms; A-B and E-F have an inter-room door (gives alternative routes)
    w += wall_segments('wall_ab', 'y', ROOM_SPLIT_X[0], CORR_Y, Y_MAX, [(4.0, DOOR_W)])
    w += wall_segments('wall_bc', 'y', ROOM_SPLIT_X[1], CORR_Y, Y_MAX, [])
    w += wall_segments('wall_de', 'y', ROOM_SPLIT_X[0], Y_MIN, -CORR_Y, [])
    w += wall_segments('wall_ef', 'y', ROOM_SPLIT_X[1], Y_MIN, -CORR_Y, [(-4.0, DOOR_W)])
    return w


def floors():
    out = []
    for room, (x0, x1, y0, y1) in ROOM_BOUNDS.items():
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        out.append(static_model(f'floor_{room}', cx, cy, 0, [
            part('tile', (0, 0, 0.001), box_geom(x1 - x0 - WALL_T, y1 - y0 - WALL_T, 0.002),
                 ROOM_COLORS[room], collide=False)]))
    return out


def room_goal(r):
    dx, dy = ROOM_DOORS[r]
    inward = 1.0 if dy > 0 else -1.0          # north rooms open upward, south downward
    return dx, dy + inward * 1.2, inward * math.pi / 2, inward


def drop_zone(r):
    gx, gy, _, inward = room_goal(r)
    return gx, gy + inward * DROP_AHEAD


def drop_pads():
    """Visual-only floor markers where the robot puts objects down in rooms without a
    placement table (pale, unsaturated: invisible to the colour detector)."""
    out = []
    for r in ROOM_BOUNDS:
        if r == 'E':
            continue                           # Room E has the target table
        x, y = drop_zone(r)
        out.append(static_model(f'drop_zone_{r}', x, y, 0, [
            part('pad', (0, 0, 0.0025), box_geom(DROP_PAD, DROP_PAD, 0.001),
                 (0.95, 0.95, 0.90), collide=False),
            part('mark', (0, 0, 0.003), box_geom(0.10, 0.10, 0.001),
                 (0.25, 0.25, 0.25), collide=False)]))
    return out


# ------------------------------------------------------------------ rooms
def furniture():
    f = []
    # Room A: source room. The red box lies on the open floor (see movable()).
    f.append(cabinet('a_cabinet', -8.55, 3.5, 0.60, 1.20, 1.00))
    f.append(table('a_table', -4.3, 5.25, 1.20, 0.70, 0.72))
    f.append(chair('a_chair', -4.3, 4.55, yaw=math.pi/2))
    f.append(cabinet('a_box', -7.6, 1.8, 0.50, 0.50, 0.50, rgb=(0.6, 0.5, 0.3)))
    # Room B: shelves, pillar, a movable box, chairs.
    f.append(shelf('b_shelf', 0.0, 5.7, 2.00, 0.40, 1.20))
    f.append(pillar('b_pillar', 1.5, 3.0))
    f.append(chair('b_chair1', 1.9, 4.8))
    f.append(chair('b_chair2', -1.6, 4.9, yaw=math.pi))
    # Room C: two cabinets forming a 0.9 m narrow passage, table, boxes.
    f.append(cabinet('c_cab_w', 5.1, 3.5, 1.20, 0.50, 1.00))
    f.append(cabinet('c_cab_e', 7.2, 3.5, 1.20, 0.50, 1.00))
    f.append(table('c_table', 7.6, 5.2, 1.20, 0.70, 0.72))
    f.append(cabinet('c_box', 4.0, 5.3, 0.50, 0.50, 0.50, rgb=(0.6, 0.5, 0.3)))
    # Room D: desks, pillar, box.
    f.append(table('d_desk1', -7.0, -5.4, 1.60, 0.70, 0.72))
    f.append(table('d_desk2', -4.6, -5.4, 1.60, 0.70, 0.72))
    f.append(pillar('d_pillar', -6.0, -3.2))
    f.append(cabinet('d_box', -8.3, -2.0, 0.50, 0.50, 0.50, rgb=(0.6, 0.5, 0.3)))
    # Room E: destination. Target table approachable from the north.
    tx, ty, tlx, tly = TABLE_E
    f.append(table('target_table', tx, ty, tlx, tly, PLACE_TABLE_H, rgb=(0.35, 0.25, 0.15)))
    f.append(cabinet('e_sofa', -2.55, -3.5, 0.60, 1.60, 0.80, rgb=(0.3, 0.35, 0.55)))
    f.append(chair('e_chair', 1.9, -2.2))
    f.append(plant('e_plant', 2.4, -5.4))
    # Room F: shelf, pillar.
    f.append(shelf('f_shelf', 8.6, -3.5, 0.40, 2.00, 1.20, yaw=0.0))
    f.append(pillar('f_pillar', 6.5, -5.0))
    # Corridor: one bin against the south wall.
    f.append(static_model('corr_bin', 4.5, -0.78, 0,
                          [part('bin', (0, 0, 0.3), cyl_geom(0.15, 0.6), (0.3, 0.5, 0.3))]))
    return f


ANIMALS = [   # (name, model, x, y, yaw): Room D, well away from the entry pose and drop zone
    ('d_horse_1', 'horse', -7.7, -4.0, 0.5),
    ('d_horse_2', 'horse', -4.4, -3.9, 2.4),
]


def animals():
    return [f'\n    <include><uri>model://{model}</uri><name>{name}</name>'
            f'<pose>{x} {y} 0 0 0 {yaw}</pose></include>' for name, model, x, y, yaw in ANIMALS]


def movable():
    m = []
    m.append(dynamic_box('b_movable_box', -1.2, 2.5, 0.40, 0.40, 0.40, 3.0, (0.7, 0.6, 0.2)))
    m.append(dynamic_box('f_movable_box1', 5.0, -2.5, 0.40, 0.40, 0.40, 3.0, (0.7, 0.6, 0.2)))
    m.append(dynamic_box('f_movable_box2', 7.2, -4.2, 0.40, 0.40, 0.40, 3.0, (0.7, 0.6, 0.2)))
    # Graspable objects on the floor (red / green / blue, several rooms).
    for name, colour, _room, x, y in OBJECTS:
        m.append(dynamic_box(name, x, y, BOX_SIZE, BOX_SIZE, BOX_SIZE, BOX_MASS,
                             OBJECT_RGB[colour], mu=1.0, z0=0.0005))
    return m


HEADER = """<?xml version="1.0" ?>
<!-- GENERATED by src/amr_demo/scripts/gen_building_world.py - edit the generator, not this file -->
<sdf version="1.9">
  <world name="amr_building">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.7 0.75 0.8 1</background>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 30</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 30</size></plane></geometry>
          <material><ambient>0.35 0.35 0.35 1</ambient><diffuse>0.5 0.5 0.5 1</diffuse></material>
        </visual>
      </link>
    </model>"""

FOOTER = "\n  </world>\n</sdf>\n"


def rooms_yaml():
    """Semantic map: room centres, doorway waypoints and manipulation approach poses
    (map frame == world frame because the robot spawns at the world origin)."""
    lines = ['# GENERATED by gen_building_world.py - room semantics for the task commander',
             'rooms:']
    for r, (x0, x1, y0, y1) in ROOM_BOUNDS.items():
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        dx, dy = ROOM_DOORS[r]
        gx, gy, gyaw, _ = room_goal(r)
        zx, zy = drop_zone(r)
        lines += [f'  {r}:', f'    label: "Room {r}"',
                  f'    bounds: [{x0}, {x1}, {y0}, {y1}]   # x0, x1, y0, y1',
                  f'    centre: [{cx}, {cy}]',
                  f'    doorway: [{dx}, {dy}]',
                  f'    nav_goal: [{gx}, {gy}, {gyaw:.4f}]   # x, y, yaw inside the room',
                  f'    drop_zone: [{zx}, {zy:.3f}]   # floor point for deliveries (no table)']
    tx, ty, tlx, tly = TABLE_E
    edge_n = ty + tly / 2                      # the table is approached from the north
    place_y = edge_n - PLACE_INSET
    lines += ['object_defaults:  # what the robot assumes about a graspable object',
              f'  size: [{BOX_SIZE}, {BOX_SIZE}, {BOX_SIZE}]',
              'objects:          # SIMULATION GROUND TRUTH. Used only (a) by the test verifier and',
              '                  # (b) by the grasp lock, which must name the Gazebo model the',
              '                  # fingers already hold. Never used to find or approach an object:',
              '                  # the mission executive does not read this section.']
    for name, colour, room, x, y in OBJECTS:
        lines += [f'  {name}:', f'    gz_name: {name}', f'    colour: {colour}',
                  '    type: box', f'    room: {room}',
                  f'    size: [{BOX_SIZE}, {BOX_SIZE}, {BOX_SIZE}]',
                  f'    initial_pose: [{x}, {y}, {BOX_SIZE/2:.3f}]']
    lines += ['hazards:          # SIMULATION GROUND TRUTH for the test verifier only']
    for name, model, x, y, _ in ANIMALS:
        lines += [f'  {name}: {{kind: {model}, room: D, pose: [{x}, {y}]}}']
    lines += ['surfaces:         # static furniture from the building plan (like the map)',
              '  table_E:',
              '    gz_name: target_table', '    room: E',
              f'    top_centre: [{tx}, {ty}, {PLACE_TABLE_H:.3f}]',
              f'    size: [{tlx}, {tly}]',
              f'    edge_north_y: {edge_n:.3f}',
              f'    place_point: [{tx}, {place_y:.3f}, {PLACE_TABLE_H + BOX_SIZE/2:.3f}]',
              f'    approach_pose: [{tx}, {place_y + ROBOT_TO_TCP:.3f}, {-math.pi/2:.4f}]   # x, y, yaw',
              f'    pre_approach_pose: [{tx}, {place_y + ROBOT_TO_TCP + 0.65:.3f}, {-math.pi/2:.4f}]   # edge 0.74 m from the lidar (min range 0.45)',
              'spawn: [0.0, 0.0, 0.0]']
    return '\n'.join(lines) + '\n'


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(here, '..', 'worlds', 'amr_building.sdf'))
    ap.add_argument('--rooms-out', default=os.path.join(here, '..', 'config', 'rooms.yaml'))
    a = ap.parse_args()
    body = ''.join(floors() + drop_pads() + build_walls() + furniture() + animals() + movable())
    with open(a.out, 'w') as fh:
        fh.write(HEADER + body + FOOTER)
    with open(a.rooms_out, 'w') as fh:
        fh.write(rooms_yaml())
    print(f'wrote {os.path.normpath(a.out)} and {os.path.normpath(a.rooms_out)}')


if __name__ == '__main__':
    main()
