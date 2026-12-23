#!/usr/bin/env python3
"""Generate the box-built test worlds (office, warehouse) into worlds/*.sdf.

    scripts/make_worlds.py                    # writes worlds/office.sdf, worlds/warehouse.sdf
    scripts/world_to_map.py worlds/office.sdf --out maps/office    # then make each map

Each world is a list of static boxes: (name, x, y, size_x, size_y, height, colour).
Physics, plugins, light and floor come from worlds/flat.sdf. (0, 0) is always free floor:
the robot spawns there facing +x.
"""
import os

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WALL = (0.75, 0.75, 0.72)
WOOD = (0.55, 0.40, 0.25)
GREY = (0.45, 0.47, 0.50)
BLUE = (0.30, 0.45, 0.65)
ORANGE = (0.85, 0.50, 0.15)
T = 0.1   # wall thickness


def hwall(name, x0, x1, y, h=1.0, gaps=()):
    """Wall along x from x0 to x1 at y, with door gaps (centre, width)."""
    cuts = sorted((c - w / 2, c + w / 2) for c, w in gaps)
    out, start, i = [], x0, 0
    for a, b in cuts + [(x1, x1)]:
        if a - start > 0.01:
            out.append((f'{name}_{i}', (start + a) / 2, y, a - start, T, h, WALL)); i += 1
        start = b
    return out


def vwall(name, y0, y1, x, h=1.0, gaps=()):
    """Wall along y from y0 to y1 at x: hwall with the axes swapped."""
    return [(n, x_, y_, sy, sx, hh, c) for n, y_, x_, sx, sy, hh, c in hwall(name, y0, y1, x, h, gaps)]


def office():
    b = []
    b += hwall('outer_n', -8.05, 8.05, 6.0) + hwall('outer_s', -8.05, 8.05, -6.0)
    b += vwall('outer_e', -6.0, 6.0, 8.0) + vwall('outer_w', -6.0, 6.0, -8.0)
    doors = [(-5.35, 0.9), (0.0, 0.9), (5.35, 0.9)]
    b += hwall('corridor_n', -8.0, 8.0, 1.0, gaps=doors) + hwall('corridor_s', -8.0, 8.0, -1.0, gaps=doors)
    for x in (-2.7, 2.7):
        b += vwall(f'room_n_{x:+.0f}', 1.0, 6.0, x) + vwall(f'room_s_{x:+.0f}', -6.0, -1.0, x)
    b += [  # furniture
        ('desk_nw', -6.5, 4.8, 1.4, 0.7, 0.75, WOOD), ('desk_nw2', -4.0, 4.8, 1.4, 0.7, 0.75, WOOD),
        ('table_n', 0.0, 3.8, 2.0, 1.0, 0.75, WOOD),
        ('cabinet_ne', 7.5, 3.5, 0.5, 2.0, 1.4, GREY), ('desk_ne', 4.5, 5.2, 1.6, 0.7, 0.75, WOOD),
        ('desk_sw', -6.8, -3.5, 0.7, 1.6, 0.75, WOOD), ('cabinet_sw', -4.0, -5.6, 1.8, 0.5, 1.4, GREY),
        ('sofa_s', 0.0, -5.4, 2.2, 0.8, 0.6, BLUE),
        ('desk_se', 5.0, -3.0, 1.6, 0.8, 0.75, WOOD), ('box_se', 7.2, -5.2, 0.6, 0.6, 0.5, ORANGE),
        ('plant_corridor', 6.5, 0.6, 0.4, 0.4, 1.0, (0.25, 0.55, 0.25)),
    ]
    return 'office', 'office: 16 x 12 m, a 2 m corridor (y -1..1) with three rooms on each side,\n  0.9 m doorways, desks and cabinets. Tests planning through doors and between rooms.', b


def warehouse():
    b = []
    b += hwall('outer_n', -7.05, 7.05, 5.0) + hwall('outer_s', -7.05, 7.05, -5.0)
    b += vwall('outer_e', -5.0, 5.0, 7.0) + vwall('outer_w', -5.0, 5.0, -7.0)
    # shelf rows from x 1.0 to 6.0, 0.6 deep, 1.8 tall; aisles 1.0 m, one narrow 0.7 m (y -2.1..-1.4)
    for i, y in enumerate((3.7, 2.1, 0.5, -1.1, -2.4, -4.0)):
        b.append((f'shelf_{i}', 3.5, y, 5.0, 0.6, 1.8, ORANGE if i % 2 else BLUE))
    b += [  # loading area
        ('pillar_n', -3.0, 2.5, 0.3, 0.3, 2.0, GREY), ('pillar_s', -3.0, -2.5, 0.3, 0.3, 2.0, GREY),
        ('pallet_stack_1', -5.0, 3.5, 1.2, 1.0, 0.8, WOOD), ('pallet_stack_2', -5.5, -2.0, 1.0, 1.2, 0.8, WOOD),
        ('pallet_stack_3', -2.0, -4.0, 1.2, 1.0, 0.8, WOOD), ('crate', -4.5, 0.5, 0.6, 0.6, 0.6, ORANGE),
    ]
    return 'warehouse', 'warehouse: 14 x 10 m, a loading area (pillars, pallet stacks) and six 1.8 m shelf\n  rows with 1.0 m aisles and one narrow 0.7 m aisle (y -2.1..-1.4). Tests tight aisles\n  and long, repetitive corridors for AMCL.', b


def model(name, x, y, sx, sy, h, c):
    col = f'{c[0]} {c[1]} {c[2]} 1'
    return f'''    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {h / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{sx:.3f} {sy:.3f} {h:.3f}</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>{sx:.3f} {sy:.3f} {h:.3f}</size></box></geometry>
          <material><ambient>{col}</ambient><diffuse>{col}</diffuse></material>
        </visual>
      </link>
    </model>
'''


def main():
    flat = open(os.path.join(HERE, 'worlds', 'flat.sdf')).read()
    body = flat[flat.index('    <physics'):flat.index('    <model name="wall_north">')]
    for make in (office, warehouse):
        name, about, boxes = make()
        sdf = (f'<?xml version="1.0"?>\n<!--\n  {about}\n  Made by scripts/make_worlds.py (edit it there, not here).\n'
               f'  Map: maps/{name}.yaml, made by scripts/world_to_map.py (no double dash allowed in XML comments)\n-->\n'
               f'<sdf version="1.9">\n  <world name="{name}">\n' + body + ''.join(model(*bx) for bx in boxes)
               + '  </world>\n</sdf>\n')
        path = os.path.join(HERE, 'worlds', f'{name}.sdf')
        open(path, 'w').write(sdf)
        print(f'{path}: {len(boxes)} boxes')


if __name__ == '__main__':
    main()
