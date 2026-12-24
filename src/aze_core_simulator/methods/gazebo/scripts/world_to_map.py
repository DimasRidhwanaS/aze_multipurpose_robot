#!/usr/bin/env python3
"""Make a 2D occupancy map (map_server .yaml + .pgm) from a Gazebo world's static boxes.

The map is exact (no SLAM needed) and its frame is the world frame: map (0, 0) is world (0, 0),
so a robot spawned at x, y, yaw starts at that pose in the map.

    world_to_map.py worlds/flat.sdf --out maps/flat            ->  maps/flat.yaml, maps/flat.pgm

Only boxes that reach into the height band the 2D scan sees (--min-z .. --max-z) are drawn.
Run it again after editing a world.
"""
import argparse
import math
import os
import xml.etree.ElementTree as ET

FREE, OCCUPIED = 254, 0


def floats(text, n):
    v = [float(x) for x in (text or '').split()]
    return (v + [0.0] * n)[:n]


def boxes(sdf, min_z, max_z):
    """(cx, cy, yaw, sx, sy) of every box in a static model that reaches into min_z..max_z."""
    out = []
    for model in ET.parse(sdf).getroot().iter('model'):
        if (model.findtext('static') or '').strip() != 'true':
            continue
        mx, my, mz, _, _, myaw = floats(model.findtext('pose'), 6)
        for link in model.iter('link'):
            lx, ly, lz, _, _, lyaw = floats(link.findtext('pose'), 6)
            for col in link.iter('collision'):
                size = col.find('geometry/box/size')
                if size is None:
                    continue
                cx_, cy_, cz_, _, _, cyaw = floats(col.findtext('pose'), 6)
                sx, sy, sz = floats(size.text, 3)
                # link and collision offsets, rotated by the model yaw (worlds here use yaw only)
                ox, oy = lx + cx_, ly + cy_
                cx = mx + ox * math.cos(myaw) - oy * math.sin(myaw)
                cy = my + ox * math.sin(myaw) + oy * math.cos(myaw)
                cz = mz + lz + cz_
                if cz + sz / 2 < min_z or cz - sz / 2 > max_z:
                    continue
                out.append((cx, cy, myaw + lyaw + cyaw, sx, sy))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('world', help='Gazebo .sdf world')
    ap.add_argument('--out', required=True, help='output path without extension')
    ap.add_argument('--resolution', type=float, default=0.05, help='m per cell (default 0.05)')
    ap.add_argument('--margin', type=float, default=0.5, help='free border around everything, m')
    ap.add_argument('--min-z', type=float, default=0.05, help='lowest height the scan sees, m')
    ap.add_argument('--max-z', type=float, default=1.5, help='highest height the scan sees, m')
    a = ap.parse_args()

    bx = boxes(a.world, a.min_z, a.max_z)
    if not bx:
        raise SystemExit(f'no static boxes in {a.world}')
    corners = []
    for cx, cy, yaw, sx, sy in bx:
        for dx, dy in ((sx, sy), (sx, -sy), (-sx, sy), (-sx, -sy)):
            corners.append((cx + dx / 2 * math.cos(yaw) - dy / 2 * math.sin(yaw),
                            cy + dx / 2 * math.sin(yaw) + dy / 2 * math.cos(yaw)))
    x0 = min(c[0] for c in corners) - a.margin
    y0 = min(c[1] for c in corners) - a.margin
    w = math.ceil((max(c[0] for c in corners) + a.margin - x0) / a.resolution)
    h = math.ceil((max(c[1] for c in corners) + a.margin - y0) / a.resolution)

    grid = [[FREE] * w for _ in range(h)]
    for row in range(h):
        y = y0 + (row + 0.5) * a.resolution
        for col in range(w):
            x = x0 + (col + 0.5) * a.resolution
            for cx, cy, yaw, sx, sy in bx:
                dx, dy = x - cx, y - cy
                u = dx * math.cos(yaw) + dy * math.sin(yaw)
                v = -dx * math.sin(yaw) + dy * math.cos(yaw)
                if abs(u) <= sx / 2 and abs(v) <= sy / 2:
                    grid[row][col] = OCCUPIED
                    break

    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    name = os.path.basename(a.out)
    with open(a.out + '.pgm', 'wb') as f:          # pgm rows go top (max y) to bottom
        f.write(f'P5\n# made by world_to_map.py from {os.path.basename(a.world)}\n{w} {h}\n255\n'.encode())
        for row in reversed(grid):
            f.write(bytes(row))
    with open(a.out + '.yaml', 'w') as f:
        f.write(f'# made by world_to_map.py from {os.path.basename(a.world)}: map frame = world frame\n'
                f'image: {name}.pgm\nmode: trinary\nresolution: {a.resolution}\n'
                f'origin: [{x0:.3f}, {y0:.3f}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    print(f'{a.out}.yaml/.pgm: {w} x {h} cells at {a.resolution} m, {len(bx)} boxes, origin ({x0:.2f}, {y0:.2f})')


if __name__ == '__main__':
    main()
