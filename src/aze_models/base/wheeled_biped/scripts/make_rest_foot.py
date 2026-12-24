#!/usr/bin/env python3
"""Write meshes/rest_foot.stl: the rest foot under the chassis (metres, binary STL).

A round peg: straight sides, a flat sharp-edged top that meets the chassis and a ball-shaped
bottom that touches the ground. Made by turning a side profile around the vertical axis.
Origin at the centre of the bottom ball (the URDF puts its contact sphere there), z up.

    python3 make_rest_foot.py            # writes ../meshes/rest_foot.stl
"""
import math
import os
import struct

RADIUS = 0.0135      # peg radius = radius of the ball-shaped bottom
HEIGHT = 0.040       # total, chassis bottom to ground: foot_bottom - plate_h / 2 in the URDF
ARC_STEPS = 12
SEGMENTS = 40        # around the axis


def profile():
    """(r, z) from the bottom tip up to the top centre."""
    pts = []
    for i in range(ARC_STEPS + 1):                       # bottom ball: tip up to the equator
        a = -math.pi / 2 + (math.pi / 2) * i / ARC_STEPS
        pts.append((RADIUS * math.cos(a), RADIUS * math.sin(a)))
    top = HEIGHT - RADIUS
    pts.append((RADIUS, top))                            # straight side up to a sharp top edge
    pts.append((0.0, top))
    pts[0] = (0.0, pts[0][1])
    return pts


def main():
    prof = profile()
    ring = [2 * math.pi * k / SEGMENTS for k in range(SEGMENTS)]
    P = lambda r, z, a: (r * math.cos(a), r * math.sin(a), z)
    tris = []
    for (r0, z0), (r1, z1) in zip(prof, prof[1:]):
        for k in range(SEGMENTS):
            a0, a1 = ring[k], ring[(k + 1) % SEGMENTS]
            p00, p01, p10, p11 = P(r0, z0, a0), P(r0, z0, a1), P(r1, z1, a0), P(r1, z1, a1)
            if r0 > 0:
                tris.append((p00, p01, p11))
            if r1 > 0:
                tris.append((p00, p11, p10))

    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'meshes', 'rest_foot.stl')
    with open(out, 'wb') as f:
        f.write(b'aze rest foot'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for t in tris:
            u = [t[1][k] - t[0][k] for k in range(3)]
            v = [t[2][k] - t[0][k] for k in range(3)]
            n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
            ln = math.sqrt(sum(c * c for c in n)) or 1.0
            f.write(struct.pack('<3f', *(c / ln for c in n)))
            for p in t:
                f.write(struct.pack('<3f', *p))
            f.write(b'\0\0')
    print(f'wrote {os.path.normpath(out)} ({len(tris)} triangles)')


if __name__ == '__main__':
    main()
