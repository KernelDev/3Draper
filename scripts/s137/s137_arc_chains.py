#!/usr/bin/env python3
"""s137-п.1: вершины грани на плоскости y=6 — сравнение цепочек f1 и f9."""
import sys, math
from collections import defaultdict

def load(path):
    verts = {}
    tris = []
    with open(path) as fh:
        for line in fh:
            p = line.split("\t")
            if p[0] == "v":
                verts[int(p[1])] = (float(p[2]), float(p[3]), float(p[4]))
            elif p[0] == "t":
                tris.append((int(p[2]), int(p[3]), int(p[4]), int(p[5])))
    return verts, tris

def face_verts(verts, tris, fid):
    vs = set()
    for f, a, b, c in tris:
        if f == fid:
            vs.update((a, b, c))
    return vs

def arc_params(p):
    """круг в плоскости y=6 с центром (0,6,0): вернуть (r, theta)."""
    r = math.hypot(p[0], p[2])
    th = math.atan2(p[2], p[0])
    return r, th

path = sys.argv[1]
verts, tris = load(path)
for fid in (1, 9, 10):
    vs = face_verts(verts, tris, fid)
    on6 = [verts[i] for i in vs if abs(verts[i][1] - 6.0) < 1e-6 and math.hypot(verts[i][0], verts[i][2]) < 6.0]
    on6.sort(key=lambda p: math.atan2(p[2], p[0]))
    # радиусы
    rs = [math.hypot(p[0], p[2]) for p in on6]
    rmin, rmax = (min(rs), max(rs)) if rs else (0, 0)
    # хорды между соседними по углу
    chords = []
    for i in range(len(on6) - 1):
        a, b = on6[i], on6[i + 1]
        dth = abs(math.atan2(b[2], b[0]) - math.atan2(a[2], a[0]))
        if dth < 1.0:  # соседние по дуге, не через шов
            chords.append(math.dist(a, b))
    print(f"f{fid}: verts_on_y6_r<6 = {len(on6)}, r in [{rmin:.4f}, {rmax:.4f}], chords n={len(chords)}, "
          f"min/p50/max = {min(chords):.3f}/{sorted(chords)[len(chords)//2]:.3f}/{max(chords):.3f}" if chords else f"f{fid}: no chords")
