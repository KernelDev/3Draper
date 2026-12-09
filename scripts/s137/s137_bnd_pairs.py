#!/usr/bin/env python3
"""s137-п.1: пары граней-владельцев несшитых рёбер (стадия 01, LOD 0.15).

Для каждого boundary-ребра грани A ищем ближайшее boundary-ребро другой
грани B (по длинно-точному совпадению концов в пределах 0.5 мм) —
получаем карту «дырных швов» (пары граней + счётчики + типичный зазор).
"""
import sys, os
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

verts, tris = load(sys.argv[1])
ec = defaultdict(list)
for ti, (fid, a, b, c) in enumerate(tris):
    for u, v in ((a, b), (b, c), (c, a)):
        if u != v:
            ec[(min(u, v), max(u, v))].append((fid, ti))

bnd = [(e, o[0][0]) for e, o in ec.items() if len(o) == 1]
print(f"boundary edges: {len(bnd)}")

def d(p, q):
    return ((p[0]-q[0])**2 + (p[1]-q[1])**2 + (p[2]-q[2])**2) ** 0.5

# грубая пространственная сетка для поиска пар рёбер разных граней
CELL = 1.0
grid = defaultdict(list)
for (u, v), fid in bnd:
    pu, pv = verts[u], verts[v]
    mid = ((pu[0]+pv[0])/2, (pu[1]+pv[1])/2, (pu[2]+pv[2])/2)
    key = (int(mid[0]//CELL), int(mid[1]//CELL), int(mid[2]//CELL))
    grid[key].append(((u, v), fid, pu, pv))

pairs = defaultdict(int)
pair_gap = defaultdict(list)
matched = 0
for (u, v), fid in bnd:
    pu, pv = verts[u], verts[v]
    mid = ((pu[0]+pv[0])/2, (pu[1]+pv[1])/2, (pu[2]+pv[2])/2)
    k0 = (int(mid[0]//CELL), int(mid[1]//CELL), int(mid[2]//CELL))
    best = None
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                for (e2, fid2, q1, q2) in grid.get((k0[0]+dx, k0[1]+dy, k0[2]+dz), []):
                    if fid2 == fid:
                        continue
                    g = max(min(d(pu, q1), d(pu, q2)), min(d(pv, q1), d(pv, q2)))
                    if best is None or g < best[0]:
                        best = (g, fid2)
    if best and best[0] < 0.5:
        key = tuple(sorted((fid, best[1])))
        pairs[key] += 1
        pair_gap[key].append(best[0])
        matched += 1

print(f"matched to opposite-face edge <0.5mm: {matched}")
for (fa, fb), n in sorted(pairs.items(), key=lambda kv: -kv[kv[0]][0] if False else -kv[1]):
    gaps = sorted(pair_gap[(fa, fb)])
    print(f"  f{fa} x f{fb}: {n:3d} edges, gap min/p50/max = {gaps[0]:.3e} / {gaps[len(gaps)//2]:.3e} / {gaps[-1]:.3e}")
