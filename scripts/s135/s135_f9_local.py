#!/usr/bin/env python3
"""s135-п.1: local topology of f9's emission around the dropped arc points."""
def load(path):
    vs, ts = [], []
    for l in open(path).read().splitlines():
        if l.startswith('v '):
            p = l.split(); vs.append((float(p[2]), float(p[3]), float(p[4])))
        elif l.startswith('t '):
            p = l.split(); ts.append((int(p[2]), int(p[3]), int(p[4])))
    return vs, ts

f9v, f9t = load('/tmp/s135/fm/mesh_brep1498_f9_Plane_a8.txt')
print(f"f9: {len(f9v)} verts, {len(f9t)} tris")

# merged arc coords (v540..v548)
arc = [
    (-0.008715, 0.0031835, -0.005366325),
    (-0.008658294, 0.0031835, -0.005345752),
    (-0.008601125, 0.0031835, -0.005326501),
    (-0.008543526, 0.0031835, -0.005308581),
    (-0.008485526, 0.0031835, -0.005292002),
    (-0.008427043, 0.0031835, -0.005276773),
    (-0.008367451, 0.0031835, -0.005262902),
    (-0.008306438, 0.0031835, -0.005250398),
]
idx = {i: f9v.index(c) for i, c in enumerate(arc) if c in f9v}
print("arc interior pts -> f9 emission vertex idx:", idx)

# usage: which triangles reference each
used = {}
for vi, c in idx.items():
    used[vi] = [t for t in f9t if idx[vi] in t]

# The arc lies on the HOLE ring. Build the hole-ring as the set of f9 boundary vertices
# (verts used by exactly 1 triangle)
from collections import defaultdict
cnt = defaultdict(int)
for t in f9t:
    for v in t:
        cnt[v] += 1
bnd = [v for v, c in cnt.items() if c == 1]
interior = [v for v, c in cnt.items() if c > 1]
print(f"f9 boundary verts: {len(bnd)}, interior: {len(interior)}, unused: {len(f9v)-len(cnt)}")

# is any arc point an INTERIOR (bridged/duplicated) vertex?
for vi, c in idx.items():
    status = "boundary" if idx[vi] in bnd else ("interior" if idx[vi] in interior else "UNUSED")
    print(f"  arc[{vi}] {c} -> {status}, triangles: {len(used.get(vi, []))}")

# count UNUSED f9 vertices overall (in vertex array but no triangle)
unused = [i for i in range(len(f9v)) if i not in cnt]
print(f"UNUSED f9 verts (no triangle): {len(unused)}")
for u in unused[:10]:
    print(f"   v{u} {f9v[u]}")
