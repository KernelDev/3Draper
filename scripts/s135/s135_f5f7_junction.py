#!/usr/bin/env python3
"""s135-п.1: compare f5(Plane) x f7(Cylinder) emitted face meshes at their junction.

Questions:
  A. Does each face mesh CONTAIN the cached arc chain (shared EDGE_CURVE step_ids)?
  B. Are the two faces' vertex sets near-identical along the junction (offset 3e-4)?
  C. Which vertices are unmatched on each side?
"""
import itertools, math

def load(path):
    vs, ts = [], []
    for l in open(path).read().splitlines():
        if l.startswith('v '):
            p = l.split(); vs.append((float(p[2]), float(p[3]), float(p[4])))
        elif l.startswith('t '):
            p = l.split(); ts.append((int(p[1]), int(p[2]), int(p[3])))
    return vs, ts

f5, _ = load('/tmp/s135/fm/mesh_brep1498_f5_Plane_a4.txt')
f7, _ = load('/tmp/s135/fm/mesh_brep1498_f7_Cylinder_a6.txt')

def d(a, b):
    return math.dist(a, b)

# nearest cross distances: for every f7 vertex, min dist to f5 verts
mism = []
for j, w in enumerate(f7):
    best = min(range(len(f5)), key=lambda i: d(f5[i], w))
    mism.append((d(f5[best], w), j, best, w))
mism.sort(reverse=True)
far = [m for m in mism if m[0] > 1e-6]
near = [m for m in mism if m[0] <= 1e-6]
print(f"f7 verts={len(f7)} f5 verts={len(f5)}")
print(f"exact (<1e-6): {len(near)}  far: {len(far)}")
print("worst 8 mismatches (dist, f7idx, f5idx, f7 vertex):")
for m in far[:8]:
    print(f"  {m[0]:.3e}  f7[{m[1]}] vs f5[{m[2]}]  {m[3]}")
ds = sorted(m[0] for m in mism)
if ds:
    print(f"cross-dist p10/p50/p90/max: {ds[len(ds)//10]:.2e} {ds[len(ds)//2]:.2e} {ds[9*len(ds)//10]:.2e} {ds[-1]:.2e}")

# f7 boundary structure: distances between consecutive f7 verts sorted along the mesh?
# simpler: cluster f7 verts; the arcs have uniform spacing
# print f7 vertex count distribution along z (axis?) to see chains
zs = sorted(set(round(v[1], 6) for v in f7))
print("f7 distinct y-levels:", zs[:8], "..." if len(zs) > 8 else "")
# spacing along each level
by_y = {}
for v in f7:
    by_y.setdefault(round(v[1], 6), []).append(v)
for y, vs in sorted(by_y.items()):
    xs = sorted(vs)
    spac = [d(xs[i], xs[i+1]) for i in range(len(xs)-1)]
    if spac:
        print(f"  y={y}: n={len(xs)} spacing min/p50/max = {min(spac):.2e}/{sorted(spac)[len(spac)//2]:.2e}/{max(spac):.2e}")
