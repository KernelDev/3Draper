#!/usr/bin/env python3
"""s135-п.1: same-face >170 deg overlap pairs in f9's emission (the
fix_inconsistent_winding Step-1 removal candidates)."""
import math, sys
from collections import defaultdict

def load(path):
    vs, ts = [], []
    for l in open(path).read().splitlines():
        if l.startswith('v '):
            p = l.split(); vs.append((float(p[2]), float(p[3]), float(p[4])))
        elif l.startswith('t '):
            p = l.split(); ts.append((int(p[2]), int(p[3]), int(p[4])))
    return vs, ts

path = sys.argv[1] if len(sys.argv) > 1 else '/tmp/s135/fm/mesh_brep1498_f9_Plane_a8.txt'
vs, ts = load(path)
print(f"{path}: {len(vs)} verts, {len(ts)} tris")

edge_to_tris = defaultdict(list)
for ti, (a, b, c) in enumerate(ts):
    for u, v in ((a, b), (b, c), (c, a)):
        edge_to_tris[(min(u, v), max(u, v))].append(ti)

def normal(t):
    a, b, c = (vs[i] for i in t)
    e1 = [b[i]-a[i] for i in range(3)]
    e2 = [c[i]-a[i] for i in range(3)]
    n = [e1[1]*e2[2]-e1[2]*e2[1], e1[2]*e2[0]-e1[0]*e2[2], e1[0]*e2[1]-e1[1]*e2[0]]
    return n

def area(t):
    n = normal(t)
    return 0.5*math.sqrt(n[0]**2+n[1]**2+n[2]**2)

pairs_180 = []
for e, tris in edge_to_tris.items():
    if len(tris) != 2:
        continue
    t0, t1 = ts[tris[0]], ts[tris[1]]
    n0, n1 = normal(t0), normal(t1)
    dot = sum(x*y for x, y in zip(n0, n1))
    l0 = math.sqrt(sum(x*x for x in n0)); l1 = math.sqrt(sum(x*x for x in n1))
    if l0 < 1e-30 or l1 < 1e-30:
        continue
    cosang = max(-1.0, min(1.0, dot/(l0*l1)))
    ang = math.degrees(math.acos(cosang))
    if ang > 170.0:
        a0, a1 = area(t0), area(t1)
        pairs_180.append((e, tris[0] if a0 < a1 else tris[1], ang, min(a0, a1), max(a0, a1)))

print(f"same-face >170deg pairs: {len(pairs_180)}")
small_idx = {t[1] for t in pairs_180}
print(f"distinct small triangles that fix_winding would remove: {len(small_idx)}")
areas = sorted(t[3] for t in pairs_180)
if areas:
    print(f"small-side areas p10/p50/p90: {areas[len(areas)//10]:.2e} {areas[len(areas)//2]:.2e} {areas[9*len(areas)//10]:.2e}")
