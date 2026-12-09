#!/usr/bin/env python3
"""s135-п.1: for each boundary vertex owned by face F, find which OTHER faces
have vertices nearby (in the MERGED mesh). Identifies the failing neighbor."""
import math, sys
from collections import defaultdict

d = "/tmp/s135/btr"
obj = open(f"{d}/brep0_BREP#1498.obj").read().splitlines()
fmap = open(f"{d}/brep0_BREP#1498.fmap").read().splitlines()
facemap = open(f"{d}/brep0_BREP#1498.facemap").read().splitlines()

verts = [tuple(map(float, l.split()[1:4])) for l in obj if l.startswith("v ")]
tris = [tuple(int(x)-1 for x in l.split()[1:4]) for l in obj if l.startswith("f ")]
t2f = {}
for l in fmap:
    if l.startswith("t "):
        _, ti, fid = l.split(); t2f[int(ti)] = int(fid)
ftype = {}
for l in facemap:
    if l.startswith("f "):
        p = l.split(); ftype[int(p[1])] = p[2]

edge_owner = defaultdict(list)
for ti, (a, b, c) in enumerate(tris):
    fid = t2f[ti]
    for u, v in ((a, b), (b, c), (c, a)):
        k = (u, v) if u < v else (v, u)
        edge_owner[k].append(fid)

bnd = {k: v[0] for k, v in edge_owner.items() if len(v) == 1}
vface = {}
for (a, b), f in bnd.items():
    vface.setdefault(a, set()).add(f)
    vface.setdefault(b, set()).add(f)

# vertex -> all faces using it (from triangles)
vfaces_all = defaultdict(set)
for ti, (a, b, c) in enumerate(tris):
    for v in (a, b, c):
        vfaces_all[v].add(t2f[ti])

T = float(sys.argv[1]) if len(sys.argv) > 1 else 1e-3
targets = [int(x) for x in (sys.argv[2].split(",") if len(sys.argv) > 2 else ["7", "5", "11", "32", "6", "9"])]

# spatial grid for speed
cell = T
grid = defaultdict(list)
for i, v in enumerate(verts):
    grid[(int(v[0]/cell), int(v[1]/cell), int(v[2]/cell))].append(i)

for F in targets:
    bverts = [v for v, fs in vface.items() if F in fs]
    print(f"\n=== f{F} ({ftype.get(F,'?')}): {len(bverts)} boundary verts ===")
    neighbor_faces = defaultdict(int)
    exact_faces = defaultdict(int)
    for v in bverts:
        p = verts[v]
        cx, cy, cz = int(p[0]/cell), int(p[1]/cell), int(p[2]/cell)
        for gx in (cx-1, cx, cx+1):
            for gy in (cy-1, cy, cy+1):
                for gz in (cz-1, cz, cz+1):
                    for w in grid[(gx, gy, gz)]:
                        if w == v:
                            continue
                        dist = math.dist(p, verts[w])
                        if dist < T:
                            for nf in vfaces_all[w]:
                                if nf != F:
                                    if dist < 1e-9:
                                        exact_faces[nf] += 1
                                    else:
                                        neighbor_faces[nf] += 1
    near = sorted(neighbor_faces.items(), key=lambda x: -x[1])
    fmt = lambda items: [("f%d(%s)" % (k, ftype.get(k, "?")), n) for k, n in items]
    print("  near(<%.0e, not exact) neighbors: %s" % (T, fmt(near[:6])))
    print("  exact neighbors: %s" % fmt(sorted(exact_faces.items(), key=lambda x: -x[1])[:6]))
