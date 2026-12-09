#!/usr/bin/env python3
"""s135-п.1 probe: structure of brick_thin_round boundary edges (merged mesh).

From DRAPPER_DUMP_FINAL_OBJS dumps (.obj + .fmap + .facemap):
  1. boundary edges (used by exactly 1 triangle), owner face, length
  2. chains/cycles census
  3. near-neighbor structure: for each boundary vertex, other faces' vertices
     within 5e-4 (cross-face only) -> mismatch distance histogram
  4. for the dominant cycle: per-edge owner sequence + segment lengths
"""
import sys
from collections import defaultdict

d = sys.argv[1] if len(sys.argv) > 1 else "/tmp/s135/btr"
obj = open(f"{d}/brep0_BREP#1498.obj").read().splitlines()
fmap = open(f"{d}/brep0_BREP#1498.fmap").read().splitlines()
facemap = open(f"{d}/brep0_BREP#1498.facemap").read().splitlines()

verts = []
for l in obj:
    if l.startswith("v "):
        _, x, y, z = l.split()
        verts.append((float(x), float(y), float(z)))
tris = []
t2f = {}
for l in fmap:
    if l.startswith("t "):
        _, ti, fid = l.split()
        t2f[int(ti)] = int(fid)
for l in obj:
    if l.startswith("f "):
        _, a, b, c = l.split()
        tris.append((int(a) - 1, int(b) - 1, int(c) - 1))

ftype = {}
fstep = {}
for l in facemap:
    if l.startswith("f "):
        parts = l.split()
        ftype[int(parts[1])] = parts[2]
        fstep[int(parts[1])] = int(parts[3])

edge_owner = defaultdict(list)  # (a,b) sorted -> [(fid, ti)]
for ti, (a, b, c) in enumerate(tris):
    fid = t2f.get(ti, -1)
    for u, v in ((a, b), (b, c), (c, a)):
        k = (u, v) if u < v else (v, u)
        edge_owner[k].append((fid, ti))

bnd = {k: v[0][0] for k, v in edge_owner.items() if len(v) == 1}
print(f"verts={len(verts)} tris={len(tris)} edges={len(edge_owner)} bnd_edges={len(bnd)}")

def dist(a, b):
    return ((verts[a][0]-verts[b][0])**2 + (verts[a][1]-verts[b][1])**2 + (verts[a][2]-verts[b][2])**2) ** 0.5

# owner face ranking
rank = defaultdict(int)
for (a, b), f in bnd.items():
    rank[f] += 1
print("\nboundary edges by owner face:")
for f, n in sorted(rank.items(), key=lambda x: -x[1]):
    print(f"  f{f} {ftype.get(f,'?')} step#{fstep.get(f,'?')}: {n}")

# chains
adj = defaultdict(list)
for (a, b), f in bnd.items():
    adj[a].append((b, f))
    adj[b].append((a, f))
seen = set()
chains = []
for s in adj:
    if s in seen or len(adj[s]) != 2:
        continue
    chain = [s]
    prev, cur = None, s
    while True:
        seen.add(cur)
        nxt = [(n, f) for n, f in adj[cur] if n != prev]
        if not nxt:
            break
        n, f = nxt[0]
        if n in seen:
            chain.append(n)
            break
        chain.append(n)
        prev, cur = cur, n
    if len(chain) > 3:
        chains.append(chain)
chains.sort(key=len, reverse=True)
print(f"\nchains>3: {len(chains)}, top sizes: {[len(c) for c in chains[:6]]}")

# dominant cycle: owner sequence compressed
if chains:
    c = chains[0]
    seq = []
    for i in range(len(c) - 1):
        k = (c[i], c[i+1]) if c[i] < c[i+1] else (c[i+1], c[i])
        seq.append(bnd.get(k, -1))
    comp = []
    for f in seq:
        if not comp or comp[-1][0] != f:
            comp.append([f, 1])
        else:
            comp[-1][1] += 1
    print(f"\ndominant chain: {len(c)} verts, owner run-length: {comp[:24]}")
    lens = sorted(dist(c[i], c[i+1]) for i in range(len(c)-1))
    print(f"seg len p10/p50/p90/max: {lens[len(lens)//10]:.2e} {lens[len(lens)//2]:.2e} {lens[9*len(lens)//10]:.2e} {lens[-1]:.2e}")

# cross-face near-neighbor histogram for boundary vertices
bnd_verts = set()
for (a, b) in bnd:
    bnd_verts.add(a); bnd_verts.add(b)
by_face = defaultdict(list)
for v in range(len(verts)):
    by_face[t2f.get(-1, -1)].append(v)
# face of a boundary vertex = the owner face of its boundary edges (may differ)
vface = {}
for (a, b), f in bnd.items():
    vface.setdefault(a, f); vface.setdefault(b, f)

import math
T = 5e-4
mism = []
pair_count = defaultdict(int)
for v in bnd_verts:
    fv = vface[v]
    px, py, pz = verts[v]
    for w in bnd_verts:
        if w <= v:
            continue
        fw = vface.get(w)
        if fw is None or fw == fv:
            continue
        d2 = (verts[w][0]-px)**2 + (verts[w][1]-py)**2 + (verts[w][2]-pz)**2
        if d2 < T*T:
            mism.append((math.sqrt(d2), fv, fw, v, w))
mism.sort()
print(f"\ncross-face near pairs (<{T:.0e}) among boundary verts: {len(mism)}")
if mism:
    ds = [m[0] for m in mism]
    print(f"  dist p10/p50/p90: {ds[len(ds)//10]:.2e} {ds[len(ds)//2]:.2e} {ds[9*len(ds)//10]:.2e}")
    fspairs = defaultdict(int)
    for _, fa, fb, _, _ in mism:
        fspairs[(fa, fb) if fa < fb else (fb, fa)] += 1
    for (fa, fb), n in sorted(fspairs.items(), key=lambda x: -x[1])[:10]:
        print(f"  f{fa}({ftype.get(fa,'?')}) x f{fb}({ftype.get(fb,'?')}): {n}")
