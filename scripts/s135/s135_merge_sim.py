#!/usr/bin/env python3
"""s135-п.1: simulate the assembly merge from per-face emission dumps.
Stages: (0) raw emission totals; (1) bit-exact dedup merge; (2) tolerance
weld 2.26e-5; (3) degenerate filter. Compare per-face tri counts to the
actual merged census to find where f9 loses 221 triangles."""
import glob, math
from collections import defaultdict

def load(path):
    vs, ts = [], []
    for l in open(path).read().splitlines():
        if l.startswith('v '):
            p = l.split(); vs.append((float(p[2]), float(p[3]), float(p[4])))
        elif l.startswith('t '):
            p = l.split(); ts.append((int(p[2]), int(p[3]), int(p[4])))
    return vs, ts

# first attempt only: group by label, take the LOWEST attempt number
by_label = {}
for f in glob.glob('/tmp/s135/fm/mesh_brep1498_*_a*.txt'):
    lab = f.split("/")[-1].replace("mesh_brep1498_", "").rsplit("_a", 1)[0]
    att = int(f.rsplit('_a', 1)[1].split('.')[0])
    if lab not in by_label or att < by_label[lab][0]:
        by_label[lab] = (att, f)

# actual merged census
d = "/tmp/s135/btr"
fmap = open(f"{d}/brep0_BREP#1498.fmap").read().splitlines()
t2f = {}
for l in fmap:
    if l.startswith("t "):
        _, ti, fid = l.split(); t2f[int(ti)] = int(fid)
actual = defaultdict(int)
for fid in t2f.values():
    actual[fid] += 1

# Stage 0+1: bit-exact merge
merged_v = []
vindex = {}   # exact tuple -> index
face_tris = defaultdict(list)  # fid -> [(a,b,c) merged indices]
tot0 = 0
for lab, (_, f) in sorted(by_label.items()):
    fid = int(lab.split('_')[0][1:])
    vs, ts = load(f)
    tot0 += len(ts)
    remap = []
    for v in vs:
        if v in vindex:
            remap.append(vindex[v])
        else:
            i = len(merged_v)
            vindex[v] = i
            merged_v.append(v)
            remap.append(i)
    for (a, b, c) in ts:
        face_tris[fid].append((remap[a], remap[b], remap[c]))

n1 = sum(len(t) for t in face_tris.values())
print(f"stage0 raw emission tris: {tot0}")
print(f"stage1 bit-exact merged verts: {len(merged_v)}, tris: {n1}")
diffs = [(fid, len(t), actual.get(fid, 0)) for fid, t in face_tris.items() if len(t) != actual.get(fid, 0)]
print(f"per-face mismatch vs actual census: {len(diffs)}")
for fid, n, a in sorted(diffs, key=lambda x: x[1]-x[2])[:8]:
    print(f"  f{fid}: sim {n} vs actual {a} (delta {n-a})")
