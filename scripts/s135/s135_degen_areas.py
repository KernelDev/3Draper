#!/usr/bin/env python3
"""s135-п.1: area distribution of triangles removed by the TJ-repair internal
degenerate filter (stage 04 -> 04a), across all BREPs in a stage dump dir.
Classifies: true-collinear (area < 1e-20) vs legit-small (>= 1e-20)."""
import sys, glob, math, os
from collections import defaultdict

d = sys.argv[1] if len(sys.argv) > 1 else "/tmp/s135/stages2"

def load(path):
    verts, tris = [], {}
    for l in open(path).read().splitlines():
        p = l.split('\t')
        if p[0] == 'v':
            verts.append(tuple(float(x) for x in p[2:5]))
        elif p[0] == 't':
            tris[(int(p[2]), (int(p[3]), int(p[4]), int(p[5])))] = None
    return verts, tris

breps = sorted(set(os.path.basename(f).split('_')[0] for f in glob.glob(f"{d}/brep*_04a_*.tsv")))
tot_removed = 0
tot_true_degen = 0
tot_legit_small = 0
for b in breps:
    f4 = sorted(glob.glob(f"{d}/{b}_04_after_removedup_*.tsv"))
    f4a = sorted(glob.glob(f"{d}/{b}_04a_after_tj_*.tsv"))
    if not f4 or not f4a:
        continue
    v4, t4 = load(f4[0])
    v4a, t4a = load(f4a[0])
    if len(v4a) != len(v4):
        pass  # verts appended/compacted; index into v4a for children
    verts = v4a  # final positions (may include TJ-inserted)
    k4 = set(t4.keys())
    k4a = set(t4a.keys())
    removed = [k for k in k4 if k not in k4a]
    if not removed:
        continue
    def area(t):
        a, b_, c = (verts[i] for i in t)
        e1 = [b_[i]-a[i] for i in range(3)]
        e2 = [c[i]-a[i] for i in range(3)]
        cx = e1[1]*e2[2]-e1[2]*e2[1]; cy = e1[2]*e2[0]-e1[0]*e2[2]; cz = e1[0]*e2[1]-e1[1]*e2[0]
        return 0.5*math.sqrt(cx*cx+cy*cy+cz*cz)
    areas = sorted(area(t) for _, t in removed)
    n = len(areas)
    true_degen = sum(1 for A in areas if A < 1e-20)
    legit = n - true_degen
    tot_removed += n; tot_true_degen += true_degen; tot_legit_small += legit
    if legit > 0 or n >= 50:
        print(f"{b}: removed {n}, true-collinear(<1e-20) {true_degen}, LEGIT-SMALL {legit}; "
              f"area p10/p50/p90/max = {areas[n//10]:.2e}/{areas[n//2]:.2e}/{areas[9*n//10]:.2e}/{areas[-1]:.2e}")
print(f"\nTOTAL removed {tot_removed}: true-collinear {tot_true_degen}, LEGIT-SMALL(>=1e-20) {tot_legit_small}")
