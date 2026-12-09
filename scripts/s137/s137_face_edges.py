#!/usr/bin/env python3
"""s137-п.1: unsown-рёбра конкретной грани — координаты концов."""
import sys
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
target = int(sys.argv[2])
ec = defaultdict(list)
for ti, (fid, a, b, c) in enumerate(tris):
    for u, v in ((a, b), (b, c), (c, a)):
        if u != v:
            ec[(min(u, v), max(u, v))].append((fid, ti))
n = 0
for e, owners in ec.items():
    if len(owners) == 1 and owners[0][0] == target:
        pu, pv = verts[e[0]], verts[e[1]]
        print(f"  ({pu[0]:+8.4f},{pu[1]:+8.4f},{pu[2]:+8.4f}) -- ({pv[0]:+8.4f},{pv[1]:+8.4f},{pv[2]:+8.4f})")
        n += 1
print(f"# face {target}: {n} unsown edges")
