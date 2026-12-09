#!/usr/bin/env python3
"""s137-п.1: boundary-рёбра BREP#1088 по стадиям с face-атрибуцией.

TSV-стадии DRAPPER_DUMP_STAGE_TRIS: v\tid\tx\ty\tz / t\tid\tfid\ti\tj\tk.
Границы считаем по рёбрам, встречающимся < 2 раз; группируем по fid.
"""
import sys, os
from collections import defaultdict

def load(path):
    verts = {}
    tris = []  # (fid, a, b, c)
    with open(path) as fh:
        for line in fh:
            p = line.split("\t")
            if p[0] == "v":
                verts[int(p[1])] = (float(p[2]), float(p[3]), float(p[4]))
            elif p[0] == "t":
                tris.append((int(p[2]), int(p[3]), int(p[4]), int(p[5])))
    return verts, tris

def boundary_by_face(verts, tris):
    # ребро (min,max) -> [(fid, tri_idx)]
    ec = defaultdict(list)
    for ti, (fid, a, b, c) in enumerate(tris):
        for u, v in ((a, b), (b, c), (c, a)):
            if u == v:
                continue
            ec[(min(u, v), max(u, v))].append((fid, ti))
    bnd = defaultdict(int)     # fid -> n boundary edges
    pair = defaultdict(int)   # (fid1, fid2) -> n bnd edges shared by two fids (near-pairs skipped)
    n_bnd = 0
    for e, owners in ec.items():
        if len(owners) == 1:
            bnd[owners[0][0]] += 1
            n_bnd += 1
        elif len(owners) > 2:
            pass
    return bnd, n_bnd

stage_dir = sys.argv[1]
brep = "1088"
files = sorted(f for f in os.listdir(stage_dir) if f.startswith(f"brep{brep}_"))
# первый проход = меньший n для каждой стадии
first = {}
for f in files:
    stem = f.rsplit("_n", 1)[0]
    n = int(f.rsplit("_n", 1)[1].split(".")[0])
    if stem not in first or n < first[stem][0]:
        first[stem] = (n, f)
for stem in sorted(first, key=lambda s: first[s][0]):
    n, f = first[stem]
    verts, tris = load(os.path.join(stage_dir, f))
    bnd, n_bnd = boundary_by_face(verts, tris)
    top = ", ".join(f"f{k}:{v}" for k, v in sorted(bnd.items(), key=lambda kv: -kv[1])[:8])
    print(f"{stem:28s} v={len(verts):5d} t={len(tris):5d} bnd={n_bnd:5d} | {top}")
