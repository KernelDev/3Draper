#!/usr/bin/env python3
"""s147-п.1a: anatomy of EXACT-PRIORITY refusals per face.

Parses EXACTREFUSE dump lines (fid + 3D coords), groups by fid, and
characterizes the spatial arrangement: count, bbox span, mean/median
nearest-neighbour step, and the cluster structure (single tight cluster
= hinge collision; chain spread along the whole rim = ring cascade).
"""
import math
import re
import sys
from collections import defaultdict

LINE = re.compile(r"EXACTREFUSE fid=(\d+) v=\((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\)")


def load(path):
    faces = defaultdict(list)
    with open(path, errors="replace") as fh:
        for line in fh:
            m = LINE.search(line)
            if m:
                fid = int(m.group(1))
                p = (float(m.group(2)), float(m.group(3)), float(m.group(4)))
                faces[fid].append(p)
    return faces


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def nn_stats(pts):
    """nearest-neighbour distances among the refused points"""
    n = len(pts)
    if n < 2:
        return 0.0, 0.0, 0.0
    nn = []
    for i, p in enumerate(pts):
        dmin = min(dist(p, q) for j, q in enumerate(pts) if j != i)
        nn.append(dmin)
    nn.sort()
    return nn[0], nn[len(nn) // 2], nn[-1]


def span(pts):
    lo = [min(p[i] for p in pts) for i in range(3)]
    hi = [max(p[i] for p in pts) for i in range(3)]
    return math.sqrt(sum((h - l) ** 2 for h, l in zip(hi, lo)))


def analyse(path, label, top=12):
    faces = load(path)
    total = sum(len(v) for v in faces.values())
    print(f"=== {label}: {total} refusals on {len(faces)} faces ===")
    rows = []
    for fid, pts in faces.items():
        s = span(pts)
        nn_min, nn_med, nn_max = nn_stats(pts)
        rows.append((len(pts), fid, s, nn_med, nn_min, nn_max))
    rows.sort(reverse=True)
    print(f"{'fid':>6} {'n':>5} {'span':>10} {'nn_med':>10} {'nn_min':>10} {'nn_max':>10}")
    for n, fid, s, nn_med, nn_min, nn_max in rows[:top]:
        print(f"{fid:>6} {n:>5} {s:>10.4f} {nn_med:>10.4f} {nn_min:>10.4f} {nn_max:>10.4f}")
    # aggregate picture: how much of each face's refusal set is one cluster
    # (single-linkage with 2*merge_tol ~ 0.009 chain radius)
    print(f"{'fid':>6} {'n':>5} {'clusters@0.01':>13} {'largest':>8}")
    for n, fid, *_ in rows[:top]:
        pts = faces[fid]
        # single-linkage clustering, radius 0.01
        unassigned = set(range(len(pts)))
        clusters = []
        while unassigned:
            seed = unassigned.pop()
            comp = {seed}
            frontier = [seed]
            while frontier:
                i = frontier.pop()
                close = [j for j in list(unassigned) if dist(pts[i], pts[j]) <= 0.01]
                for j in close:
                    unassigned.discard(j)
                    comp.add(j)
                    frontier.append(j)
            clusters.append(len(comp))
        clusters.sort(reverse=True)
        print(f"{fid:>6} {n:>5} {len(clusters):>13} {clusters[0]:>8}")
    return faces


if __name__ == "__main__":
    analyse("/tmp/s147_trans50_refuse.err", "trans @0.50 (HINGE class)")
    print()
    analyse("/tmp/s147_drill_refuse.err", "drill default (RING class)")
