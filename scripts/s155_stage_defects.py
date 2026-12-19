#!/usr/bin/env python3
"""s155-p.1 — defects (bnd/non-manifold) of a stage TSV mesh."""
import sys
from collections import Counter


def defects(path):
    tris = []
    for line in open(path):
        p = line.rstrip("\n").split("\t")
        if p[0] == "t":
            tris.append((int(p[3]), int(p[4]), int(p[5])))
    ec = Counter()
    for a, b, c in tris:
        for u, v in ((a, b), (b, c), (c, a)):
            ec[(min(u, v), max(u, v))] += 1
    bnd = sum(1 for v in ec.values() if v == 1)
    nm = sum(1 for v in ec.values() if v > 2)
    degenerate = sum(1 for a, b, c in tris if a == b or b == c or a == c)
    return len(tris), bnd, nm, degenerate


if __name__ == "__main__":
    for path in sys.argv[1:]:
        t, b, n, d = defects(path)
        print(f"{path}: tris={t} bnd={b} nm={n} degen={d} defects={b + n}")
