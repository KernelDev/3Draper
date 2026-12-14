#!/usr/bin/env python3
"""s147-п.1a: trans f16 hinge anatomy — refused points, partners, chain steps, angles."""
import math
import re
from collections import Counter

TRACE = re.compile(r"MERGETRACE fid=16 v=\((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\) (NEW|EXACT→\d+|TOL→\d+)")
REF = re.compile(r"EXACTREFUSE fid=16 v=\((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\)")


def dist(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2) ** 0.5


pts = []
seen = set()
with open("/tmp/s147_trans_f16.trace", errors="replace") as fh:
    for line in fh:
        m = TRACE.search(line)
        if m:
            p = (float(m.group(1)), float(m.group(2)), float(m.group(3)))
            st = m.group(4).split("→")[0]
            key = (p, st)
            if key in seen:  # re-merge duplicates
                continue
            seen.add(key)
            pts.append((p, st))

refs = set()
with open("/tmp/s147_trans50_refuse.err", errors="replace") as fh:
    for line in fh:
        m = REF.search(line)
        if m:
            refs.add((round(float(m.group(1)), 5), round(float(m.group(2)), 5), round(float(m.group(3)), 5)))

ref_trace = [p for (p, st) in pts if (round(p[0], 5), round(p[1], 5), round(p[2], 5)) in refs]
print(f"unique trace pts={len(pts)} status={Counter(st for (p,st) in pts)} refused_matched={len(ref_trace)}")

exact_pts = [p for (p, st) in pts if st == "EXACT"]
tol_pts = [p for (p, st) in pts if st == "TOL"]
new_pts = [p for (p, st) in pts if st == "NEW"]

for p in ref_trace:
    print(f"\n=== refused v=({p[0]:+.9f},{p[1]:+.9f},{p[2]:+.9f}) ===")
    # nearest exact (partner vj claiming E)
    q = min(exact_pts, key=lambda q: dist(p, q))
    d = dist(p, q)
    print(f"  partner vj=({q[0]:+.9f},{q[1]:+.9f},{q[2]:+.9f}) d={d:.6f}")
    # nearest OTHER exact points = vj's chain neighbours
    near_ex = sorted(((dist(q, r), r) for r in exact_pts if r != q))[:4]
    print("  vj chain neighbours (nearest EXACT):")
    for dd, r in near_ex:
        print(f"    d={dd:.6f}  ({r[0]:+.6f},{r[1]:+.6f},{r[2]:+.6f})")
    # nearest other refused / new = vi's chain neighbours?
    near_new = sorted(((dist(p, r), r) for r in new_pts if r != p))[:4]
    print("  vi chain neighbours (nearest NEW/other):")
    for dd, r in near_new:
        print(f"    d={dd:.6f}  ({r[0]:+.6f},{r[1]:+.6f},{r[2]:+.6f})")
    # the offset direction vi→vj
    o = (q[0] - p[0], q[1] - p[1], q[2] - p[2])
    print(f"  offset vector o=({o[0]:+.6f},{o[1]:+.6f},{o[2]:+.6f}) |o|={d:.6f}")
