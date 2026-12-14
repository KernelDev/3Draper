#!/usr/bin/env python3
"""s147-п.1a: chain structure of drill f44 — what do the refused points' partners look like?"""
import re
from collections import Counter, defaultdict

TRACE = re.compile(r"MERGETRACE fid=44 v=\((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\) (NEW|EXACT→\d+|TOL→\d+)")
REF = re.compile(r"EXACTREFUSE fid=44 v=\((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\)")


def dist(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2) ** 0.5


pts = []
with open("/tmp/s147_drill_f44.trace", errors="replace") as fh:
    for line in fh:
        m = TRACE.search(line)
        if m:
            pts.append(((float(m.group(1)), float(m.group(2)), float(m.group(3))), m.group(4).split("→")[0]))

refs = set()
with open("/tmp/s147_drill_refuse.err", errors="replace") as fh:
    for line in fh:
        m = REF.search(line)
        if m:
            refs.add((round(float(m.group(1)), 5), round(float(m.group(2)), 5), round(float(m.group(3)), 5)))

ref_trace = [p for (p, st) in pts if (round(p[0], 5), round(p[1], 5), round(p[2], 5)) in refs]
exact_pts = [p for (p, st) in pts if st == "EXACT"]

# partner of each refused point: the nearest exact-welded point (should be vj, bit-exact at E)
print("=== refused → partner (nearest EXACT point) geometry ===")
print(f"{'refused (z, r, angle)':>34} {'d_partner':>10} {'partner z':>10} {'partner r':>10} {'dAngle':>8}")
import math
partners = []
for p in ref_trace[:8] + ref_trace[-4:]:
    q = min(exact_pts, key=lambda q: dist(p, q))
    d = dist(p, q)
    pr = math.hypot(q[0], q[1]); qr = math.hypot(p[0], p[1])
    pa = math.atan2(p[1], p[0]); qa = math.atan2(q[1], q[0])
    print(f"({p[2]:+.4f}, {math.hypot(p[0],p[1]):.4f}, {math.degrees(pa):+7.2f}°) {d:>10.5f} {q[2]:>+10.4f} {pr:>10.4f} {math.degrees(qa-pa):>+8.2f}")

# partner chain: for one refused point, list ALL exact points within 2*tol-ish (0.05) sorted by distance
p0 = ref_trace[0]
near = sorted(((dist(p0, q), q) for q in exact_pts))[:6]
print("\nnear exact points to first refused point:")
for d, q in near:
    print(f"  d={d:.5f}  q=({q[0]:+.6f},{q[1]:+.6f},{q[2]:+.6f})")

# what about the refused point's own chain neighbours (they are other refused pts, 0.064 apart)?
print("\nown-chain step distribution among refused ring (nearest other refused):")
steps = []
for p in ref_trace:
    others = [q for q in ref_trace if q != p]
    steps.append(min(dist(p, q) for q in others))
print("  min:", min(steps), "max:", max(steps))

# structure of the whole face: z histogram of all 840 points
print("\nz-levels of all f44 points (top 12):", Counter(round(p[2], 3) for (p, st) in pts).most_common(12))
print("statuses per z-level (top 8):")
zstat = defaultdict(Counter)
for (p, st) in pts:
    key = (round(p[2], 3), st)
    zstat[round(p[2], 3)][st] += 1
for z in sorted(zstat, key=lambda z: -sum(zstat[z].values()))[:8]:
    print(f"  z={z}: {dict(zstat[z])}")
