#!/usr/bin/env python3
"""s147-п.1a: deep anatomy of drill f44 — refused points vs face chains.

Cross-references the MERGETRACE (12-dec full vertex list with lookup
status) against the EXACTREFUSE dump (5-dec refused positions), then for
each refused point measures the distance to: (a) other refused points,
(b) bit-exact welded points (EXACT status), (c) tolerance welded points
(TOL status), (d) genuinely new points (NEW not in refusal set).
"""
import re
import sys
from collections import Counter

TRACE = re.compile(r"MERGETRACE fid=44 v=\((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\) (NEW|EXACT→\d+|TOL→\d+)")
REF = re.compile(r"EXACTREFUSE fid=44 v=\((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\)")


def dist(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2) ** 0.5


pts = []          # (x,y,z, status)
with open("/tmp/s147_drill_f44.trace", errors="replace") as fh:
    for line in fh:
        m = TRACE.search(line)
        if m:
            p = (float(m.group(1)), float(m.group(2)), float(m.group(3)))
            pts.append((p, m.group(4).split("→")[0]))

refs = []
with open("/tmp/s147_drill_refuse.err", errors="replace") as fh:
    for line in fh:
        m = REF.search(line)
        if m:
            refs.append((float(m.group(1)), float(m.group(2)), float(m.group(3))))

print(f"trace pts={len(pts)} refused={len(refs)}")

# match refused (5-dec) to trace points (12-dec) by rounding
def r5(p):
    return (round(p[0], 5), round(p[1], 5), round(p[2], 5))

ref_set = {r5(p) for p in refs}
refused_trace = [p for (p, st) in pts if r5(p) in ref_set]
print(f"refused matched in trace: {len(refused_trace)}")
st_counter = Counter(st for (p, st) in pts)
print("status counts:", dict(st_counter))

# per refused point: nearest other refused, nearest exact-welded, nearest tol-welded, nearest new
exact_pts = [p for (p, st) in pts if st == "EXACT"]
tol_pts = [p for (p, st) in pts if st == "TOL"]
new_pts = [p for (p, st) in pts if st == "NEW" and r5(p) not in ref_set]


def nn(p, arr):
    if not arr:
        return float("inf")
    return min(dist(p, q) for q in arr)


rows = []
for p in refused_trace:
    others_ref = [q for q in refused_trace if q != p]
    rows.append((
        p,
        nn(p, others_ref),
        nn(p, exact_pts),
        nn(p, tol_pts),
        nn(p, new_pts),
    ))

# distribution of distance-to-nearest-exact-welded (the partner claiming E)
buckets = Counter()
for p, dref, dexact, dtol, dnew in rows:
    if dexact < 1e-9:
        buckets["<1e-9"] += 1
    elif dexact < 1e-7:
        buckets["1e-9..1e-7"] += 1
    elif dexact < 1e-5:
        buckets["1e-7..1e-5"] += 1
    elif dexact < 1e-3:
        buckets["1e-5..1e-3"] += 1
    elif dexact < 4.33e-3:
        buckets["1e-3..tol"] += 1
    else:
        buckets[">tol"] += 1
print("distance refused→nearest EXACT-welded partner:", dict(buckets))

for p, dref, dexact, dtol, dnew in rows[:6]:
    print(f"refused v=({p[0]:.9f},{p[1]:.9f},{p[2]:.9f}) d_ref={dref:.2e} d_exact={dexact:.2e} d_tol={dtol:.2e} d_new={dnew:.2e}")

# z-levels of refused points (ring levels?)
zs = Counter(round(p[2], 4) for p in refused_trace)
print(f"distinct z-levels of refused: {len(zs)}; top: {zs.most_common(5)}")
