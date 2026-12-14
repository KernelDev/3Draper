#!/usr/bin/env python3
"""s147-п.1a: GENERIC local-geometry extractor for refused points.

For each (trace, refusal-set) pair, reconstructs per-refused-point:
  - partner vj (nearest bit-exact-welded point = claimant of E) and d(vi,vj)
  - offset vector o = vj - vi
  - GHOST TEST: does a chain-neighbour q of vi (nearest points beyond tol)
    have its parallel ghost q+o present among the face's own points (the
    partner chain), i.e. does the conflict repeat along the chain?
  - chain steps on both sides
Outputs a comparable table for hinge vs ring classes.
"""
import math
import re
import sys
from collections import defaultdict

TRACE = re.compile(r"MERGETRACE fid=(\d+) v=\((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\) (NEW|EXACT→\d+|TOL→\d+)")


def load_trace(paths):
    by_face = defaultdict(dict)   # fid -> {(x,y,z): status} (dedup re-merge copies)
    if isinstance(paths, str):
        paths = [paths]
    for path in paths:
        with open(path, errors="replace") as fh:
            for line in fh:
                m = TRACE.search(line)
                if m:
                    fid = int(m.group(1))
                    p = (float(m.group(2)), float(m.group(3)), float(m.group(4)))
                    st = m.group(5).split("→")[0]
                    by_face[fid].setdefault(p, st)
    return by_face


def dist(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2) ** 0.5


def analyse(tag, refuse_path, trace_path, fids, tol):
    LINE = re.compile(r"EXACTREFUSE fid=(\d+) v=\((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\)")
    refs = defaultdict(set)
    with open(refuse_path, errors="replace") as fh:
        for line in fh:
            m = LINE.search(line)
            if m and int(m.group(1)) in fids:
                refs[int(m.group(1))].add((round(float(m.group(2)), 5), round(float(m.group(3)), 5), round(float(m.group(4)), 5)))
    by_face = load_trace(trace_path)
    print(f"\n##### {tag} (tol={tol}) #####")
    for fid in fids:
        if fid not in by_face:
            continue
        pts = by_face[fid]
        exact_pts = [p for (p, st) in pts.items() if st == "EXACT"]
        new_pts = [p for (p, st) in pts.items() if st == "NEW"]
        refused = [p for p in pts if (round(p[0], 5), round(p[1], 5), round(p[2], 5)) in refs[fid]]
        print(f"-- fid={fid}: {len(pts)} pts ({len(exact_pts)} exact / {len(new_pts)} new), {len(refused)} refused")
        for vi in refused[:4]:
            if not exact_pts:
                continue
            vj = min(exact_pts, key=lambda q: dist(vi, q))
            d = dist(vi, vj)
            o = tuple(vj[k] - vi[k] for k in range(3))
            # chain neighbours of vi beyond tol
            others = sorted(((dist(vi, q), q) for q in pts if q != vi and dist(vi, q) > tol))[:6]
            # ghost test: q+o present among this face's exact-welded points (partner chain)?
            ghosts = []
            for dq, q in others:
                qg = tuple(q[k] + o[k] for k in range(3))
                hit = min(exact_pts, key=lambda r: dist(qg, r)) if exact_pts else None
                dg = dist(qg, hit) if hit else 9e9
                ghosts.append((dq, dg))
            ghost_near = [f"q@{dq:.4f}→ghost_d={dg:.2e}" for dq, dg in ghosts if dg < 1e-6]
            print(f"   vi=({vi[0]:+.6f},{vi[1]:+.6f},{vi[2]:+.6f})")
            print(f"     vj d={d:.5f} |o|={d:.5f}  neighbours>tol: {[f'{dq:.4f}' for dq,_ in others]}")
            print(f"     GHOSTS (partner chain at same offset): {ghost_near if ghost_near else 'NONE'}")


if __name__ == "__main__":
    spit_traces = [f"/tmp/s147_trace_8394-121_Spit-Fire.STEP_f{f}_{f}.err" for f in (14, 23, 51)]
    analyse("Spit f14/23/51", "/tmp/s147_spit_refuse.err", spit_traces, {14, 23, 51}, 4e-3)
    analyse("compr f2/21", "/tmp/s147_compr_refuse.err", "/tmp/s147_trace_compressor-13920_top.stp_f2_2.err", {2, 21}, 1e-2)
    analyse("trans@0.25 f18", "/tmp/s147_trans25_refuse.err", "/tmp/s147_trace_transmission_top.stp_f18_0.25.err", {18}, 4.33e-3)
