#!/usr/bin/env python3
"""s155-p.1 stage diff — per-BREP stage triangle counts ON vs OFF at @0.50.

Finds the first stage where the legs diverge and quantifies the divergence
per BREP, so the eaten/added class can be attributed to a pipeline stage.
"""
import os
import re
import sys
from collections import defaultdict

BASE = "/home/z/my-project/scripts/s155_stages"

STAGE_RE = re.compile(r"brep(-?\d+)_([0-9a-z_]+)_n(\d+)\.tsv$")


def scan(d):
    """{brep: {stage_idx_name: (n_tris, n_verts, path)}} — latest n per stage."""
    out = defaultdict(dict)
    for fn in os.listdir(d):
        m = STAGE_RE.search(fn)
        if not m:
            continue
        brep, stage, n = m.group(1), m.group(2), int(m.group(3))
        path = os.path.join(d, fn)
        # count 't' lines cheaply
        n_tris = 0
        n_verts = 0
        with open(path) as fh:
            for line in fh:
                if line.startswith("t\t"):
                    n_tris += 1
                elif line.startswith("v\t"):
                    n_verts += 1
        out[brep][(n, stage)] = (n_tris, n_verts, path)
    return out


def latest_per_stage(brep_map):
    """{stage: (n_tris, n_verts, path)} keeping the largest dump index n."""
    out = {}
    for (n, stage), val in brep_map.items():
        if stage not in out or n > out[stage][0]:
            # store n as tiebreak
            prev = out.get(stage)
            if prev is None or n > prev[3]:
                out[stage] = (val[0], val[1], val[2], n)
    return {s: (v[0], v[1], v[2]) for s, v in out.items()}


def main():
    on = scan(f"{BASE}/ON/stages_lod50")
    off = scan(f"{BASE}/OFF/stages_lod50")
    on_l = {b: latest_per_stage(m) for b, m in on.items()}
    off_l = {b: latest_per_stage(m) for b, m in off.items()}

    stages = sorted({s for m in on_l.values() for s in m},
                    key=lambda s: (s.split("_")[0], s))
    print(f"stages present: {stages}")

    # total tris per stage per leg
    print("\n== total triangle count per stage (all BREPs) ==")
    for s in stages:
        t_on = sum(m.get(s, (0,))[0] for m in on_l.values())
        t_off = sum(m.get(s, (0,))[0] for m in off_l.values())
        d = t_on - t_off
        mark = "  <-- DIVERGES" if d != 0 else ""
        print(f"{s:24s} ON={t_on:8d} OFF={t_off:8d} diff={d:+6d}{mark}")

    # per-BREP divergence at the final stage and first diverging stage
    first_div = None
    for s in stages:
        if any(on_l[b].get(s, (0,))[0] != off_l[b].get(s, (0,))[0]
               for b in on_l if b in off_l):
            first_div = s
            break
    print(f"\nfirst diverging stage: {first_div}")
    if first_div:
        print(f"\n== per-BREP diff at {first_div} ==")
        rows = []
        for b in sorted(on_l, key=lambda x: int(x)):
            t_on = on_l[b].get(first_div, (0,))[0]
            t_off = off_l[b].get(first_div, (0,))[0]
            if t_on != t_off:
                rows.append((b, t_on, t_off, t_on - t_off))
        for b, t_on, t_off, d in rows:
            print(f"  brep {b:>7s}: ON={t_on:7d} OFF={t_off:7d} diff={d:+5d}")
        print(f"  total: {sum(r[3] for r in rows):+d} across {len(rows)} BREPs")

    # final stage (09_after_v5)
    fin = "09_after_v5"
    print(f"\n== per-BREP diff at final stage {fin} ==")
    rows = []
    for b in sorted(on_l, key=lambda x: int(x)):
        t_on = on_l[b].get(fin, (0,))[0]
        t_off = off_l[b].get(fin, (0,))[0]
        if t_on != t_off:
            rows.append((b, t_on, t_off, t_on - t_off))
    for b, t_on, t_off, d in rows:
        print(f"  brep {b:>7s}: ON={t_on:7d} OFF={t_off:7d} diff={d:+5d}")
    print(f"  total: {sum(r[3] for r in rows):+d} across {len(rows)} BREPs")


if __name__ == "__main__":
    main()
