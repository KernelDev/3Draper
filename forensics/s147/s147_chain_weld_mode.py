#!/usr/bin/env python3
"""s147-п.1a: CHAIN-WELD-MODE verification.

For each refused point (from EXACTPAIR dumps), finds the K nearest
incoming points BEYOND the tolerance ball and reports their weld
modes (EXACT / TOL / NEW) from the MERGETRACE. The s147 discriminator
hypothesis: lattice/ring candidates have TOL-welding neighbours
(cooperative cascade), hinge candidates have EXACT/NEW neighbours.
"""
import math
import re
from collections import defaultdict

PAIR = re.compile(
    r"EXACTPAIR fid=(\d+) vi=(\d+) vj=(\d+) E=(\d+) d=([0-9.e+-]+) tol=([0-9.e+-]+) "
    r"ratio=([0-9.]+) step_i=([0-9.e+-]+) step_j=([0-9.e+-]+)"
    r" vi_p=\((-?[\d.eE+-]+),(-?[\d.eE+-]+),(-?[\d.eE+-]+)\)"
    r" vj_p=\((-?[\d.eE+-]+),(-?[\d.eE+-]+),(-?[\d.eE+-]+)\)")
TRACE = re.compile(r"MERGETRACE fid=(\d+) v=\((-?[\d.eE+-]+),(-?[\d.eE+-]+),(-?[\d.eE+-]+)\) (NEW|EXACT→\d+|TOL→\d+)")


def dist(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2) ** 0.5


def load_pairs(path):
    out = []
    with open(path, errors="replace") as fh:
        for line in fh:
            m = PAIR.search(line)
            if m:
                out.append(dict(
                    fid=int(m.group(1)), vi=int(m.group(2)), vj=int(m.group(3)),
                    tol=float(m.group(6)), step_i=float(m.group(8)),
                    vi_p=(float(m.group(10)), float(m.group(11)), float(m.group(12))),
                ))
    return out


def load_trace(path):
    """all traced merge points, deduped by (position,status)"""
    pts = []
    seen = set()
    with open(path, errors="replace") as fh:
        for line in fh:
            m = TRACE.search(line)
            if m:
                p = (float(m.group(2)), float(m.group(3)), float(m.group(4)))
                st = m.group(5).split("→")[0]
                if (p, st) not in seen:
                    seen.add((p, st))
                    pts.append((p, st))
    return pts


def neighbour_modes(vi_p, tol, trace_pts, radius, k=6):
    """weld modes of the k nearest trace points beyond tol of vi_p,
    restricted to radius (3x own chain step) so other BReps' same-fid
    merge points cannot pollute the neighbourhood"""
    near = sorted(
        ((dist(vi_p, p), p, st) for p, st in trace_pts
         if tol < dist(vi_p, p) <= radius))[:k]
    return [(d, st) for d, p, st in near]


CASES = [
    # (label, pairs file, trace file(s), fids to report)
    ("Spit f14 (hinge-like corner)", "/tmp/s147_spit_pairs.err",
     ["/tmp/s147_leg_14_8394-121_Spit-Fire.STEP.err"], {14}),
    ("Spit f23 (micro-drift)", "/tmp/s147_spit_pairs.err",
     ["/tmp/s147_leg_23_8394-121_Spit-Fire.STEP.err"], {23}),
    ("Spit f51 (micro-needle zone)", "/tmp/s147_spit_pairs.err",
     ["/tmp/s147_leg_51_8394-121_Spit-Fire.STEP.err"], {51}),
    ("Spit f24 (runout)", "/tmp/s147_spit_pairs.err", ["/tmp/s147_leg_24_8394-121_Spit-Fire.STEP.err"], {24}),
    ("Spit f57", "/tmp/s147_spit_pairs.err", ["/tmp/s147_leg_57_8394-121_Spit-Fire.STEP.err"], {57}),
    ("Spit f70", "/tmp/s147_spit_pairs.err", ["/tmp/s147_leg_70_8394-121_Spit-Fire.STEP.err"], {70}),
    ("compr f13", "/tmp/s147_compr_pairs.err", ["/tmp/s147_leg_13_compressor-13920_top.stp.err"], {13}),
    ("compr f20", "/tmp/s147_compr_pairs.err", ["/tmp/s147_leg_20_compressor-13920_top.stp.err"], {20}),
    ("compr f23", "/tmp/s147_compr_pairs.err", ["/tmp/s147_leg_23_compressor-13920_top.stp.err"], {23}),
    ("compr f27", "/tmp/s147_compr_pairs.err", ["/tmp/s147_leg_27_compressor-13920_top.stp.err"], {27}),
    ("compr f11", "/tmp/s147_compr_pairs.err", ["/tmp/s147_leg_11_compressor-13920_top.stp.err"], {11}),
    ("compr f2", "/tmp/s147_compr_pairs.err", ["/tmp/s147_leg_2_compressor-13920_top.stp.err"], {2}),
    ("compr f21", "/tmp/s147_compr_pairs.err", ["/tmp/s147_leg_21_compressor-13920_top.stp.err"], {21}),
    ("trans@0.50 f9", "/tmp/s147_trans50_pairs.err", ["/tmp/s147_leg_9_0.50.err"], {9}),
    ("trans@0.50 f13", "/tmp/s147_trans50_pairs.err", ["/tmp/s147_leg_13_0.50.err"], {13}),
    ("trans@0.50 f16", "/tmp/s147_trans50_pairs.err", ["/tmp/s147_leg_16_0.50.err"], {16}),
    ("trans@0.50 f19", "/tmp/s147_trans50_pairs.err", ["/tmp/s147_leg_19_0.50.err"], {19}),
    ("trans@0.25 f18", "/tmp/s147_trans25_pairs.err", ["/tmp/s147_leg_18_0.25.err"], {18}),
    ("trans@0.25 f22", "/tmp/s147_trans25_pairs.err", ["/tmp/s147_leg_22_0.25.err"], {22}),
    ("drill f44 (big ring)", "/tmp/s147_drill_pairs.err", ["/tmp/s147_leg_44.err"], {44}),
    ("drill f152 (big ring)", "/tmp/s147_drill_pairs.err", ["/tmp/s147_leg_152.err"], {152}),
    ("drill f4 (32-pair)", "/tmp/s147_drill_pairs.err", ["/tmp/s147_leg_4.err"], {4}),
]

for label, pairs_path, trace_paths, fids in CASES:
    pairs = [p for p in load_pairs(pairs_path) if p["fid"] in fids]
    tp = []
    for path in trace_paths:
        tp.extend(load_trace(path))
    if not pairs:
        print(f"\n### {label}: NO PAIRS")
        continue
    print(f"\n### {label} ({len(pairs)} pairs)")
    seen = set()
    for p in pairs:
        key = (p["fid"], p["vi"])
        if key in seen:
            continue
        seen.add(key)
        modes = neighbour_modes(p["vi_p"], p["tol"], tp, radius=3.0 * p["step_i"])
        toln = sum(1 for d, st in modes if st == "TOL")
        summary = " ".join(f"{st[:4]}@{d:.4f}" for d, st in modes)
        verdict = "CASCADE(suppress)" if toln > 0 else "ISOLATED(refuse)"
        print(f"  f{p['fid']} vi={p['vi']} tol={p['tol']:.2e} step={p['step_i']:.3e} -> {summary}  => {verdict}")
