#!/usr/bin/env python3
"""s147-п.1a: unique refused points per face — trans @0.50 vs drill default."""
import re
from collections import defaultdict

LINE = re.compile(r"EXACTREFUSE fid=(\d+) v=\((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\)")


def uniq_faces(path):
    faces = defaultdict(set)
    total_lines = 0
    with open(path, errors="replace") as fh:
        for line in fh:
            m = LINE.search(line)
            if m:
                total_lines += 1
                faces[int(m.group(1))].add(m.group(0).split("v=")[1])
    return faces, total_lines


for path, label in [
    ("/tmp/s147_trans50_refuse.err", "trans @0.50 (HINGE)"),
    ("/tmp/s147_drill_refuse.err", "drill default (RING)"),
]:
    faces, total_lines = uniq_faces(path)
    counts = sorted((len(s) for s in faces.values()), reverse=True)
    uniq_total = sum(counts)
    print(f"=== {label}: {total_lines} dump lines, {uniq_total} UNIQUE points, {len(faces)} faces ===")
    print("per-face unique counts:", counts[:40], "..." if len(counts) > 40 else "")
    import collections
    hist = collections.Counter(counts)
    print("histogram (n_unique: n_faces):", dict(sorted(hist.items())))
    print()
