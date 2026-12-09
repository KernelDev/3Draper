#!/usr/bin/env python3
"""s137-п.1: ТОЧНЫЙ цензус mismatched PARTIAL-tube детектов (Python regex)."""
import re, subprocess, sys, os

BIN = "/home/z/my-project/3Draper/target/release/single_file_test"
os.chdir("/home/z/my-project/3Draper")
PAT = re.compile(r"(Cone|Cylinder) face: PARTIAL tube face detected \((\d+) bottom \+ (\d+) top")

def census(path, lod):
    cmd = [BIN, path] + (["--lod", str(lod)] if lod else [])
    env = dict(os.environ, RUST_LOG="draper_mesh=info")
    p = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=900)
    total = mm = 0
    by_pair = {}
    for m in PAT.finditer(p.stderr):
        surf, b, t = m.group(1), int(m.group(2)), int(m.group(3))
        total += 1
        if b != t:
            mm += 1
            key = (surf, b, t)
            by_pair[key] = by_pair.get(key, 0) + 1
    return total, mm, by_pair

files = [
    "test/8394-121_Spit-Fire.STEP",
    "test/8500-02_Vulcan.STEP",
    "test/Zentralstaender.stp",
    "test/drill_top.stp",
    "test/transmission_top.stp",
    "test/compressor-13920_top.stp",
]
for f in files:
    for lod in (None, 0.15, 0.10):
        try:
            total, mm, by_pair = census(f, lod)
        except subprocess.TimeoutExpired:
            print(f"{os.path.basename(f):40s} lod={lod or 1.0!s:<5} TIMEOUT")
            continue
        pairs = ", ".join(f"{s}:{b}+{t}x{n}" for (s, b, t), n in sorted(by_pair.items(), key=lambda kv: -kv[1])[:6])
        print(f"{os.path.basename(f):40s} lod={str(lod or 1.0):<5} tube={total:4d} mismatch={mm:3d} | {pairs}")
        sys.stdout.flush()
