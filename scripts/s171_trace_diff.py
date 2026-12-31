#!/usr/bin/env python3
"""s171 MERGETRACE diff: compare per-vertex merge lookups of one face
between two legs (OFF vs carve). Input lines (stderr of the probe):

  MERGETRACE fid=<fid> v=(x,y,z) EXACT→<idx> | TOL→<idx> | NEW

Prints vertices whose status differs between the legs, with the
target idx for cross-referencing the stage TSVs (a TOL→idx weld means
the incoming vertex was replaced by final-mesh vertex idx).
"""
import sys, re

LINE = re.compile(
    r"MERGETRACE fid=(\d+) v=\((-?[\d.]+),(-?[\d.]+),(-?[\d.]+)\) "
    r"(EXACT→(\d+)|TOL→(\d+)|NEW)")


def load(path):
    out = {}
    for line in open(path, errors="replace"):
        m = LINE.search(line)
        if not m:
            continue
        fid = int(m.group(1))
        key = (fid, m.group(2), m.group(3), m.group(4))
        if "EXACT" in m.group(5):
            val = ("EXACT", int(m.group(6)))
        elif "TOL" in m.group(5):
            val = ("TOL", int(m.group(7)))
        else:
            val = ("NEW", None)
        out.setdefault(key, []).append(val)
    return out


def main():
    a_path, b_path = sys.argv[1], sys.argv[2]
    a, b = load(a_path), load(b_path)
    only_a = set(a) - set(b)
    only_b = set(b) - set(a)
    changed = []
    for k in set(a) & set(b):
        if a[k] != b[k]:
            changed.append(k)
    print(f"leg A: {len(a)} verts   leg B: {len(b)} verts")
    print(f"only in A: {len(only_a)}   only in B: {len(only_b)}   "
          f"status changed: {len(changed)}")
    for label, keys in (("A-only", sorted(only_a)), ("B-only", sorted(only_b))):
        for k in keys[:20]:
            src = a if label == "A-only" else b
            print(f"  [{label}] fid={k[0]} v=({k[1]},{k[2]},{k[3]}) "
                  f"-> {src[k]}")
    for k in sorted(changed):
        print(f"  [CHANGED] fid={k[0]} v=({k[1]},{k[2]},{k[3]}): "
              f"A={a[k]}  B={b[k]}")


if __name__ == "__main__":
    main()
