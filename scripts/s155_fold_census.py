#!/usr/bin/env python3
"""s155-p.1 fold census on stage TSVs — census taxonomy in Python.

Implements the fold_face_probe classification on dumped stage meshes
(cross-face pairs sharing an edge):
  - topo consistency (opposite traversal of the shared edge)
  - dihedral > 170 deg
  - apex side test (same side = fold-over candidate)
  - apex heights over the shared edge (h0, h1)
  - s149 containment (25%-representative region overlap) — phantom vs real

Usage: s155_fold_census.py <tsv> [<tsv> ...]
"""
import sys
import math
from collections import defaultdict


def load(path):
    verts, tris, fids = [], [], []
    for line in open(path):
        p = line.rstrip("\n").split("\t")
        if p[0] == "v":
            verts.append((float(p[2]), float(p[3]), float(p[4])))
        elif p[0] == "t":
            tris.append((int(p[3]), int(p[4]), int(p[5])))
            fids.append(int(p[2]))
    return verts, tris, fids


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def norm(a):
    return math.sqrt(dot(a, a))


def normal(V, t):
    n = cross(sub(V[t[1]], V[t[0]]), sub(V[t[2]], V[t[0]]))
    l = norm(n)
    return (n[0] / l, n[1] / l, n[2] / l) if l > 1e-30 else None


def tri_area(V, t):
    return 0.5 * norm(cross(sub(V[t[1]], V[t[0]]), sub(V[t[2]], V[t[0]])))


def apex_of(t, ea, eb):
    for v in t:
        if v != ea and v != eb:
            return v
    return None


def bary(V, t, q):
    """Barycentric coords of q w.r.t. triangle t; None if degenerate."""
    a, b, c = V[t[0]], V[t[1]], V[t[2]]
    ab, ac, ap = sub(b, a), sub(c, a), sub(q, a)
    d00, d01, d11, d20, d21 = dot(ab, ab), dot(ab, ac), dot(ac, ac), dot(ap, ab), dot(ap, ac)
    den = d00 * d11 - d01 * d01
    if abs(den) < 1e-30:
        return None
    u = (d11 * d20 - d01 * d21) / den
    v = (d00 * d21 - d01 * d20) / den
    w = 1.0 - u - v
    return (u, v, w)


def regions_overlap(V, t0, t1, ea, eb):
    """s149 containment test: does the region of either triangle overlap the
    other's? 25%-representative of each triangle (centroid + the three
    25% points), projected onto the partner plane via barycentric test of
    the partner triangle against the representative's projection... The
    Rust winding_pair_regions_overlap projects each 25%-representative of
    one triangle onto the OTHER triangle's plane and does a barycentric
    containment with eps 1e-9; overlap = any representative inside."""
    def reps(t):
        a, b, c = V[t[0]], V[t[1]], V[t[2]]
        g = tuple((a[i] + b[i] + c[i]) / 3.0 for i in range(3))
        yield g
        for (u, v, w) in ((0.25, 0.25, 0.5), (0.5, 0.25, 0.25), (0.25, 0.5, 0.25)):
            yield tuple(a[i] * u + b[i] * v + c[i] * w for i in range(3))

    for (ta, tb) in ((t0, t1), (t1, t0)):
        for q in reps(ta):
            bc = bary(V, tb, q)
            if bc is None:
                continue
            u, v, w = bc
            if u >= -1e-9 and v >= -1e-9 and w >= -1e-9:
                return True
    return False


def classify(path, eff_tol):
    V, T, F = load(path)
    edge_map = defaultdict(list)
    for ti, t in enumerate(T):
        for (a, b) in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            key = (min(a, b), max(a, b))
            edge_map[key].append((ti, a, b))

    pairs = []
    for (ea, eb), owners in edge_map.items():
        if len(owners) != 2:
            continue
        (t0, a0, b0), (t1, a1, b1) = owners
        if F[t0] == F[t1]:
            continue  # cross-face only
        consistent = (a0 == b1) and (b0 == a1)  # opposite traversal
        n0, n1 = normal(V, T[t0]), normal(V, T[t1])
        if n0 is None or n1 is None:
            continue
        ang = math.degrees(math.acos(max(-1.0, min(1.0, dot(n0, n1)))))
        pa, pb = V[ea], V[eb]
        e = sub(pb, pa)
        ap0, ap1 = apex_of(T[t0], ea, eb), apex_of(T[t1], ea, eb)
        if ap0 is None or ap1 is None:
            continue
        s0 = cross(e, sub(V[ap0], pa))
        s1 = cross(e, sub(V[ap1], pa))
        same_side = dot(s0, s1) > 0
        el = norm(e)
        h0 = norm(s0) / el if el > 1e-30 else 0.0
        h1 = norm(s1) / el if el > 1e-30 else 0.0
        overlap = regions_overlap(V, T[t0], T[t1], ea, eb) if same_side else None
        pairs.append(dict(
            edge=(ea, eb), t0=t0, t1=t1, f0=F[t0], f1=F[t1],
            consistent=consistent, ang=ang, same_side=same_side,
            h0=h0, h1=h1, min_h=min(h0, h1),
            areas=(tri_area(V, T[t0]), tri_area(V, T[t1])),
            overlap=overlap,
            mid=tuple((pa[i] + pb[i]) / 2.0 for i in range(3)),
            apexes=(V[ap0], V[ap1]),
        ))
    return pairs


def fold_pairs(pairs, ang_min=170.0):
    """>170° same-side consistent pairs = fold-over candidates."""
    return [p for p in pairs
            if p["consistent"] and p["same_side"] and p["ang"] > ang_min]


def main():
    eff_tol = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0043
    for path in sys.argv[1:2] or [sys.argv[1]]:
        pairs = classify(path, eff_tol)
        folds = fold_pairs(pairs)
        print(f"== {path} ==")
        print(f"total cross-face usage-2 pairs: {len(pairs)}; >170° same-side consistent (fold candidates): {len(folds)}")
        for p in sorted(folds, key=lambda q: -q["min_h"]):
            real = p["min_h"] >= eff_tol
            kind = ("REAL-OVERLAP" if p["overlap"] else "PHANTOM") if real else "SUBTOL"
            print(f"  f=({p['f0']},{p['f1']}) ang={p['ang']:.2f} h=({p['h0']:.4g},{p['h1']:.4g}) "
                  f"areas=({p['areas'][0]:.4g},{p['areas'][1]:.4g}) {kind} "
                  f"mid=({p['mid'][0]:.2f},{p['mid'][1]:.2f},{p['mid'][2]:.2f})")


if __name__ == "__main__":
    main()
