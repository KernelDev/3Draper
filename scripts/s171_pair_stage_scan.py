#!/usr/bin/env python3
"""s171 stage pair scan: bisect WHERE the Vulcan 10203 f1418/f1420
WINDING-FLIP pairs are born through the post-loop pipeline stages dumped
by DRAPPER_DUMP_STAGE_TRIS (s135 hook, 12 stages per attempt).

Replicates the fold_face_probe pair core semantics on a stage TSV:
  - shared edge (sorted key) with usage exactly 2, both tris same fid
  - dihedral angle > 170 deg
  - topo_consistent = the two tris traverse the edge in opposite dirs
  - apex same-side test -> class:
      topo_consistent + same_side  -> FOLD-OVER
      topo_consistent + opp_side   -> CURVED-180
      topo_broken    + same_side   -> DOUBLE-BROKEN
      topo_broken    + opp_side    -> WINDING-FLIP   <- the census REAL class
  - h = perpendicular distance of each apex from the shared edge LINE
  - areas via cross product magnitude

Usage:
  s171_pair_stage_scan.py <stage_dir>... [--fid 1418,1420] [--min-h 0.001]

Files: <dir>/brep<brep>_<stage>_n<NN>.tsv with lines
  v\t<idx>\t<x>\t<y>\t<z>
  t\t<ti>\t<fid>\t<v0>\t<v1>\t<v2>
"""
import sys, os, math, argparse
from collections import defaultdict


def load(path):
    verts, tris = {}, []
    for line in open(path):
        p = line.rstrip("\n").split("\t")
        if p[0] == "v":
            verts[int(p[1])] = (float(p[2]), float(p[3]), float(p[4]))
        elif p[0] == "t":
            tris.append((int(p[1]), int(p[2]),
                         int(p[3]), int(p[4]), int(p[5])))
    return verts, tris


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return None if n < 1e-30 else (a[0] / n, a[1] / n, a[2] / n)


def tri_normal(verts, t):
    a, b, c = verts[t[0]], verts[t[1]], verts[t[2]]
    n = cross(sub(b, a), sub(c, a))
    return unit(n)


def tri_area(verts, t):
    a, b, c = verts[t[0]], verts[t[1]], verts[t[2]]
    return 0.5 * norm(cross(sub(b, a), sub(c, a)))


def apex_dist_to_line(verts, apex, e0, e1, evec, elen):
    d = sub(verts[apex], verts[e0])
    c = cross(evec, d)
    return norm(c) / elen


def scan_stage(path, fids=None, min_h=0.0):
    verts, tris = load(path)
    edge_map = defaultdict(list)
    for (ti, fid, a, b, c) in tris:
        for v0, v1 in ((a, b), (b, c), (c, a)):
            key = (min(v0, v1), max(v0, v1))
            edge_map[key].append((ti, fid, v0, v1))
    pairs = []
    for (e0, e1), uses in edge_map.items():
        if len(uses) != 2:
            continue
        (t0, f0, a0, b0), (t1, f1, a1, b1) = uses
        if f0 != f1:
            continue
        if fids and f0 not in fids:
            continue
        tri0 = tris[t0][2:]
        tri1 = tris[t1][2:]
        n0, n1 = tri_normal(verts, tri0), tri_normal(verts, tri1)
        if n0 is None or n1 is None:
            continue
        ang = math.degrees(math.acos(max(-1.0, min(1.0, dot(n0, n1)))))
        if ang <= 170.0:
            continue
        topo_consistent = (a0 == b1) and (b0 == a1)
        apex0 = [v for v in tri0 if v != e0 and v != e1]
        apex1 = [v for v in tri1 if v != e0 and v != e1]
        apex0 = apex0[0] if apex0 else tri0[0]
        apex1 = apex1[0] if apex1 else tri1[0]
        evec = sub(verts[e1], verts[e0])
        elen = norm(evec)
        if elen < 1e-20:
            continue
        s0 = cross(evec, sub(verts[apex0], verts[e0]))
        s1 = cross(evec, sub(verts[apex1], verts[e0]))
        same_side = dot(s0, s1) > 0.0
        if topo_consistent:
            cls = "FOLD-OVER" if same_side else "CURVED-180"
        else:
            cls = "DOUBLE-BROKEN" if same_side else "WINDING-FLIP"
        h0 = apex_dist_to_line(verts, apex0, e0, e1, evec, elen)
        h1 = apex_dist_to_line(verts, apex1, e0, e1, evec, elen)
        if max(h0, h1) < min_h:
            continue
        pairs.append(dict(
            cls=cls, fid=f0, edge=(e0, e1), tris=(tri0, tri1),
            apex=(apex0, apex1), h=(h0, h1),
            areas=(tri_area(verts, tri0), tri_area(verts, tri1)),
            mid=tuple((verts[e0][k] + verts[e1][k]
                       + verts[apex0][k] + verts[apex1][k]) / 4.0
                      for k in range(3)),
            ang=ang,
        ))
    pairs.sort(key=lambda p: p["mid"])
    return verts, pairs


def fmt(v):
    return "({:+.5f},{:+.5f},{:+.5f})".format(*v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="+", help="stage dirs (legs) to scan")
    ap.add_argument("--fid", default="", help="comma list of face ids")
    ap.add_argument("--min-h", type=float, default=0.001)
    ap.add_argument("--all-classes", action="store_true")
    ap.add_argument("--attempt", choices=["first", "last"], default="last",
                    help="the gated-retry pass to analyze: 10203 runs the "
                    "detailed pipeline TWICE (halved-deviation retry); the "
                    "FINAL mesh is the LAST pass")
    args = ap.parse_args()

    fids = set(int(x) for x in args.fid.split(",") if x.strip())

    for d in args.dirs:
        files = sorted(f for f in os.listdir(d) if f.endswith(".tsv"))
        # group by stage label; pick the requested gated-retry attempt
        by_label = {}
        for f in files:
            stem = f[:-4]
            label = stem.split("_n")[-2] if "_n" in stem else stem
            n = int(stem.rsplit("_n", 1)[1]) if "_n" in stem else 0
            by_label.setdefault(label, []).append((n, f))
        print(f"=== {d}: {len(files)} files, {len(by_label)} stages "
              f"(attempt={args.attempt}) ===")
        for label in sorted(by_label, key=lambda l: by_label[l][0][0]):
            picks = sorted(by_label[label])
            n, f = picks[-1] if args.attempt == "last" else picks[0]
            path = os.path.join(d, f)
            verts, pairs = scan_stage(path, fids or None, args.min_h)
            wf = [p for p in pairs
                  if p["cls"] == "WINDING-FLIP"
                  or (args.all_classes and True)]
            print(f"  [{label}] pairs={len(pairs)} "
                  f"(shown={len(wf)}, min_h={args.min_h})")
            for p in wf:
                print(f"    {p['cls']} fid={p['fid']} "
                      f"h=({p['h'][0]:.4f},{p['h'][1]:.4f}) "
                      f"areas=({p['areas'][0]:.4f},{p['areas'][1]:.4f}) "
                      f"ang={p['ang']:.2f} edge=v{p['edge'][0]},v{p['edge'][1]} "
                      f"apex=v{p['apex'][0]},v{p['apex'][1]} mid={fmt(p['mid'])}")
                e0, e1 = p["edge"]
                a0, a1 = p["apex"]
                print(f"      E: v{e0}={fmt(verts[e0])} v{e1}={fmt(verts[e1])}")
                print(f"      A: v{a0}={fmt(verts[a0])} v{a1}={fmt(verts[a1])}")
                print(f"      T: {p['tris'][0]} / {p['tris'][1]}")


if __name__ == "__main__":
    main()
