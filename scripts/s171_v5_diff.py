#!/usr/bin/env python3
"""s171 v5-audit diff: which triangles changed winding between the
06b_after_flapclean and 07_after_bornfold stage dumps (= the postweld
component winding audit's flip set), for one BREP, both legs.

Also replicates the audit's vote/thickness facts OFFLINE for the faces
of interest: on a Plane the analytic normal is the face's majority
orientation, so per-triangle vote = majority test; thickness =
2*area/shortest-edge vs res_tol (eff_tol of the BREP, 0.0158 for 10203).

Usage: s171_v5_diff.py <stage_dir_06b_file> <stage_dir_07_file> [--fid 1418,1420]
"""
import sys, math, argparse
from collections import defaultdict


def load(path):
    verts, tris = {}, {}
    for line in open(path):
        p = line.rstrip("\n").split("\t")
        if p[0] == "v":
            verts[int(p[1])] = (float(p[2]), float(p[3]), float(p[4]))
        elif p[0] == "t":
            tris[int(p[1])] = (int(p[2]), int(p[3]), int(p[4]), int(p[5]))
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


def tri_normal(verts, t):
    a, b, c = verts[t[0]], verts[t[1]], verts[t[2]]
    n = cross(sub(b, a), sub(c, a))
    l = norm(n)
    return None if l < 1e-15 else (n[0] / l, n[1] / l, n[2] / l), l * 0.5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("f06b")
    ap.add_argument("f07")
    ap.add_argument("--fid", default="")
    ap.add_argument("--tol", type=float, default=0.0158)
    args = ap.parse_args()

    v6, t6 = load(args.f06b)
    v7, t7 = load(args.f07)
    fids = set(int(x) for x in args.fid.split(",") if x.strip())

    # index alignment check
    same_keys = set(t6) == set(t7)
    print(f"06b tris={len(t6)} 07 tris={len(t7)} aligned={same_keys}")

    changed = []
    for ti in sorted(set(t6) & set(t7)):
        f6, a6, b6, c6 = t6[ti]
        f7, a7, b7, c7 = t7[ti]
        if (a6, b6, c6) != (a7, b7, c7):
            changed.append(ti)
    print(f"triangles changed 06b->07: {len(changed)}")
    for ti in changed[:40]:
        f6 = t6[ti][0]
        tag = " [FID-OF-INTEREST]" if fids and f6 in fids else ""
        print(f"  t{ti} fid={f6}: {t6[ti][1:]} -> {t7[ti][1:]}{tag}")

    # offline audit replication for the faces of interest
    for fid in sorted(fids):
        face_tris = [ti for ti in sorted(t6) if t6[ti][0] == fid]
        if not face_tris:
            print(f"\n=== fid {fid}: NOT PRESENT in 06b")
            continue
        # majority normal (area-weighted)
        acc = (0.0, 0.0, 0.0)
        for ti in face_tris:
            n, area = tri_normal(v6, t6[ti][1:])
            if n:
                acc = (acc[0] + n[0] * area, acc[1] + n[1] * area,
                       acc[2] + n[2] * area)
        lacc = norm(acc)
        maj = None if lacc < 1e-15 else (acc[0] / lacc, acc[1] / lacc, acc[2] / lacc)
        bad = []
        for ti in face_tris:
            r = tri_normal(v6, t6[ti][1:])
            if not r or not r[0]:
                continue
            n, area = r
            votes_bad = dot(n, maj) < 0.0
            a, b, c = (v6[t6[ti][1]], v6[t6[ti][2]], v6[t6[ti][3]])
            shortest = min(norm(sub(a, b)), norm(sub(b, c)), norm(sub(c, a)))
            thick = 2.0 * area / shortest if shortest > 1e-15 else 0.0
            if votes_bad:
                bad.append((ti, thick, area))
        solid = [x for x in bad if x[1] >= args.tol]
        print(f"\n=== fid {fid}: {len(face_tris)} tris, vote-BAD {len(bad)}, "
              f"solid-bad {len(solid)} (tol={args.tol})")
        for ti, thick, area in bad[:15]:
            print(f"    BAD t{ti} thick={thick:.4f} area={area:.4f} "
                  f"{'SOLID' if thick >= args.tol else 'thin'}")


if __name__ == "__main__":
    main()
