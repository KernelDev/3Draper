#!/usr/bin/env python3
"""s155-p.1 BOOT split attribution — the +4 bnd edges of the ON leg.

Finds the boundary edges present in the ON final BOOT mesh but not in the
OFF final (position-keyed), maps them back to the pairs that were SPLIT by
bornfold (in OFF the pair is still shared), and classifies each such pair
with the census taxonomy (traversal / angle / apex side / heights /
containment) in BOTH legs.
"""
import math
from collections import defaultdict

ON = "/home/z/my-project/scripts/s155_stages/ON/stages_lod50/brep7617_09_after_v5_n64.tsv"
OFF = "/home/z/my-project/scripts/s155_stages/OFF/stages_lod50/brep7617_09_after_v5_n64.tsv"
ON05 = "/home/z/my-project/scripts/s155_stages/ON/stages_lod50/brep7617_05_after_windfix_n61.tsv"
OFF05 = "/home/z/my-project/scripts/s155_stages/OFF/stages_lod50/brep7617_05_after_windfix_n61.tsv"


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


def boundary_edges(V, T):
    ec = defaultdict(int)
    for a, b, c in T:
        for u, v in ((a, b), (b, c), (c, a)):
            ec[(min(u, v), max(u, v))] += 1
    return {e for e, c in ec.items() if c == 1}


def poskey(V, e, prec=6):
    pa, pb = V[e[0]], V[e[1]]
    ka = tuple(round(x, prec) for x in pa)
    kb = tuple(round(x, prec) for x in pb)
    return (min(ka, kb), max(ka, kb))


def main():
    Von, Ton, Fon = load(ON)
    Voff, Toff, Foff = load(OFF)
    Von5, Ton5, Fon5 = load(ON05)
    Voff5, Toff5, Foff5 = load(OFF05)

    bon = boundary_edges(Von, Ton)
    boff = boundary_edges(Voff, Toff)
    kon = {poskey(Von, e): e for e in bon}
    koff = {poskey(Voff, e): e for e in boff}
    on_only = set(kon) - set(koff)
    off_only = set(koff) - set(kon)
    print(f"ON bnd={len(bon)} OFF bnd={len(boff)}")
    print(f"position-unique ON bnd: {len(on_only)}; OFF-only: {len(off_only)}")
    for k in sorted(on_only):
        e = kon[k]
        pa, pb = Von[e[0]], Von[e[1]]
        print(f"  ON-only bnd edge {k}: len={norm(sub(pb, pa)):.4f}")

    # For each ON-only boundary edge, find the OFF pair that shares the same
    # segment (the pre-split pair) and classify it.
    print("\n== classification of the pre-split pairs (in the OFF final mesh) ==")
    emap_off = defaultdict(list)
    for ti, t in enumerate(Toff):
        for u, v in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            emap_off[(min(u, v), max(u, v))].append((ti, u, v))

    for k in sorted(on_only):
        seg = k
        # find the OFF edge whose BOTH endpoints match the segment positions
        matches = [e for e in boff if poskey(Voff, e, 5) == seg]
        pairs_found = []
        # the OFF pair shares the segment: one triangle on each side; find by
        # scanning OFF triangles for an edge with these endpoint positions
        pt_a, pt_b = seg[0], seg[1]
        cand = defaultdict(list)
        for ti, t in enumerate(Toff):
            for u, v in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
                ku = tuple(round(x, 5) for x in Voff[u])
                kv = tuple(round(x, 5) for x in Voff[v])
                key = (min(ku, kv), max(ku, kv))
                if key == seg:
                    cand[key].append((ti, u, v))
        if not cand:
            print(f"  seg {seg}: NO OFF pair (position drift > 1e-5)")
            continue
        owners = cand[seg]
        print(f"  seg {seg}: {len(owners)} OFF owner(s)")
        for ti, u, v in owners:
            t = Toff[ti]
            print(f"    tri {ti} fid={Foff[ti]} directed=({u},{v})")

    # Same for the OFF-only edges (splits OFF did that ON didn't) — sanity
    if off_only:
        print("\n== OFF-only bnd edges (splits in OFF not in ON) ==")
        for k in sorted(off_only):
            e = koff[k]
            pa, pb = Voff[e[0]], Voff[e[1]]
            print(f"  OFF-only bnd edge {k}: len={norm(sub(pb, pa)):.4f}")

    # Classify the pair under each ON-only segment in the OFF mesh:
    # the two triangles that in OFF share the segment (usage 2, cross-face)
    print("\n== pair classification under ON-only segments (OFF mesh) ==")
    for seg in sorted(on_only):
        pt_a, pt_b = seg
        owners = []
        for ti, t in enumerate(Toff):
            for u, v in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
                ku = tuple(round(x, 5) for x in Voff[u])
                kv = tuple(round(x, 5) for x in Voff[v])
                key = (min(ku, kv), max(ku, kv))
                if key == seg:
                    owners.append((ti, u, v))
                    break
        if len(owners) != 2:
            print(f"  seg {seg}: owners={len(owners)} (expected 2) — skip")
            continue
        (t0, a0, b0), (t1, a1, b1) = owners
        consistent = (a0 == b1) and (b0 == a1)
        same_trav = (a0 == a1) and (b0 == b1)

        def normal(V, t):
            n = cross(sub(V[t[1]], V[t[0]]), sub(V[t[2]], V[t[0]]))
            l = norm(n)
            return (n[0] / l, n[1] / l, n[2] / l) if l > 1e-30 else None

        n0, n1 = normal(Voff, Toff[t0]), normal(Voff, Toff[t1])
        ang = math.degrees(math.acos(max(-1.0, min(1.0, dot(n0, n1))))) \
            if n0 and n1 else float("nan")
        # apexes: the third vertex of each tri
        ea, eb = Toff[t0][0], None
        # find shared vertices
        shared = set(Toff[t0]) & set(Toff[t1])
        if len(shared) != 2:
            print(f"  seg {seg}: shared={len(shared)} — skip")
            continue
        ea, eb = sorted(shared)
        ap0 = [x for x in Toff[t0] if x not in (ea, eb)][0]
        ap1 = [x for x in Toff[t1] if x not in (ea, eb)][0]
        pa, pb = Voff[ea], Voff[eb]
        e = sub(pb, pa)
        el = norm(e)
        s0 = cross(e, sub(Voff[ap0], pa))
        s1 = cross(e, sub(Voff[ap1], pa))
        same_side = dot(s0, s1) > 0
        h0, h1 = norm(s0) / el, norm(s1) / el

        def bary(V, t, q):
            a, b, c = V[t[0]], V[t[1]], V[t[2]]
            ab, ac, ap = sub(b, a), sub(c, a), sub(q, a)
            d00, d01, d11 = dot(ab, ab), dot(ab, ac), dot(ac, ac)
            d20, d21 = dot(ap, ab), dot(ap, ac)
            den = d00 * d11 - d01 * d01
            if abs(den) < 1e-30:
                return None
            u = (d11 * d20 - d01 * d21) / den
            v = (d00 * d21 - d01 * d20) / den
            w = 1.0 - u - v
            return (u, v, w)

        def reps(V, t):
            a, b, c = V[t[0]], V[t[1]], V[t[2]]
            yield tuple((a[i] + b[i] + c[i]) / 3.0 for i in range(3))
            for (uu, vv, ww) in ((0.25, 0.25, 0.5), (0.5, 0.25, 0.25), (0.25, 0.5, 0.25)):
                yield tuple(a[i] * uu + b[i] * vv + c[i] * ww for i in range(3))

        overlap = False
        for (ta, tb) in ((Toff[t0], Toff[t1]), (Toff[t1], Toff[t0])):
            for q in reps(Voff, ta):
                bc = bary(Voff, tb, q)
                if bc and all(x >= -1e-9 for x in bc):
                    overlap = True
                    break
            if overlap:
                break
        a0f, a1f = [x for x in Toff[t0] if x in (ea, eb)] and None, None
        # areas
        def area(V, t):
            return 0.5 * norm(cross(sub(V[t[1]], V[t[0]]), sub(V[t[2]], V[t[0]])))
        ar0, ar1 = area(Voff, Toff[t0]), area(Voff, Toff[t1])
        print(f"  seg {seg}")
        print(f"    fids=({Foff[t0]},{Foff[t1]}) consistent(opp-trav)={consistent} "
              f"same_trav={same_trav} ang={ang:.2f} same_side={same_side}")
        print(f"    h=({h0:.4g},{h1:.4g}) areas=({ar0:.4g},{ar1:.4g}) "
              f"overlap={overlap} -> {'REAL-FOLD' if (overlap and min(h0,h1)>=0.0043) else ('PHANTOM' if not overlap else 'REAL(subtol?)')}")


if __name__ == "__main__":
    main()
