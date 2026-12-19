#!/usr/bin/env python3
"""s155-p.1 Hausdorff verdict — the two diverging BREPs at @0.50.

BOOT 7617: ON first (n64) vs OFF first (n64) — expect ~0 (the only diffs
  are clone-splits at identical positions + winding).
HEX_NUT 59948: ON FIRST attempt (n314, 2800 — returned by the gated call)
  vs OFF RETRY (n325, 2824 — accepted by the gated call): the two RETURNED
  meshes; expect deviation within the LOD-0.5 chordal budget.
Also BOOT vs its own default-LOD final (reference), both legs.
"""
import numpy as np

BASE = "/home/z/my-project/scripts/s155_stages"


def load(path):
    verts, tris = [], []
    for line in open(path):
        p = line.rstrip("\n").split("\t")
        if p[0] == "v":
            verts.append((float(p[2]), float(p[3]), float(p[4])))
        elif p[0] == "t":
            tris.append((int(p[3]), int(p[4]), int(p[5])))
    return np.array(verts, dtype=np.float64), np.array(tris, dtype=np.int64)


def sample(V, F, n_target=40_000, seed=42):
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    areas = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    total = areas.sum()
    pts = [V]
    per_tri = np.maximum(1, (areas / total * n_target).astype(int))
    rng = np.random.default_rng(seed)
    for k in range(int(per_tri.max())):
        sel = per_tri > k
        if not sel.any():
            break
        idx = np.nonzero(sel)[0]
        b1, b2 = rng.random((len(idx), 1)), rng.random((len(idx), 1))
        s = np.sqrt(b1)
        w = np.concatenate([1 - s, s * (1 - b2), s * b2], axis=1)
        pts.append(V[F[idx, 0]] * w[:, :1] + V[F[idx, 1]] * w[:, 1:2] + V[F[idx, 2]] * w[:, 2:3])
    return np.concatenate(pts, axis=0)


def dh(P, V, F):
    import trimesh
    mesh = trimesh.Trimesh(vertices=V, faces=F, process=False)
    _, d, _ = trimesh.proximity.closest_point(mesh, P)
    return float(d.max()), float(d.mean())


def compare(name, path_a, path_b, label_a, label_b):
    Va, Fa = load(path_a)
    Vb, Fb = load(path_b)
    Pa = sample(Va, Fa)
    Pb = sample(Vb, Fb)
    d_ab, m_ab = dh(Pa, Vb, Fb)
    d_ba, m_ba = dh(Pb, Va, Fa)
    print(f"{name}: {label_a} ({len(Fa)} tris) <-> {label_b} ({len(Fb)} tris)")
    print(f"  d({label_a}->{label_b}) max={d_ab:.6f} mean={m_ab:.6f}")
    print(f"  d({label_b}->{label_a}) max={d_ba:.6f} mean={m_ba:.6f}")
    return d_ab, d_ba


print("== BOOT 7617 (bnd 20 ON vs 16 OFF, same tri count) ==")
compare("BOOT", f"{BASE}/ON/stages_lod50/brep7617_09_after_v5_n64.tsv",
        f"{BASE}/OFF/stages_lod50/brep7617_09_after_v5_n64.tsv", "ON", "OFF")
print()
print("== BOOT @0.50 legs vs BOOT default-LOD final (reference) ==")
compare("BOOT ON@50 vs default", f"{BASE}/ON/stages_lod50/brep7617_09_after_v5_n64.tsv",
        f"{BASE}/ON/stages_default/brep7617_09_after_v5_n63.tsv", "ON@50", "default")
compare("BOOT OFF@50 vs default", f"{BASE}/OFF/stages_lod50/brep7617_09_after_v5_n64.tsv",
        f"{BASE}/ON/stages_default/brep7617_09_after_v5_n63.tsv", "OFF@50", "default")
print()
print("== HEX_NUT 59948: returned meshes (ON first 2800 vs OFF retry 2824) ==")
compare("HEX_NUT", f"{BASE}/ON/stages_lod50/brep59948_09_after_v5_n314.tsv",
        f"{BASE}/OFF/stages_lod50/brep59948_09_after_v5_n325.tsv", "ON-first", "OFF-retry")
print()
print("== HEX_NUT returned vs own default-LOD final (reference) ==")
compare("HEX_NUT ON@50 vs default", f"{BASE}/ON/stages_lod50/brep59948_09_after_v5_n314.tsv",
        f"{BASE}/ON/stages_default/brep59948_09_after_v5_n257.tsv", "ON@50", "default")
compare("HEX_NUT OFF@50 vs default", f"{BASE}/OFF/stages_lod50/brep59948_09_after_v5_n325.tsv",
        f"{BASE}/ON/stages_default/brep59948_09_after_v5_n257.tsv", "OFF@50", "default")
