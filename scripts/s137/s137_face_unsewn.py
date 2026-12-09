#!/usr/bin/env python3
"""s137-п.1: атрибуция несшитых рёбер BREP#1088 по per-face дампам.

Per-face меши (DRAPPER_DUMP_FACE_MESH) эмитятся ДО merge/weld, но вершины
общих рёбер обязаны быть БИТ-идентичны (edge cache, один step_id).
Скрипт:
  1. собирает все рёбра всех граней (по битам координат концов);
  2. находит рёбра, принадлежащие ровно одной грани (несшитые кандидаты);
  3. группирует их по парам граней (по координатной близости концов);
  4. сравнивает 0.15 vs 1.0.
"""
import sys, os, glob, re
from collections import defaultdict

def load_faces(dirname):
    """Вернуть {face_label: [(v0,v1,bits0,bits1), ...]} — рёбра по битам."""
    faces = {}
    for path in sorted(glob.glob(os.path.join(dirname, "mesh_*_a*.txt"))):
        m = re.match(r"mesh_(brep\d+_f\d+_\w+)_a\d+\.txt", os.path.basename(path))
        if not m:
            continue
        label = m.group(1)
        if label in faces:      # повторный dump (retry) — первый уже есть
            continue
        verts = {}
        tris = []
        with open(path) as fh:
            for line in fh:
                if line.startswith("v "):
                    parts = line.split()
                    vi = int(parts[1])
                    # бит-точность: строки напечатаны с 9 знаками после точки —
                    # используем напечатанное значение как ключ (float от строки)
                    verts[vi] = (float(parts[2]), float(parts[3]), float(parts[4]))
                elif line.startswith("t "):
                    parts = line.split()
                    tris.append((int(parts[2]), int(parts[3]), int(parts[4])))
        edges = set()
        for a, b, c in tris:
            for u, v in ((a, b), (b, c), (c, a)):
                key = tuple(sorted((verts[u], verts[v])))
                edges.add(key)
        faces[label] = (verts, tris, edges)
    return faces

def analyze(dirname):
    faces = load_faces(dirname)
    # рёберный цензус: ребро -> множество граней
    edge_owners = defaultdict(set)
    for label, (_, _, edges) in faces.items():
        for e in edges:
            edge_owners[e].add(label)
    unsown = [e for e, owners in edge_owners.items() if len(owners) == 1]
    # связка несшитых рёбер по владельцам
    per_face = defaultdict(int)
    for e in unsown:
        for lbl in edge_owners[e]:
            per_face[lbl] += 1
    # near-пары: несшитое ребро vs несшитое ребро другой грани с близкими концами
    by_face = defaultdict(list)
    for e in unsown:
        for lbl in edge_owners[e]:
            by_face[lbl].append(e)
    pair_hits = defaultdict(int)
    pair_dist = {}
    labels = sorted(by_face)
    for i in range(len(labels)):
        for j in range(i + 1, len(labels)):
            la, lb = labels[i], labels[j]
            for e1 in by_face[la]:
                for e2 in by_face[lb]:
                    # близость: концы e1 против концов e2 (min по перестановкам)
                    d = min(
                        max(dist3(e1[0], e2[0]), dist3(e1[1], e2[1])),
                        max(dist3(e1[0], e2[1]), dist3(e1[1], e2[0])),
                    )
                    if d < 0.3:
                        pair_hits[(la, lb)] += 1
                        pair_dist[(la, lb)] = min(pair_dist.get((la, lb), 9e9), d)
    return faces, unsown, per_face, pair_hits, pair_dist

def dist3(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2) ** 0.5

for name, dirname in (("LOD 0.15", "/tmp/zent_faces_015"), ("LOD 1.00", "/tmp/zent_faces_100")):
    faces, unsown, per_face, pair_hits, pair_dist = analyze(dirname)
    total = sum(len(e) for _, _, e in [faces[l] for l in faces])
    print(f"== {name}: {len(faces)} faces, {total} edges total, {len(unsown)} UNSEWN (owned by exactly 1 face)")
    for lbl, n in sorted(per_face.items(), key=lambda kv: -kv[1])[:12]:
        print(f"   {lbl}: {n} unsown")
    print("   -- near-pairs (d<0.3):")
    for (la, lb), n in sorted(pair_hits.items(), key=lambda kv: -kv[1])[:12]:
        print(f"   {la} x {lb}: {n} pairs, min_d={pair_dist[(la, lb)]:.3e}")
