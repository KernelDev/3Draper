#!/usr/bin/env python3
"""s135-п.1: parse brick_thin_round.stp BREP topology.
Map: ADVANCED_FACE -> loop EDGE_CURVE ids; EDGE_CURVE -> owning faces.
Then for a chosen face pair, list shared edges + curve types."""
import re, sys
from collections import defaultdict

data = open('/home/z/my-project/3Draper/test/brick_thin_round.stp').read()
# entity refs like #123
ent = {}
for m in re.finditer(r'#(\d+)\s*=\s*([A-Z_0-9]+)\s*\(([^;]*)\)\s*;', data):
    ent[int(m.group(1))] = (m.group(2), m.group(3))

def refs(s):
    return [int(x) for x in re.findall(r'#(\d+)', s)]

face_edges = {}   # step_face_id -> list of edge_curve ids (in loop order)
edge_curves = {}  # ec_id -> type
edge_faces = defaultdict(set)
for fid, (t, args) in ent.items():
    if t != 'ADVANCED_FACE':
        continue
    ecs = []
    for r in refs(args):
        rt, ra = ent.get(r, ('', ''))
        if rt == 'FACE_OUTER_BOUND' or rt == 'FACE_BOUND':
            for r2 in refs(ra):
                t2, a2 = ent.get(r2, ('', ''))
                if t2 == 'EDGE_LOOP':
                    for r3 in refs(a2):
                        t3, a3 = ent.get(r3, ('', ''))
                        if t3 == 'ORIENTED_EDGE':
                            for r4 in refs(a3):
                                t4, a4 = ent.get(r4, ('', ''))
                                if t4 == 'EDGE_CURVE':
                                    ecs.append(r4)
    face_edges[fid] = ecs
    for ec in ecs:
        edge_faces[ec].add(fid)
        t4, a4 = ent[ec]
        rr = refs(a4)
        gname = ent[rr[2]][0] if len(rr) > 2 and rr[2] in ent else '?'
        edge_curves[ec] = gname

print(f"faces: {len(face_edges)}, edge_curves: {len(edge_curves)}")
shared = {e: fs for e, fs in edge_faces.items() if len(fs) == 2}
print(f"edges shared by exactly 2 faces: {len(shared)}; 1-face: {sum(1 for fs in edge_faces.values() if len(fs)==1)}; >2: {sum(1 for fs in edge_faces.values() if len(fs)>2)}")

# map STEP face id -> our internal face id? The internal f7 has step=844 (from FACEMESH hdr).
# Internal face numbering = order of extraction; step ids are what we have.
for pair_arg in sys.argv[1:]:
    a, b = (int(x) for x in pair_arg.split(':'))
    common = sorted(set(face_edges.get(a, [])) & set(face_edges.get(b, [])))
    print(f"\nfaces step#{a} x step#{b}: shared EDGE_CURVEs = {[(e, edge_curves.get(e)) for e in common]}")

# global: shared CIRCLE edges by type pair
if not sys.argv[1:]:
    print("\nshared-edge curve types:")
    tc = defaultdict(int)
    for e, fs in shared.items():
        tc[edge_curves.get(e, '?')] += 1
    for t, n in sorted(tc.items(), key=lambda x: -x[1]):
        print(f"  {t}: {n}")
