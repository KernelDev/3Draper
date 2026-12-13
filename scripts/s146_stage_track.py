#!/usr/bin/env python3
"""s146 stage-chain tracker: follow the screw-57938 rim chain (arc STEP#57783,
world seg (-3.5689,20.4991,12.66)..(-3.5229,20.4999,12.66), z=12.66) through
the post-loop pipeline stages dumped by DRAPPER_DUMP_STAGE_TRIS."""
import sys, os

STAGE_DIR = sys.argv[1] if len(sys.argv) > 1 else "/tmp/s146stages"
# rim region: the f11<->f16 arc (lower edge of the hex plane) — LOCAL coords
# (stage dumps are pre-instance-transform): arc STEP#57783
# (-1.000,0.000,-1.500) -> (-0.866,-0.866,-1.500)
REGION = dict(x=(-1.01, -0.85), y=(-0.90, 0.05), z=(-1.501, -1.499))

def load(path):
    # dump line formats:
    #   v\t<idx>\t<x>\t<y>\t<z>
    #   t\t<ti>\t<fid>\t<v0>\t<v1>\t<v2>
    verts, tris = {}, []
    for line in open(path):
        p = line.rstrip("\n").split("\t")
        if p[0] == "v":
            verts[int(p[1])] = tuple(float(p[i]) for i in (2, 3, 4))
        elif p[0] == "t":
            ti, fid = int(p[1]), int(p[2])
            tris.append((int(p[3]), int(p[4]), int(p[5]), fid, ti))
    return verts, tris

def in_region(v):
    return (REGION["x"][0] <= v[0] <= REGION["x"][1]
            and REGION["y"][0] <= v[1] <= REGION["y"][1]
            and REGION["z"][0] <= v[2] <= REGION["z"][1])

files = sorted(f for f in os.listdir(STAGE_DIR)
                if f.endswith(".tsv") and int(f.rsplit("_n", 1)[1][:-4]) < 8)
print("stage                                  verts_total  rim_verts  rim_fids")
for f in files:
    verts, tris = load(os.path.join(STAGE_DIR, f))
    # vertex -> fids
    v2f = {}
    for (a, b, c, fid, ti) in tris:
        for v in (a, b, c):
            v2f.setdefault(v, set()).add(fid)
    rim = {i: v for i, v in verts.items() if in_region(v)}
    fids = {}
    for i in rim:
        for fid in v2f.get(i, ("orphan",)):
            fids.setdefault(fid, 0)
            fids[fid] += 1
    stage = f.split("brep57938_")[1].replace(".tsv", "")
    print(f"{stage:<40}{len(verts):>8}  {len(rim):>9}  {dict(sorted(fids.items()))}")

# detailed: print rim vertices of the FIRST and LAST stage sorted by x
first, last = files[0], files[-1]
for name in (first, last):
    verts, tris = load(os.path.join(STAGE_DIR, name))
    v2f = {}
    for (a, b, c, fid, ti) in tris:
        for v in (a, b, c):
            v2f.setdefault(v, set()).add(fid)
    print(f"\n=== {name} rim vertices (x-sorted) ===")
    rim = sorted((v, i) for i, v in verts.items() if in_region(v))
    for v, i in rim:
        fids = sorted(v2f.get(i, {"orphan"}))
        print(f"  v{i:>4} ({v[0]:+.5f},{v[1]:+.5f},{v[2]:+.5f})  fids={fids}")
