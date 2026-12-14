#!/usr/bin/env python3
"""s147-п.1a: EXACTPAIR dump analysis — the discriminating features table.

Parses EXACTPAIR lines (fid, vi, vj, E, d, tol, ratio, step_i, step_j,
both positions) and builds the feature distribution per class to design
the ring/hinge discriminator.
"""
import re
from collections import defaultdict

PAIR = re.compile(
    r"EXACTPAIR fid=(\d+) vi=(\d+) vj=(\d+) E=(\d+) d=([0-9.e+-]+) tol=([0-9.e+-]+) "
    r"ratio=([0-9.]+) step_i=([0-9.e+-]+) step_j=([0-9.e+-]+)"
)


def load(path):
    rows = []
    with open(path, errors="replace") as fh:
        for line in fh:
            m = PAIR.search(line)
            if m:
                rows.append(dict(
                    fid=int(m.group(1)), vi=int(m.group(2)), vj=int(m.group(3)),
                    E=int(m.group(4)), d=float(m.group(5)), tol=float(m.group(6)),
                    ratio=float(m.group(7)), step_i=float(m.group(8)),
                    step_j=float(m.group(9)),
                ))
    # de-dup re-merge copies (same fid+vi+vj+E)
    seen = set()
    uniq = []
    for r in rows:
        key = (r["fid"], r["vi"], r["vj"], r["E"])
        if key not in seen:
            seen.add(key)
            uniq.append(r)
    return uniq


def report(tag, path):
    rows = load(path)
    print(f"\n===== {tag}: {len(rows)} unique pairs =====")
    by_fid = defaultdict(list)
    for r in rows:
        by_fid[r["fid"]].append(r)
    # global feature ranges
    ratios = sorted(r["ratio"] for r in rows)
    tols = sorted(set(round(r["tol"], 9) for r in rows))
    print(f"tol values in file: {tols}")
    print(f"ratio d/tol: min={ratios[0]:.4f} p25={ratios[len(ratios)//4]:.4f} med={ratios[len(ratios)//2]:.4f} p75={ratios[3*len(ratios)//4]:.4f} max={ratios[-1]:.4f}")
    # step structure: step_i vs step_j vs d
    import statistics
    rsteps = sorted(r["step_j"] / r["step_i"] for r in rows if r["step_i"] != float("inf"))
    print(f"step_j/step_i: min={rsteps[0]:.3f} med={rsteps[len(rsteps)//2]:.3f} max={rsteps[-1]:.3f}")
    d_over_step = sorted(r["d"] / r["step_i"] for r in rows if r["step_i"] != float("inf"))
    print(f"d/step_i:    min={d_over_step[0]:.3f} med={d_over_step[len(d_over_step)//2]:.3f} max={d_over_step[-1]:.3f}")
    d_over_tol = sorted(r["d"] for r in rows)
    print(f"d absolute:  min={d_over_tol[0]:.3e} med={d_over_tol[len(d_over_tol)//2]:.3e} max={d_over_tol[-1]:.3e}")
    # per-face unique pair counts
    cnt = defaultdict(set)
    for r in rows:
        cnt[r["fid"]].add((r["vi"], r["vj"]))
    fc = sorted((len(s) for s in cnt.values()), reverse=True)
    print(f"per-face unique pairs: {fc[:15]}{'...' if len(fc) > 15 else ''} ({len(fc)} faces)")
    # sample rows
    print("sample:")
    for r in rows[:5]:
        print(f"  fid={r['fid']} d={r['d']:.3e} tol={r['tol']:.3e} ratio={r['ratio']:.3f} step_i={r['step_i']:.4e} step_j={r['step_j']:.4e}")


if __name__ == "__main__":
    report("drill default (SUPPRESS)", "/tmp/s147_drill_pairs.err")
    report("compr default (SUPPRESS)", "/tmp/s147_compr_pairs.err")
    report("Spit default (SUPPRESS)", "/tmp/s147_spit_pairs.err")
    report("trans @0.50 (KEEP)", "/tmp/s147_trans50_pairs.err")
    report("trans @0.25 (KEEP)", "/tmp/s147_trans25_pairs.err")
