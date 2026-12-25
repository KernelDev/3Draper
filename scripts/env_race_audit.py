#!/usr/bin/env python3
"""env_race_audit.py — the s165 env-race class guard.

Audits every tests/*.rs file that mutates process-wide env vars
(set_var/remove_var) for the s137 flake class:

  cargo test runs the tests of ONE file in PARALLEL THREADS of ONE
  process; `std::env::set_var` is process-global. A kill-switch test
  that flips an env var therefore poisons any sibling test whose
  code-under-test READS that var — UNLESS both hold the same static
  lock. The measured consequence (s165, 3/500 direct-binary loops):
  `s137_mismatched_rings_keep_all_cached_seam_points` failed with
  «kept 10 of 22» — bit-exact the legacy outcome — whenever its gate
  read landed inside the negative control's set_var window. The mesh
  code itself was deterministic (2000-run census → one digest;
  tools/src/bin/s137_env_race_probe.rs).

RULE (uniform, robust to implicit readers):
  in any test file that mutates env vars, EVERY #[test] must hold the
  file's shared lock. Single-test files are exempt by construction
  (no sibling to race). Reachability analysis ("does this sibling
  read THIS var?") is FORBIDDEN as a hygiene argument — the s137
  reader was implicit (a gate read inside triangulate), and the
  equal-rings sibling only escaped because the gate short-circuits.

Verdicts:
  RACY   — multi-test file with env mutation where some test does not
           share a lock with every mutating test (either the mutators
           hold no lock at all, or readers are unlocked).
  SAFE   — every test holds a lock shared with all mutators, or the
           file has a single test (noted as by-construction).

Run from the repo root:  python3 scripts/env_race_audit.py
Exit code 1 if any RACY file remains (CI-able).
"""
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
TEST_DIRS = [
    REPO / "crates/draper-mesh/tests",
    REPO / "crates/draper-step/tests",
]

fn_re = re.compile(r"^\s*(?:#\[[^\]]+\]\s*)*fn\s+(\w+)", re.M)
# File-scoped lock statics ONLY (start-of-line `static`): a fn-LOCAL
# `static LOCK: Mutex<()>` is a PRIVATE lock no other test can name —
# the s139 defect — and must not count as shared coverage.
lock_static_re = re.compile(
    r"^static\s+(\w+)\s*:\s*(?:std::sync::)?Mutex<\(\)>", re.M)
lock_take_re = re.compile(r"(\w+)\s*\.\s*lock\(\)")
mut_re = re.compile(r'std::env::(?:set_var|remove_var)\(\s*"([^"]+)"')

def parse_file(path: Path):
    src = path.read_text()
    tests = []  # (name, body)
    for m in re.finditer(r"#\[test\]", src):
        line_start = src.rfind("\n", 0, m.start()) + 1
        line_prefix = src[line_start:m.start()]
        if line_prefix.lstrip().startswith("//"):
            continue  # "#[test]" mentioned inside a doc/comment line
        fn_m = re.search(r"fn\s+(\w+)\s*\(", src[m.end():])
        if not fn_m:
            continue
        name = fn_m.group(1)
        start = m.end() + fn_m.end()
        nxt = src.find("#[test]", start)
        body = src[start: nxt if nxt != -1 else len(src)]
        tests.append((name, body))
    locks = lock_static_re.findall(src)
    mutated = mut_re.findall(src)
    per_test_locks = {}
    for name, body in tests:
        taken = {l for l in lock_take_re.findall(body) if l in locks}
        per_test_locks[name] = taken
    return tests, locks, mutated, per_test_locks

def main():
    racy, safe = [], []
    for d in TEST_DIRS:
        for path in sorted(d.glob("*.rs")):
            src = path.read_text()
            if "set_var" not in src and "remove_var" not in src:
                continue
            tests, locks, mutated, per_test = parse_file(path)
            if not tests:
                continue
            if len(tests) == 1:
                safe.append((path.name, 1, sorted(set(mutated)),
                             "by-construction (single test)"))
                continue
            mutator_locks = set()
            for name, body in tests:
                if "set_var" in body or "remove_var" in body:
                    mutator_locks |= per_test[name]
            if not mutator_locks:
                racy.append((path, tests, locks, mutated, per_test,
                             "MUTATOR-NO-LOCK"))
                continue
            exposed = [n for n, lk in per_test.items()
                       if not (lk & mutator_locks)]
            if exposed:
                racy.append((path, tests, locks, mutated, per_test,
                             "UNLOCKED-READERS:" + ",".join(sorted(exposed))))
            else:
                safe.append((path.name, len(tests), sorted(set(mutated)),
                             "all tests hold the shared lock"))

    print("=" * 78)
    print(f"RACY FILES: {len(racy)}")
    print("=" * 78)
    for path, tests, locks, mutated, per_test, why in racy:
        print(f"\n{path.relative_to(REPO)}  [{why}]")
        print(f"  tests={len(tests)} locks={locks} mutated={sorted(set(mutated))}")
        for n, lk in per_test.items():
            print(f"    {n}: locks={sorted(lk) if lk else 'NONE'}")
    print("\n" + "=" * 78)
    print(f"SAFE FILES: {len(safe)}")
    print("=" * 78)
    for name, ntests, mutated, why in safe:
        print(f"  {name}: {ntests} tests, vars={mutated} — {why}")

    if racy:
        sys.exit(1)
    print("\nVERDICT: env-race hygiene CLEAN")

if __name__ == "__main__":
    main()
