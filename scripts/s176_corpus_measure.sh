#!/usr/bin/env bash
# s176 corpus measurement — full corpus in a given env leg (the s145/s175
# pattern). The STARVED-RIM BAND GRID legs (DRAPPER_TORUS_STARVED_BAND).
#
# Legs used by the s176 gates:
#   scripts/s176_corpus_measure.sh off            # env hygiene, no assignments
#   scripts/s176_corpus_measure.sh tsb_default DRAPPER_TORUS_STARVED_BAND=1
#   scripts/s176_corpus_measure.sh v1  DRAPPER_EDGE_SPAN_BUDGET=1
#   scripts/s176_corpus_measure.sh v1tsb DRAPPER_EDGE_SPAN_BUDGET=1 DRAPPER_TORUS_STARVED_BAND=1
#
# Env hygiene first (the s172 "strict env -i" lesson): every DRAPPER_*
# variable is unset, then the leg assignments are applied — a stale
# opt-in from the calling shell must never leak into a leg.
#
# Produces forensics/s176/<tag>.* artifacts: allfiles (default LOD /
# 0.50 / 0.25), census (fold_face_probe full output + sorted pairs +
# REAL totals + md5) for 10 corpus files, WT-BREP counts for 6 files.
set -u
cd /home/z/my-project/3Draper
TAG="${1:?tag required}"
shift
OUT=forensics/s176
mkdir -p "$OUT"

# ── env hygiene: strict leg isolation ─────────────────────────────────
while IFS='=' read -r var _rest; do
  case "$var" in
    DRAPPER_*) unset "$var" || true ;;
  esac
done < <(env)
for a in "$@"; do export "$a"; done
echo "LEG=$TAG env-assignments=[$*]"

echo "=== allfiles (default LOD) leg=$TAG ==="
./target/release/all_files_test 2>/dev/null | tee "$OUT/${TAG}.allfiles"

echo "=== allfiles LOD 0.50 ==="
./target/release/all_files_test --lod 0.50 2>/dev/null | tee "$OUT/${TAG}.lod50"

echo "=== allfiles LOD 0.25 ==="
./target/release/all_files_test --lod 0.25 2>/dev/null | tee "$OUT/${TAG}.lod25"

echo "=== census (fold_face_probe): REAL totals + sorted-pairs md5 ==="
for f in test/Zentralstaender.stp test/drill_top.stp test/compressor-13920_top.stp \
         test/as1-oc-214.stp test/transmission_top.stp test/brick_thin_round.stp \
         test/brick_thin.stp test/brick_thin_hole.stp \
         test/8394-121_Spit-Fire.STEP test/8500-02_Vulcan.STEP; do
  name=$(basename "$f"); name=${name%.stp}; name=${name%.STEP}
  ./target/release/fold_face_probe "$f" > "$OUT/${TAG}.${name}.census" 2> "$OUT/${TAG}.${name}.census.err" || true
  grep -E "^--- " "$OUT/${TAG}.${name}.census" | sort > "$OUT/${TAG}.${name}.pairs"
  real=$(grep -oE "[0-9]+ real\)" "$OUT/${TAG}.${name}.census" | awk '{s+=$1} END {print s+0}')
  md5=$(md5sum "$OUT/${TAG}.${name}.pairs" | cut -d' ' -f1)
  echo "census $name real=$real pairs_md5=$md5"
done

echo "=== WT-BREP counts (watertight_check) ==="
for f in test/transmission_top.stp test/8394-121_Spit-Fire.STEP test/8500-02_Vulcan.STEP \
         test/drill_top.stp test/compressor-13920_top.stp test/Zentralstaender.stp; do
  name=$(basename "$f"); name=${name%.stp}; name=${name%.STEP}
  ./target/release/watertight_check "$f" > "$OUT/${TAG}.${name}.wt" 2>/dev/null || true
  wt=$(grep -c "WATERTIGHT" "$OUT/${TAG}.${name}.wt" || true)
  nwt=$(grep -ci "not watertight" "$OUT/${TAG}.${name}.wt" || true)
  echo "wt $name watertight_lines=$wt not_wt_lines=$nwt"
done
echo "DONE leg=$TAG"
