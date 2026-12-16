#!/usr/bin/env bash
# s153 corpus measurement — full corpus in a given env leg.
# Usage: scripts/s153_corpus_measure.sh <tag> [extra env assignments...]
# Produces scripts/s153_corpus/<tag>.out (stdout) + per-file artifacts.
set -u
cd /home/z/my-project/3Draper
TAG="${1:?tag required}"
shift
OUT=/home/z/my-project/scripts/s153_corpus
mkdir -p "$OUT"

# Extra env leg assignments (e.g. DRAPPER_SPHERE_ANNULUS_FAN=0)
for a in "$@"; do export "$a"; done

echo "=== allfiles (default LOD) leg=$TAG env=[$*] ==="
./target/release/all_files_test 2>/dev/null | tee "$OUT/${TAG}.allfiles"

echo
echo "=== allfiles LOD 0.50 ==="
./target/release/all_files_test --lod 0.50 2>/dev/null | tee "$OUT/${TAG}.lod50"

echo
echo "=== allfiles LOD 0.25 ==="
./target/release/all_files_test --lod 0.25 2>/dev/null | tee "$OUT/${TAG}.lod25"

echo
echo "=== census REAL totals (fold_face_probe) ==="
for f in test/Zentralstaender.stp test/drill_top.stp test/compressor-13920_top.stp \
         test/as1-oc-214.stp test/transmission_top.stp test/brick_thin_round.stp \
         test/brick_thin.stp test/brick_thin_hole.stp; do
  name=$(basename "$f" .stp)
  ./target/release/fold_face_probe "$f" > "$OUT/${TAG}.${name}.census" 2> "$OUT/${TAG}.${name}.census.err" || true
  real=$(grep -E "^--- " "$OUT/${TAG}.${name}.census" | sort | tee "$OUT/${TAG}.${name}.pairs" \
    | awk -F'[ ,]' '{for(i=1;i<=NF;i++) if($i=="real)") {gsub(/\)/,"",$(i-1)); s+=$(i-1)}} END {print s}')
  md5=$(md5sum "$OUT/${TAG}.${name}.pairs" | cut -d' ' -f1)
  echo "census $name real=$real pairs_md5=$md5"
done

echo
echo "=== WT-BREP counts (watertight_check) ==="
for f in test/transmission_top.stp test/8394-121_Spit-Fire.STEP test/8500-02_Vulcan.STEP \
         test/drill_top.stp test/compressor-13920_top.stp test/Zentralstaender.stp; do
  name=$(basename "$f" .stp); name=${name%.STEP}
  ./target/release/watertight_check "$f" > "$OUT/${TAG}.${name}.wt" 2>/dev/null || true
  wt=$(grep -c "WATERTIGHT" "$OUT/${TAG}.${name}.wt" || true)
  nwt=$(grep -ci "not watertight" "$OUT/${TAG}.${name}.wt" || true)
  echo "wt $name watertight_lines=$wt not_wt_lines=$nwt"
done

echo
echo "=== s140_face_census (trans) ==="
./target/release/s140_face_census test/transmission_top.stp --top 8 | tee "$OUT/${TAG}.s140_census"

echo
echo "=== s144_face_bnd TRANS_HOUSING (brep 34620) ==="
./target/release/s144_face_bnd test/transmission_top.stp 34620 | tee "$OUT/${TAG}.s144_face_bnd"

echo "DONE leg=$TAG"
