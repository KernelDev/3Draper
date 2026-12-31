#!/bin/bash
# s171 forensics runner — Vulcan 10203 f1418/f1420 hinge-cascade bisection.
# Literal paths, separate steps, <=2 heavy procs at once (s170 lesson-4).
# Usage: scripts/s171_vulcan_bisect.sh <phase>   (census | stages | trace | all)
set -u
cd /home/z/my-project/3Draper
PROBE=target/release/fold_face_probe
FILE=test/8500-02_Vulcan.STEP
OUT=/tmp/s171
mkdir -p "$OUT/off" "$OUT/carve"

phase="${1:-all}"

run_census () {
  # leg reproduction, single-target brep_idx 14 (NAUO_29530 / BREP#10203)
  "$PROBE" "$FILE" 14 > "$OUT/off_census.txt" 2>"$OUT/off_census.err"
  DRAPPER_CDT_NEEDLE_CARVE=1 DRAPPER_CDT_POST_FLIP=1 \
    "$PROBE" "$FILE" 14 > "$OUT/carve_census.txt" 2>"$OUT/carve_census.err"
  echo "--- carve-leg REAL lines (f1418/f1420):"
  grep -E "faces=\((1418|1420)," "$OUT/carve_census.txt" | grep -v SUBTOL
  echo "--- off-leg f1418/f1420 line count:"
  grep -cE "faces=\((1418|1420)," "$OUT/off_census.txt"
}

run_stages () {
  # stage bisection, both legs, TSV dumps (s135 hook)
  DRAPPER_DUMP_STAGE_TRIS="$OUT/off" \
    "$PROBE" "$FILE" 14 > "$OUT/off_stages.txt" 2>"$OUT/off_stages.err"
  DRAPPER_DUMP_STAGE_TRIS="$OUT/carve" \
    DRAPPER_CDT_NEEDLE_CARVE=1 DRAPPER_CDT_POST_FLIP=1 \
    "$PROBE" "$FILE" 14 > "$OUT/carve_stages.txt" 2>"$OUT/carve_stages.err"
  echo "--- OFF stage files: $(ls "$OUT/off" | wc -l)"
  echo "--- carve stage files: $(ls "$OUT/carve" | wc -l)"
}

run_trace () {
  # MERGETRACE of the plane faces' incoming vertices, both legs
  DRAPPER_SCAN_FACE_FOLDS=1 DRAPPER_TRACE_MERGE_FID=1418 \
    DRAPPER_DUMP_MERGE_FID=1418 \
    "$PROBE" "$FILE" 14 > /dev/null 2>"$OUT/off_trace1418.err"
  DRAPPER_SCAN_FACE_FOLDS=1 DRAPPER_TRACE_MERGE_FID=1418 \
    DRAPPER_DUMP_MERGE_FID=1418 \
    DRAPPER_CDT_NEEDLE_CARVE=1 DRAPPER_CDT_POST_FLIP=1 \
    "$PROBE" "$FILE" 14 > /dev/null 2>"$OUT/carve_trace1418.err"
  DRAPPER_SCAN_FACE_FOLDS=1 DRAPPER_TRACE_MERGE_FID=1420 \
    DRAPPER_DUMP_MERGE_FID=1420 \
    "$PROBE" "$FILE" 14 > /dev/null 2>"$OUT/off_trace1420.err"
  DRAPPER_SCAN_FACE_FOLDS=1 DRAPPER_TRACE_MERGE_FID=1420 \
    DRAPPER_DUMP_MERGE_FID=1420 \
    DRAPPER_CDT_NEEDLE_CARVE=1 DRAPPER_CDT_POST_FLIP=1 \
    "$PROBE" "$FILE" 14 > /dev/null 2>"$OUT/carve_trace1420.err"
  echo "traces done:"
  wc -l "$OUT"/*_trace*.err
}

case "$phase" in
  census) run_census ;;
  stages) run_stages ;;
  trace)  run_trace ;;
  all)    run_census; run_stages; run_trace ;;
esac
