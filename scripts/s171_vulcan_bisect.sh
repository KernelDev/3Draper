#!/bin/bash
# s171 forensics runner — Vulcan 10203 f1418/f1420 hinge-cascade bisection.
# Literal paths, separate steps, <=2 heavy procs at once (s170 lesson-4).
# Usage: scripts/s171_vulcan_bisect.sh <phase> [args]
#   phases: census | stages | ids | trace <fid> [...] | all
# NOTE: DRAPPER_TRACE_MERGE_FID / DRAPPER_DUMP_MERGE_FID compare against
# the INTERNAL face_id (triangle_face_ids), NOT the STEP face id — get
# the mapping from the `ids` phase (.facemap) first.
set -u
cd /home/z/my-project/3Draper
PROBE=target/release/fold_face_probe
FILE=test/8500-02_Vulcan.STEP
OUT=/tmp/s171
mkdir -p "$OUT/off" "$OUT/carve" "$OUT/objs"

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

run_ids () {
  # internal face_id -> step_face_id map (both legs; carve may differ)
  DRAPPER_DUMP_FINAL_OBJS="$OUT/objs" \
    "$PROBE" "$FILE" 14 > /dev/null 2>&1
  DRAPPER_DUMP_FINAL_OBJS="$OUT/objs" \
    DRAPPER_CDT_NEEDLE_CARVE=1 DRAPPER_CDT_POST_FLIP=1 \
    "$PROBE" "$FILE" 14 > /dev/null 2>&1
  echo "--- facemap lines for step faces 1418/1420/1083:"
  for f in "$OUT/objs"/*.facemap; do
    echo "[$f]"
    awk '$4==1418 || $4==1420 || $4==1083' "$f"
  done
}

run_carvelog () {
  # which faces of the BREP got carved (DRAPPER_CDT_DEBUG census)
  DRAPPER_CDT_DEBUG=1 \
    DRAPPER_CDT_NEEDLE_CARVE=1 DRAPPER_CDT_POST_FLIP=1 \
    "$PROBE" "$FILE" 14 > /dev/null 2>"$OUT/carvelog.err"
  echo "--- carved faces (needle_carve>0):"
  grep "CDT_DEBUG" "$OUT/carvelog.err" | grep -v "needle_carve=0"
}

run_trace () {
  # args: internal face ids (from run_ids)
  for fid in "$@"; do
    DRAPPER_TRACE_MERGE_FID="$fid" \
      "$PROBE" "$FILE" 14 > /dev/null 2>"$OUT/off_trace${fid}.err"
    DRAPPER_TRACE_MERGE_FID="$fid" \
      DRAPPER_CDT_NEEDLE_CARVE=1 DRAPPER_CDT_POST_FLIP=1 \
      "$PROBE" "$FILE" 14 > /dev/null 2>"$OUT/carve_trace${fid}.err"
  done
  wc -l "$OUT"/off_trace*.err "$OUT"/carve_trace*.err
}

case "$phase" in
  census)  run_census ;;
  stages)  run_stages ;;
  ids)     run_ids ;;
  carvelog) run_carvelog ;;
  trace)   shift; run_trace "$@" ;;
  all)     run_census; run_stages; run_ids; run_carvelog ;;
esac
