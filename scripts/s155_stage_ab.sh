#!/usr/bin/env bash
# s155-p.1 audit — trans @0.50 ON vs OFF legs: stage TSVs + FLAP_DEBUG.
# Produces /home/z/my-project/scripts/s155_stages/{ON,OFF}/...
set -u
cd /home/z/my-project/3Draper
BASE=/home/z/my-project/scripts/s155_stages
mkdir -p "$BASE/ON" "$BASE/OFF"

for leg in ON OFF; do
  D="$BASE/$leg"
  rm -rf "$D"/*
  if [ "$leg" = OFF ]; then
    export DRAPPER_WINDING_TANGENT_GUARD=0 DRAPPER_FLAP_CONTAINMENT=0
  else
    unset DRAPPER_WINDING_TANGENT_GUARD DRAPPER_FLAP_CONTAINMENT
  fi
  export DRAPPER_DUMP_STAGE_TRIS="$D/stages_lod50"
  ./target/release/all_files_test --single test/transmission_top.stp --lod 0.50 \
    > "$D/lod50.result" 2> "$D/lod50.flapdebug"
  export DRAPPER_DUMP_STAGE_TRIS="$D/stages_default"
  ./target/release/all_files_test --single test/transmission_top.stp \
    > "$D/default.result" 2> "$D/default.flapdebug"
  unset DRAPPER_DUMP_STAGE_TRIS
  echo "$leg lod50:  $(cat "$D/lod50.result")"
  echo "$leg default: $(cat "$D/default.result")"
  echo "$leg FLAPRM lod50 count: $(grep -c FLAPRM "$D/lod50.flapdebug" || true)"
  echo "$leg FLAPRM default count: $(grep -c FLAPRM "$D/default.flapdebug" || true)"
done
echo DONE
