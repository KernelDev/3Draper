#!/usr/bin/env bash
# s166 census: fresh-budget consumption per corpus file (one process per
# file, round-1 numbers = the isolated per-file state).
cd /home/z/my-project/3Draper
for f in test/*.stp test/*.step; do
  [ -f "$f" ] || continue
  target/release/s166_budget_probe --file "$f" 2>/dev/null | head -1
done
