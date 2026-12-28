#!/bin/bash
# Runs several matches one after another (one at a time) and writes a summary table:  bash tools/batch.sh NAME "red" "red" "blue" "red blue"
# MAX_FAIL=3: stop early once 3 matches have failed (one team: 1230 points and no violation; two teams: no violation). SPEED=0.6: simulate slower than real time
cd "$(dirname "$(readlink -f "$0")")/.." || exit 1
L=$PWD/output/$1; shift; mkdir -p "$L"; n=0; failed=0
for d in "$@"; do
  n=$((n + 1)); T=$L/$(printf '%02d' $n)_${d// /_}; mkdir -p "$T"
  for i in {1..30}; do pgrep -f 'gz sim' > /dev/null || break; sleep 1; done
  EVAL_DIR=$T OUT_DIR=$T HEADLESS=1 WATCH=1 timeout -s TERM 700 bash run_match.sh $d > "$T/run.log" 2>&1
  rm -f "$T"/robot_*.npz.tmp
  echo "$d | $(grep -a 'TIME UP' "$T/referee.log" | cut -d: -f2- | cut -c1-330) | $(grep -a 'MAX DIMENSIONS' "$T/referee.log" | cut -d: -f2-)" >> "$L/summary.txt"
  h=$(grep -a 'TIME UP' "$T/referee.log" | head -1); ok=1
  [[ "$h" == *"violations []"* ]] || ok=0
  [[ "$d" == *" "* || "$h" == *"$d: 1230 points"* ]] || ok=0
  [ $ok = 0 ] && failed=$((failed + 1))
  echo "match $n: $([ $ok = 1 ] && echo PASS || echo FAIL) (failed: $failed)"
  [ "$failed" -ge "${MAX_FAIL:-999}" ] && { echo "stopped early: $failed matches failed"; break; }
done
