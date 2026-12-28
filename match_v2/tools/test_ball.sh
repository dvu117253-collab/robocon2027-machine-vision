#!/bin/bash
# Tests only the Mustika ball handover, many times:  bash tools/test_ball.sh NAME red blue red ...
cd "$(dirname "$(readlink -f "$0")")/.." || exit 1
L=$PWD/output/$1; shift; mkdir -p "$L"; n=0
for d in "$@"; do
  n=$((n + 1)); T=$L/$(printf '%02d' $n)_$d; mkdir -p "$T"
  for i in {1..30}; do pgrep -f 'gz sim' > /dev/null || break; sleep 1; done
  FORCE=1 PLAN=M TIME_LIMIT=${TIME_LIMIT:-40} EVAL_DIR=$T OUT_DIR=$T HEADLESS=1 WATCH=1 timeout -s TERM 300 bash run_match.sh $d > "$T/run.log" 2>&1
  echo "$d | $(grep -a 'MUSTIKA\|BALL DROPPED' "$T/referee.log" | tr '\n' ' ' | cut -c1-120) | $(grep -aho 'ball in hand off by.*\|ball dropped .* mm.*' "$T/$d.log" | cut -c1-75 | tr '\n' ';')" | tee -a "$L/summary.txt"
done
