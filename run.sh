#!/bin/bash
# Choose the robot version:
#   bash run.sh v1 [--headless]     4-wheel robots, red team
#   bash run.sh v2 [red] [blue]     8-wheel robots (no team given: both teams)
# SPEED=0.6 (default) simulates slower than real time so that the computer can keep up; SPEED=1 is real time.
D=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
export SPEED=${SPEED:-0.6}
v=$1; shift
case $v in
  v1|v2) exec bash "$D/match_$v/run_match.sh" "$@" ;;
  *) sed -n '2,5s/^# \?//p' "$D/run.sh"; exit 1 ;;
esac
