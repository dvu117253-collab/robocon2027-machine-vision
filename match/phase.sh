#!/usr/bin/env bash
# Phase test: phase.sh SECONDS CAM t1 t2 ... ; MATCH_TR / MATCH_BR set the start poses.
cd "$(dirname "$0")/.."; sec=$1; cam=$2; shift 2
timeout -s INT 340 ./run.sh match --headless --seconds $sec 2>&1 | sed -n '/real-time/p;/ERROR/p;/transfer_p/,$p' | tr -d '\n '; echo
d=$(ls -td runs/*match* | head -1); python3 match/diag.py $d; grep -h Traceback -A15 $d/tr.log $d/br.log | tail -15; python3 match/show.py $d ${OUT:-/tmp/m.png} $cam "$@"
