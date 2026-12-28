#!/bin/bash
# Summary of one match: bash tools/summary.sh FOLDER
grep -a 'COMPLETE\|MUSTIKA\|VIOLATION\|COLLAPSED\|OFF CENTRE\|TIME UP\|MAX DIMENSIONS\|BLOCK' "$1/referee.log" | cut -c1-420
grep -a 'timeout\|stuck at\|Traceback\|missed \|taking it anyway\|IDLE\|ERROR' "$1"/{red,blue}.log 2>/dev/null | cut -c1-220 | head -20
