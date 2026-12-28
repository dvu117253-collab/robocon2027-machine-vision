#!/bin/bash
# Summary of one match: bash cong_cu/tom_tat.sh FOLDER
grep -a 'HOAN CHINH\|MUSTIKA\|VI PHAM\|SAP\|LECH\|HET GIO\|KICH\|HOP' "$1/trongtai.log" | cut -c1-420
grep -a 'timeout\|ket tai\|Traceback\|hut \|van lay\|RANH\|LOI' "$1"/{red,blue}.log 2>/dev/null | cut -c1-220 | head -20
