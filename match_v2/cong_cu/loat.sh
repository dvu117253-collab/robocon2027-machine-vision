#!/bin/bash
# Runs several matches one after another (one at a time) and writes a summary table:  bash cong_cu/loat.sh NAME "red" "red" "blue" "red blue"
# HONG_MAX=3: stop early once 3 matches have failed (one team: 1230 points and no violation; two teams: no violation). TOC_DO=0.6: simulate slower than real time
cd "$(dirname "$(readlink -f "$0")")/.." || exit 1
L=$PWD/ket_qua/$1; shift; mkdir -p "$L"; n=0; hong=0
for d in "$@"; do
  n=$((n + 1)); T=$L/$(printf '%02d' $n)_${d// /_}; mkdir -p "$T"
  for i in {1..30}; do pgrep -f 'gz sim' > /dev/null || break; sleep 1; done
  DANH_GIA=$T RA=$T KHONG_CUA_SO=1 WATCH=1 timeout -s TERM 700 bash chay.sh $d > "$T/chay.log" 2>&1
  rm -f "$T"/robot_*.npz.tmp
  echo "$d | $(grep -a 'HET GIO' "$T/trongtai.log" | cut -d: -f2- | cut -c1-330) | $(grep -a 'KICH THUOC' "$T/trongtai.log" | cut -d: -f2-)" >> "$L/tong_ket.txt"
  h=$(grep -a 'HET GIO' "$T/trongtai.log" | head -1); ok=1
  [[ "$h" == *"vi pham []"* ]] || ok=0
  [[ "$d" == *" "* || "$h" == *"$d: 1230 diem"* ]] || ok=0
  [ $ok = 0 ] && hong=$((hong + 1))
  echo "tran $n: $([ $ok = 1 ] && echo DAT || echo HONG) (hong $hong)"
  [ "$hong" -ge "${HONG_MAX:-999}" ] && { echo "dung som: $hong tran hong"; break; }
done
