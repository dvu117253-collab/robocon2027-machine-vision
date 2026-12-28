#!/bin/bash
# Tests only the Mustika ball handover, many times:  bash cong_cu/thu_bong.sh NAME red blue red ...
cd "$(dirname "$(readlink -f "$0")")/.." || exit 1
L=$PWD/ket_qua/$1; shift; mkdir -p "$L"; n=0
for d in "$@"; do
  n=$((n + 1)); T=$L/$(printf '%02d' $n)_$d; mkdir -p "$T"
  for i in {1..30}; do pgrep -f 'gz sim' > /dev/null || break; sleep 1; done
  FORCE=1 PLAN=M GIAY=${GIAY:-40} DANH_GIA=$T RA=$T KHONG_CUA_SO=1 WATCH=1 timeout -s TERM 300 bash chay.sh $d > "$T/chay.log" 2>&1
  echo "$d | $(grep -a 'MUSTIKA\|ROI BONG' "$T/trongtai.log" | tr '\n' ' ' | cut -c1-120) | $(grep -aho 'bong trong tay lech.*\|bong tut.*' "$T/$d.log" | cut -c1-75 | tr '\n' ';')" | tee -a "$L/tong_ket.txt"
done
