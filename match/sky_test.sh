#!/usr/bin/env bash
# Repeat only "fetch, flip and place the Sky Block" with the Earth pair already standing: sky_test.sh y1 y2 ... (BR start y)
cd "$(dirname "$0")/.."
for y in "$@"; do
  MATCH_SKY5="-3.515,$(python3 -c "print(round(-1.47-.02*(${y#-}*100%4),3))")" MATCH_SKY5_RED=W MATCH_BR=-2.05,$y,3.1416 MATCH_TR=-5.14,-5.17,1.57 timeout -s INT 150 ./run.sh match --headless --seconds 52 >/dev/null 2>&1
  d=$(ls -td runs/*match* | head -1); python3 - $d $y <<'P'
import csv,json,sys
s=json.load(open(sys.argv[1]+'/score.json'));p=[float(r['pitch']) for r in csv.DictReader(open(sys.argv[1]+'/poses.csv')) if r['name']=='sky_06']
br=[json.loads(l) for l in open(sys.argv[1]+'/br.jsonl')]
print(sys.argv[2],'tower',s['tower_points'],{k:v['blocks'] for k,v in s['towers'].items()},'final pitch',p[-1],[(m['t'],m['text'][:45]) for m in br if m['t']>3],flush=True)
P
done
