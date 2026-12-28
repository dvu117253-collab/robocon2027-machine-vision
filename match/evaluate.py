#!/usr/bin/env python3
"""evaluate.py N: play N full matches one after another and tabulate EVERY one (failures included)."""
import csv,json,statistics as st,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def summary(d):
    s=json.loads((d/'score.json').read_text()) if (d/'score.json').exists() else {}
    say=[(r,json.loads(l)) for r in('tr','br') if (d/f'{r}.jsonl').exists() for l in (d/f'{r}.jsonl').read_text().splitlines()]
    fail=[f'{r.upper()}: {m["text"]}' for r,m in say if m['text'].startswith('FAILED')];sky=[m['t'] for r,m in say if m['text'].startswith('Sky Block placed')]
    return {'run':d.name,'total':s.get('total',0),'transfer':s.get('transfer_points',0),'tower':s.get('tower_points',0),'complete_towers':sum(t['complete'] for t in s.get('towers',{}).values()),'violations':len(s.get('violations',{})),'tower_done_s':sky[0] if sky else '','finished':bool(s) and not s.get('incomplete'),'failure':'; '.join(fail)}
if __name__=='__main__':
    rows=[]
    for i in range(int(sys.argv[1])):
        old=set((ROOT/'runs').glob('*match*'));subprocess.run(['./run.sh','match','--headless'],cwd=ROOT,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=600)
        new=sorted(set((ROOT/'runs').glob('*match*'))-old);rows.append(summary(new[-1]) if new else {'run':'none','total':0,'failure':'did not start'});print(rows[-1],flush=True)
    T=[r['total'] for r in rows];res={'matches':len(T),'mean':round(st.mean(T),1),'median':st.median(T),'min':min(T),'max':max(T),'with_complete_tower':sum(r.get('complete_towers',0)>0 for r in rows),'with_violation':sum(r.get('violations',0)>0 for r in rows),'runs':rows}
    (ROOT/'results/match_evaluation.json').write_text(json.dumps(res,indent=2,ensure_ascii=False)+'\n')
    with (ROOT/'results/match_evaluation.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=list(max(rows,key=len)));w.writeheader();w.writerows(rows)
    print({k:v for k,v in res.items() if k!='runs'})
