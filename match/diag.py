"""Print estimate vs truth for events of a match run."""
import csv,json,sys,math
d=sys.argv[1];P={}
for r in csv.DictReader(open(d+'/poses.csv')):P.setdefault(r['name'],[]).append([float(r[k]) for k in('t','x','y','z','yaw')])
for f,n in(('tr','robot1'),('br','robot2')):
    for l in open(f'{d}/{f}.jsonl'):
        e=json.loads(l);q=min(P[n],key=lambda p:abs(p[0]-e['t']));x={k:v for k,v in e.items() if k not in('t','text','pose','z')};print(f"{e['t']:6.1f} {n} {e['text'][:70]:70s} est {e['pose']} true {[round(v,3) for v in q[1:]]} {x}")
