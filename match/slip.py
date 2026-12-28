#!/usr/bin/env python3
"""slip.py RUN [A B]: how far block B moves relative to block A it is stacked on (once per second)."""
import csv,math,sys
A,B=(sys.argv[2:4] if len(sys.argv)>3 else ('earth_01','earth_02'));R={};o={}
for r in csv.DictReader(open(sys.argv[1]+'/poses.csv')):R.setdefault(r['t'],{})[r['name']]=[float(r[k]) for k in 'xyz']
for t,v in R.items():
    if A in v and B in v:o.setdefault(int(float(t)),(round(math.dist(v[A][:2],v[B][:2]),3),round(v[B][2]-v[A][2],2),round(v[A][2],2)))
print('t: (offset, height difference, lower z)');print(' '.join(f'{t}:{x}' for t,x in o.items()))
