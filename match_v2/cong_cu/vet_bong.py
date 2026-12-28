"""How many mm the ball is off the centre of the BR fingers over time:  python3 cong_cu/vet_bong.py LOG.log"""
import re, sys
o = None
for l in open(sys.argv[1], errors='replace'):
    t = re.search(r'  T([\d.]+) (\S+)', l); m = re.search(r'mustika_01|ka_01', l)
    if not t or not m:
        continue
    sl = float(re.search(r'sl (-?[\d.]+)', l)[1]); li = float(re.search(r'li (-?[\d.]+)', l)[1])
    f = re.search(r' f (-?[\d.]+) (-?[\d.]+)', l)
    q = [float(v) for v in re.search(r'ka_01 tien (-?[\d.]+) ngang (-?[\d.]+) cao (-?[\d.]+)', l).groups()]
    e = (1000 * (q[0] - .1 - sl), 1000 * q[1], 1000 * (q[2] - .21 - li))
    if max(map(abs, e)) < 160 and (o is None or max(abs(a - b) for a, b in zip(e, o)) > 4):
        print('T%s x%s lech %+.0f %+.0f %+.0f ngon %s %s' % (t[1], t[2], *e, f[1], f[2])); o = e
