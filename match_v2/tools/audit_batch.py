"""Audits a batch of matches:  python3 tools/audit_batch.py loat10
Besides the score: robots standing still > 25 s with work left, missed grips, failed columns, tip-overs, largest column misalignment when gripping."""
import glob
import json
import os
import re
import sys
import numpy as np

L = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'output', sys.argv[1])
for D in sorted(glob.glob(L + '/*/')):
    txt = ''.join(open(f, errors='ignore').read() for f in glob.glob(D + 'red.log') + glob.glob(D + 'blue.log') + glob.glob(D + 'referee.log'))
    dem = lambda s: len(re.findall(s, txt))
    e = [np.hypot(int(a), int(b)) for a, b in re.findall(r'SEEN column at grip .*? true error \(([-+]\d+) ([-+]\d+)\)', txt)]
    print(os.path.basename(D[:-1]), '| missed', dem('missed Sky|missed Earth|missed ball'), '| failed', dem(r'failed \(top'), '| tipped', dem('TIPPED OVER'), '| long wait', dem('BR did not come|taking it anyway'), '| max grip error %.0f mm' % max(e, default=0))
    for r in ('TR_red', 'BR_red', 'TR_blue', 'BR_blue'):
        F = sorted(glob.glob(D + f'robot_{r}_*.npz'))
        last = t0 = None
        for f in [*F, None]:
            if f:
                z = np.load(f)
                t, p = float(z['t']), z['p'][:2]
            if last is None or f is None or np.hypot(*(p - last)) > 0.12:
                if last is not None and t - t0 > 25:
                    print('     %s stood still %.0f s at (%.2f %.2f), Gazebo time %.0f-%.0f' % (r, t - t0, *last, t0, t))
                last, t0 = p, t
