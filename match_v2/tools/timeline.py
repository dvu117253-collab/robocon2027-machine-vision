"""timeline.py LOG_FOLDER team : completion time of each part of a match (reads blue.log/red.log and referee.log written by run_match.sh)."""
import re, sys
d, c = sys.argv[1:3]
rd = lambda f: [(float(m[1]), m[2].strip()) for l in open(f'{d}/{f}', errors='ignore') if (m := re.search(r'\[ *(\d+\.\d+)\] (.*)', l))]
J, R = rd('referee.log'), rd(f'{c}.log')
T = [(t, s) for t, s in J if s.startswith(c) and 'TOWER COMPLETE' in s]
last = lambda L, k: next((t for t, s in reversed(L) if k in s), None)
first = lambda L, k: next((t for t, s in L if k in s), None)
print('Towers done:', ', '.join('%d) %s %.1f' % (i + 1, s.split()[1], t) for i, (t, s) in enumerate(T)))
print('Allowed to take the ball:', first(J, f'{c}: MANDATE'))
print('TR delivered all tower blocks:', first(R, 'PLAN DONE') if first(R, 'PLAN DONE') else first(R, 'going for the'))
for n, L, k in (('TR took the ball', R, 'took the Mustika'), ('BR holds the ball', R, 'BR holds it'), ('BR released the ball on the centre pole', R, 'released the Mustika'), ('Referee accepted the ball', J, 'MUSTIKA on the')):
    print(f'{n}:', first(L, k))
for t, s in R:
    if 'placed spare column' in s or 'placed spare Sky' in s or 'ALL DONE' in s:
        print('Spare blocks: %.1f %s' % (t, s.split(' (lo')[0]))
print('Time up:', next((s for t, s in J if s.startswith('TIME UP')), None))
print('Left:', next((s for t, s in J if 'BLOCKS LEFT' in s), None))
