"""thoi_gian.py LOG_FOLDER team : completion time of each part of a match (reads blue.log/red.log and trongtai.log written by chay_thu.sh)."""
import re, sys
d, c = sys.argv[1:3]
rd = lambda f: [(float(m[1]), m[2].strip()) for l in open(f'{d}/{f}', errors='ignore') if (m := re.search(r'\[ *(\d+\.\d+)\] (.*)', l))]
J, R = rd('trongtai.log'), rd(f'{c}.log')
T = [(t, s) for t, s in J if s.startswith(c) and 'THAP HOAN CHINH' in s]
last = lambda L, k: next((t for t, s in reversed(L) if k in s), None)
first = lambda L, k: next((t for t, s in L if k in s), None)
print('Thap xong:', ', '.join('%d) %s %.1f' % (i + 1, s.split()[1], t) for i, (t, s) in enumerate(T)))
print('Duoc phep lay bong:', first(J, f'{c}: MANDATE'))
print('TR giao xong khoi cho thap:', first(R, 'XONG KE HOACH') if first(R, 'XONG KE HOACH') else first(R, 'di lay bong'))
for n, L, k in (('TR lay duoc bong', R, 'da lay Mustika'), ('BR giu bong', R, 'BR da giu'), ('BR tha bong vao tru giua', R, 'da tha Mustika'), ('Trong tai cong nhan bong', J, 'MUSTIKA trong tru')):
    print(f'{n}:', first(L, k))
for t, s in R:
    if 'da xep cot thua' in s or 'da xep Sky thua' in s or 'XONG VIEC' in s:
        print('Hop thua: %.1f %s' % (t, s.split(' (lo')[0]))
print('Het gio:', next((s for t, s in J if s.startswith('HET GIO')), None))
print('Con lai:', next((s for t, s in J if 'HOP CON LAI' in s), None))
