#!/usr/bin/env python3
"""Compare the camera's readings with the true positions in Gazebo.  python3 evaluate_camera.py FOLDER [FOLDER ...]"""
import bisect, glob, json, math, sys
import numpy as np


def main():
    S = {}
    def add(k, ok): S.setdefault(k, []).append(ok)
    E = []
    for d in sys.argv[1:]:
        T = [json.loads(l) for l in open(d + '/truth.jsonl')]
        tt = [q[0] for q in T]
        for f in glob.glob(d + '/*_reads.jsonl'):
            R = [json.loads(l) for l in open(f)]
            m_team = -1 if 'blue' in f.split('/')[-1] else 1             # cell names are in the own-team frame: blue mirrors x
            for kind, name, t, w, dist in R:
                i = bisect.bisect(tt, t)
                if i == 0 or i >= len(T) or T[i][0] - T[i - 1][0] > 0.5:
                    continue
                a, b = T[i - 1][1], T[i][1]
                if kind == 'B':
                    m = [k for k in a if k.startswith('mustika')]
                    if m:
                        E.append((dist, min(math.dist(name, a[k][:3]) for k in m)))
                    continue
                sky = {k: v for k, v in a.items() if len(v) > 3 and k in b and math.dist(v[:3], b[k][:3]) < 0.004}
                if kind == 'K':
                    c, r = int(name[1]), int(name[2])
                    x, y = -0.4 + 0.2 * c, -4.65 + 0.2 * r
                    q = [v for v in sky.values() if math.hypot(v[0] - x, v[1] - y) < 0.12 and v[2] < 0.15]
                    if len(q) != 1:
                        continue
                    v = q[0][3:5]
                    if max(map(abs, v)) < 0.94:                       # block rotated more than 20 degrees: 'direction along the field axis' is no longer meaningful
                        continue
                    add('Sky in storage, direction of red half', None if w is None else w[int(abs(v[1]) > abs(v[0]))] * v[int(abs(v[1]) > abs(v[0]))] > 0)
                else:
                    from_xy = {'L2S': (-1.25, -1.25), 'L2N': (-1.25, 1.25), 'L2S2': (1.25, -1.25), 'L2N2': (1.25, 1.25), 'L1S': (-2.71, -2.71), 'L1N': (-2.71, 2.71), 'C_S': (0, -2.71), 'C_N': (0, 2.71)}[name]
                    q = [v for v in sky.values() if abs(v[0] - m_team * from_xy[0]) < 0.2 and abs(v[1] - from_xy[1]) < 0.2 and v[2] > 1.2 and abs(v[5]) > 0.95]
                    if len(q) == 1:
                        add('Sky on tower, upper colour', None if w == 0 else w * q[0][5] > 0)
    out = {}
    for k, v in S.items():
        r = [q for q in v if q is not None]
        out[k] = dict(images=len(v), read=len(r), correct=sum(r), accuracy=round(sum(r) / max(len(r), 1), 4))
    if E:
        e = np.array([q[1] for q in E]); d = np.array([q[0] for q in E])
        out['Mustika ball, camera only'] = dict(detections=len(e), median_error_m=round(float(np.median(e)), 3), p90_error_m=round(float(np.percentile(e, 90)), 3), farthest_m=round(float(d.max()), 2))
    print(json.dumps(out, ensure_ascii=False, indent=1))


main()
