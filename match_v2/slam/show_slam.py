#!/usr/bin/env python3
"""Figures, map error and video of the SLAM result. Usage: show_slam.py RAW_DIR SLAM_DIR [--video]
The field geometry (field.terrain) is only used here, to check the map."""
import json
import math
import os
import sys
import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from slam import Scans, Rz, ORG, VOX
from robocon2027_robots.field import terrain
from robocon2027_robots.locate import tilt

raw, D = sys.argv[1:3]
Z = {r: np.load(f'{D}/{r}_slam.npz') for r in ('TR', 'BR')}
C = {'TR': '#d9480f', 'BR': '#1c5fb8'}
plt.rcParams.update({'font.size': 10, 'axes.spines.top': False, 'axes.spines.right': False})

# ---------- merged height map ----------
L = Z['TR']['L'] + Z['BR']['L']
occ = L > 1.5                                    # seen at least twice
zc = ORG[2] + (np.arange(occ.shape[2]) + 0.5) * VOX
H = np.where(occ.any(2), zc[occ.shape[2] - 1 - np.argmax(occ[:, :, ::-1], 2)], np.nan)
xs, ys = (ORG[i] + (np.arange(occ.shape[i]) + 0.5) * VOX for i in (0, 1))
G = np.array([[terrain(x, y) if abs(x) < 5.55 and abs(y) < 5.55 else np.nan for y in ys] for x in xs])

# ---------- floor error: upward-facing map points, lowest one in each 10 cm cell, not next to a step (blocks and towers stand on some cells) ----------
P = np.vstack([Z[r]['P'][np.abs(Z[r]['N'][:, 2]) > 0.95] for r in Z])
P = P[(np.abs(P[:, :2]) < 5.9).all(1)]
k = np.floor(P[:, :2] / 0.10).astype(int)
o = np.lexsort((P[:, 2], k[:, 1], k[:, 0]))
_, u = np.unique(k[o, 0] * 1000 + k[o, 1], return_index=True)
F = P[o[u]]
near = np.array([[terrain(x + a, y + b) for a in (-0.08, 0, 0.08) for b in (-0.08, 0, 0.08)] for x, y, _ in F])
flat = near.max(1) - near.min(1) < 0.03
e = np.abs(F[flat, 2] - near[flat, 4])
M = dict(cells=int(flat.sum()), median_mm=round(float(np.median(e)) * 1000, 1), within5cm=round(float((e < 0.05).mean()) * 100, 1), map_points=int(sum(len(Z[r]['P']) for r in Z)))
json.dump(M, open(f'{D}/map.json', 'w'), indent=1)
print(M)

f, A = plt.subplots(1, 2, figsize=(11, 5.0), constrained_layout=True)
for a, h, t in ((A[0], H, 'Map built by SLAM (5 cm voxels)'), (A[1], G, 'Real field without blocks')):
    a.set_facecolor('#ebedf0')
    im = a.imshow(h.T, origin='lower', extent=(xs[0], xs[-1], ys[0], ys[-1]), cmap='viridis', vmin=0, vmax=1.6, interpolation='nearest')
    a.set(title=t, xlabel='x (m)', ylabel='y (m)', xlim=(-6.4, 6.4), ylim=(-6.4, 6.4))
f.colorbar(im, ax=A, shrink=0.85, label='height (m)')
f.savefig(f'{D}/slam_map.png', dpi=170); plt.close(f)

f, A = plt.subplots(1, 2, figsize=(11, 4.6), constrained_layout=True, gridspec_kw={'width_ratios': (1, 1.25)})
A[0].imshow(np.where(np.isnan(G), 0, G).T, origin='lower', extent=(xs[0], xs[-1], ys[0], ys[-1]), cmap='Greys', vmin=-0.3, vmax=3.5)
for r in Z:
    q, c = Z[r]['traj'], Z[r]['cmp']
    q = q[q[:, 0] > 0]
    A[0].plot(c[:, 1], c[:, 2], color='#9aa0a8', lw=3.0, label='true path' if r == 'TR' else None)
    A[0].plot(q[:, 1], q[:, 2], color=C[r], lw=1.0, label=f'{r}, SLAM')
    A[1].semilogy(c[:, 0], np.maximum(c[:, 4], 1e-4) * 1000, color=C[r], lw=0.9, label=f'{r}, SLAM')
    A[1].semilogy(c[:, 0], np.maximum(c[:, 5], 1e-4) * 1000, color=C[r], lw=1.6, ls='--', label=f'{r}, IMU alone')
A[0].set(xlabel='x (m)', ylabel='y (m)', xlim=(-6.2, 1.8), ylim=(-6, 6), title='Path'); A[0].legend(loc='lower right', fontsize=8)
A[1].set(xlabel='match time (s)', ylabel='position error (mm, log scale)', ylim=(0.3, 2e4), title='Position error'); A[1].legend(ncol=2, fontsize=8, loc='upper left'); A[1].grid(alpha=0.3)
f.savefig(f'{D}/slam_traj.png', dpi=170); plt.close(f)
if '--video' not in sys.argv:
    sys.exit()

# ---------- video: the map grows, 3 x match speed ----------
FPS, SP, W0, H0 = 12, 3.0, 1920, 1080
W = cv2.VideoWriter('appsrc ! videoconvert ! video/x-raw,format=I420 ! x264enc pass=quant quantizer=29 speed-preset=veryfast key-int-max=60 ! '
                    f'video/x-h264,profile=high ! h264parse ! mp4mux faststart=true ! filesink location="{D}/slam.mp4"', cv2.CAP_GSTREAMER, 0, float(FPS), (W0, H0))
assert W.isOpened(), 'cannot open the video writer'
cm = (matplotlib.colormaps['viridis'](np.linspace(0, 1, 256))[:, 2::-1] * 255).astype(np.uint8)
RAW = {r: {k: v for k, v in np.load(f'{raw}/{r}.npz').items()} for r in Z}
S = {r: Scans(r) for r in Z}
BGR = {'TR': (60, 130, 255), 'BR': (255, 150, 70)}
txt = lambda I, s, x, y, k=0.7, c=(255, 255, 255), w=1: cv2.putText(I, s, (x, y), cv2.FONT_HERSHEY_SIMPLEX, k, c, w, cv2.LINE_AA)
az, el = math.radians(-62), math.radians(38)
cam = np.array([[-math.sin(az), math.cos(az), 0], [math.sin(el) * -math.cos(az), math.sin(el) * -math.sin(az), math.cos(el)], [math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)]])


def view3(P):                                               # oblique parallel view
    q = P @ cam.T
    return (575 + 70 * q[:, 0]).astype(int), (560 - 70 * q[:, 1]).astype(int), q[:, 2]


def top(P):
    return (1500 + 62 * P[:, 0]).astype(int), (560 - 62 * P[:, 1]).astype(int)


def dots(I, u, v, c, n):
    for a in range(n):
        for b in range(n):
            k = (u + a >= 0) & (u + a < W0) & (v + b >= 0) & (v + b < H0)
            I[v[k] + b, u[k] + a] = c[k] if c.ndim == 2 else c


T1 = min(Z[r]['traj'][-1, 0] for r in Z)
P = np.vstack([Z[r]['P'] for r in Z]); T = np.concatenate([Z[r]['T'] for r in Z])
col = cm[np.clip(P[:, 2] / 1.6 * 255, 0, 255).astype(int)]
u, v, d = view3(P); o = np.argsort(d); u, v, T3, col3 = u[o], v[o], T[o], col[o]
ot = np.argsort(P[:, 2]); ut, vt = top(P[ot]); Tt, colt = T[ot], col[ot]
for n in range(int((T1 + 3) / SP * FPS)):
    t = min(n * SP / FPS, T1)
    I = np.full((H0, W0, 3), (30, 26, 23), np.uint8)
    k = T3 <= t; dots(I, u[k], v[k], col3[k], 2)
    k = Tt <= t; dots(I, ut[k], vt[k], colt[k] // 2 + 25, 2)
    for i, r in enumerate(Z):
        q, c = Z[r]['traj'], Z[r]['cmp']
        j = int(np.argmin(np.abs(q[:, 0] - t))); x = q[j, 1:5]
        m = int(np.argmin(np.abs(RAW[r]['t'] - float(RAW[r]['t0']) - q[j, 0])))
        a, b, ok = S[r].points(RAW[r]['rng'][m], RAW[r]['js'][m]); im = RAW[r]['imu']; w = im[np.searchsorted(im[:, 0], RAW[r]['t'][m]).clip(0, len(im) - 1), 1:5]
        s = a[ok][::3] @ (Rz(x[3]) @ tilt(*w)).T + x[:3]
        e, g, _ = view3(s); dots(I, e, g, np.array([235, 235, 235], np.uint8), 1)
        h = q[(q[:, 0] > 0) & (q[:, 0] <= t)]
        if len(h) > 1:
            cv2.polylines(I, [np.stack(top(h[:, 1:4]), 1).astype(np.int32)], False, BGR[r], 2, cv2.LINE_AA)
            cv2.polylines(I, [np.stack(view3(h[:, 1:4])[:2], 1).astype(np.int32)], False, BGR[r], 1, cv2.LINE_AA)
        co = np.array([[.345, .345, .3], [.345, -.345, .3], [-.345, -.345, .3], [-.345, .345, .3]]) @ Rz(x[3]).T + x[:3]
        for f_ in (lambda z: np.stack(top(z), 1), lambda z: np.stack(view3(z)[:2], 1)):
            cv2.fillPoly(I, [f_(co).astype(np.int32)], BGR[r]); cv2.polylines(I, [f_(co).astype(np.int32)], True, (255, 255, 255), 1, cv2.LINE_AA)
        z = int(np.argmin(np.abs(c[:, 0] - t)))
        txt(I, f'{r}: position error {c[z, 4] * 1000:4.1f} mm   (IMU alone {c[z, 5]:.2f} m)', 1120, 1000 + 34 * i, 0.75, BGR[r], 2)
    txt(I, 'LiDAR-inertial SLAM: map built from scratch, no field drawing', 30, 44, 1.0, (255, 255, 255), 2)
    txt(I, 'match time %5.1f s  (shown at %gx)' % (t, SP), 1420, 44, 0.75)
    txt(I, '3D map so far; white = current scans of both robots', 30, 1000, 0.7, (200, 200, 200)); txt(I, f'{int((T <= t).sum())} map points, colour = height', 30, 1034, 0.7, (200, 200, 200))
    txt(I, 'Top view with the estimated paths', 1120, 110, 0.7, (200, 200, 200))
    W.write(I)
    if n == int(60 / SP * FPS):
        cv2.imwrite(f'{D}/slam_video_frame.jpg', I)
W.release()
