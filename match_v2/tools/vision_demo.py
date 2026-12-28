#!/usr/bin/env python3
"""Presentation video of the image processing, step by step, made from data recorded by record_camera.py. It calls the same functions of
camera.py as the robots do, on the raw images.
Usage: vision_demo.py RECORD_DIR OUT.mp4 [--lang en|vi] [--robot TR] [--from S] [--to S] (match seconds)   --still S: also save one image"""
import argparse
import bisect
import glob
import json
import math
import os
import sys
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../src/robocon2027_robots'))
from robocon2027_robots import camera
from robocon2027_robots.locate import Rz, tilt

a = argparse.ArgumentParser()
a.add_argument('dir'); a.add_argument('out'); a.add_argument('--lang', default='en', choices=('en', 'vi')); a.add_argument('--robot', default='TR')
a.add_argument('--from', dest='t0', type=float, default=57); a.add_argument('--to', dest='t1', type=float, default=130); a.add_argument('--still', type=float)
a = a.parse_args()
VI = a.lang == 'vi'
L = lambda en, vi: vi if VI else en
TIT = [L('1. Camera image', '1. Ảnh camera màu'), L('2. HSV threshold + open / close', '2. Lọc màu HSV + mở / đóng'), L('3. Block faces projected into the image', '3. Chiếu mặt khối vào ảnh'),
       L('4. Homography + centroids', '4. Nắn phối cảnh + so trọng tâm'), L('5. Voting over several images', '5. Bỏ phiếu qua nhiều ảnh'), L('6. Result', '6. Kết quả')]
EXP = [L('An ordinary colour camera, 640 x 480, no depth image.', 'Camera màu thường 640 × 480, không có ảnh độ sâu.'),
       L('Gaussian blur, HSV colour space, red / blue / yellow thresholds, then remove specks and fill holes.', 'Làm mờ Gauss, đổi sang HSV, lấy ngưỡng đỏ / xanh / vàng, rồi xóa điểm lẻ và lấp lỗ nhỏ.'),
       L('The LiDAR says where each block is; its face corners are projected into the image.', 'LiDAR cho biết khối nằm ở đâu; 4 góc mặt khối được chiếu vào ảnh.'),
       L('Each face is warped to a square front view; the arrow goes from the blue centroid to the red one.', 'Mỗi mặt được nắn thành hình vuông nhìn thẳng; mũi tên nối trọng tâm xanh tới trọng tâm đỏ.'),
       L('A direction is accepted with at least 3 votes and twice as many as the runner-up.', 'Chỉ nhận một hướng khi có ít nhất 3 phiếu và gấp đôi hướng đứng thứ hai.'),
       L('The robot now knows the red side of each Sky Block, so it knows which way to flip it.', 'Robot biết nửa đỏ của từng khối Sky quay về đâu, nên biết phải lật chiều nào.')]
FD = '/usr/share/fonts/truetype/dejavu/DejaVuSans'
FT = {k: ImageFont.truetype(FD + ('-Bold' if k[1] else '') + '.ttf', k[0]) for k in ((14, 0), (16, 0), (18, 1), (20, 0), (26, 1))}
RED, BLUE, YEL, GRN, GRAY, BG = (235, 60, 60), (70, 120, 245), (240, 215, 50), (110, 240, 120), (150, 155, 165), (24, 27, 33)
PW, PH, X, Y = 600, 450, [20, 660, 1300], [92, 592]              # 6 panels in a 1920 x 1080 frame

# ---------- data ----------
D = a.dir + '/'
pose = [json.loads(q) for q in open(D + a.robot + '_pose.jsonl') if q.endswith(']\n')]
per = [json.loads(q) for q in open(D + a.robot + '_percept.jsonl') if q.endswith('}\n')]
clk = [json.loads(q) for q in open(D + 'clock.jsonl') if q.endswith(']\n')]
clk = [q for q in clk if q[0] > 0 and q[1] > 0]
if clk:                                                          # simulation time of the start signal (image time - match clock)
    OFF = float(np.median([q[0] - q[1] for q in clk]))
else:                                                            # clock not recorded: first time the robot moved
    OFF = next(q[0] for q in pose if math.hypot(q[1] - pose[0][1], q[2] - pose[0][2]) > 0.01)
TP, TC = [q[0] for q in pose], [q['t'] for q in per]


def near(T, t):
    i = bisect.bisect(T, t)
    return min((j for j in (i - 1, i) if 0 <= j < len(T)), key=lambda j: abs(T[j] - t))


def process(I, t, votes):
    """The same chain as Vision.image. Returns masks and the list of (cell, kind, face corners, reading)."""
    M = camera.segment(I)
    p, c = pose[near(TP, t)], per[near(TC, t)]
    if abs(p[0] - t) > 0.03 or abs(c['t'] - t) > 0.2:
        return M, [], None
    x, y, z, w = p[4:]
    view = camera.View(Rz(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))) @ tilt(x, y, z, w), np.array(p[1:4]))
    F = []
    for n, q in c['cells'].items():
        full, cx, cy, yaw, top = q[:5]
        d = math.hypot(cx - view.O[0], cy - view.O[1])
        if not full:
            votes.pop(n, None)
        elif n[0] == 'K' and abs(top - 0.2) < 0.01 and d < 2.6:
            r, Q = camera.sky_top(M, view, cx, cy, yaw, top)
            if r:
                v = votes.setdefault(n, {}); v[r] = v.get(r, 0) + 1
            if Q is not None:
                F.append((n, 'sky', Q, r, d))
        elif n[0] in 'LC' and d < 4.5:
            F += towers(M, view, n, cx, cy, yaw, top, d)
    ball = c['ball'] and [b for b in camera.balls(M, view) if np.linalg.norm(b[0] - c['ball'][:3]) < 0.6]
    return M, sorted(F, key=lambda f: f[4]), (ball[0], view) if ball else None


from robocon2027_robots.vision import make_cells                 # noqa: E402  (floor height of the tower cells)
BASE = {c.name: c.base for c in make_cells(1)}


def towers(M, view, n, x, y, yaw, top, d):
    F, b = [], BASE[n]
    if top < b + 0.65:
        return F
    r, Q = camera.column(M, view, x, y, yaw, b + 0.03, b + 0.67)
    if r:
        F.append((n, 'column', Q, r, d))
    if top >= b + 0.85:
        r, Q = camera.sky_side(M, view, x, y, yaw, top)
        if r:
            F.append((n, 'side', Q, r, d))
    return F


# ---------- drawing ----------
def paint(M):
    m = np.full((camera.H, camera.W, 3), 30, np.uint8)
    for k, c in (('red', RED), ('blue', BLUE), ('yellow', YEL)):
        m[M[k] > 0] = c
    return m


def panel(img, i, A, on):
    d = ImageDraw.Draw(img)
    x, y = X[i % 3], Y[i // 3]
    d.text((x, y - 28), TIT[i], font=FT[18, 1], fill=(255, 255, 255) if on else (80, 84, 92))
    if on and A is not None:
        img.paste(Image.fromarray(cv2.resize(A, (PW, PH), interpolation=cv2.INTER_AREA)), (x, y))
    else:
        d.rectangle((x, y, x + PW, y + PH), fill=(34, 38, 46))
    return d, x, y


def arrow(r):
    return {(1, 0): '+x', (-1, 0): '-x', (0, 1): '+y', (0, -1): '-y'}[tuple(r)]


def decided(v):
    s = sorted(v.items(), key=lambda q: -q[1])
    return s[0][0] if s and s[0][1] >= 3 and (len(s) < 2 or s[0][1] >= 2 * s[1][1]) else None


def frame(I, t, votes, res, step=6, note=None):
    """One 1920 x 1080 frame. step: how many panels are shown (introduction)."""
    M, F, ball = res
    img = Image.new('RGB', (1920, 1080), BG)
    d = ImageDraw.Draw(img)
    d.text((20, 14), L(f'What robot {a.robot} sees', f'Robot {a.robot} xử lý ảnh'), font=FT[26, 1], fill=(255, 255, 255))
    d.text((1900, 18), L('match time %.1f s', 'giây %.1f của trận') % (t - OFF), font=FT[20, 0], fill=GRAY, anchor='ra')
    if note:
        d.text((960, 20), note, font=FT[20, 0], fill=YEL, anchor='ma')
    m = paint(M)
    panel(img, 0, I, step >= 1); panel(img, 1, m, step >= 2)
    # 3: projected faces
    P = I.copy()
    for n, k, Q, r, _ in F:
        q = np.int32(np.round(Q))
        cv2.polylines(P, [q], True, (0, 0, 0), 4, cv2.LINE_AA); cv2.polylines(P, [q], True, (255, 255, 255) if k == 'sky' else (255, 190, 120), 2, cv2.LINE_AA)
    panel(img, 2, P, step >= 3)
    # 4: rectified faces of the nearest blocks
    dr, x, y = panel(img, 3, None, step >= 4)
    S = [f for f in F if f[1] in ('sky', 'side')][:6]
    if step >= 4:
        if not S:
            dr.text((x + PW / 2, y + PH / 2), L('no two-colour face in view', 'không có mặt khối hai màu trong ảnh'), font=FT[16, 0], fill=GRAY, anchor='mm')
        for i, (n, k, Q, r, _) in enumerate(S):
            u, v = x + 24 + 192 * (i % 3), y + 14 + 218 * (i // 3)
            H = cv2.getPerspectiveTransform(np.float32(Q), np.float32([[0, 0], [168, 0], [168, 168], [0, 168]]))
            J = cv2.warpPerspective(m, H, (168, 168))
            if r:
                C = [np.array(np.nonzero(camera.rectify(M[c], Q))).mean(1)[::-1] * 168 / camera.N for c in ('blue', 'red')]
                cv2.arrowedLine(J, *[tuple(int(e) for e in c) for c in C], (255, 255, 255), 4, cv2.LINE_AA, tipLength=0.25)
            img.paste(Image.fromarray(J), (u, v))
            dr.rectangle((u - 1, v - 1, u + 168, v + 168), outline=GRN if r else GRAY, width=2)
            s = n + ': ' + ((L('red ', 'đỏ ') + arrow(r)) if k == 'sky' and r else L('red up', 'đỏ ở trên') if k == 'side' and r == 1 else L('blue up', 'xanh ở trên') if r else L('unclear, skipped', 'không rõ, bỏ qua'))
            dr.text((u, v + 173), s, font=FT[16, 0], fill=GRN if r else GRAY)
    # 5: votes
    dr, x, y = panel(img, 4, None, step >= 5)
    if step >= 5:
        V = sorted(votes.items())[:12]
        if not V:
            dr.text((x + PW / 2, y + PH / 2), L('no Sky Block in the storage read yet', 'chưa đọc khối Sky nào trong kho'), font=FT[16, 0], fill=GRAY, anchor='mm')
        top = max([10] + [max(v.values()) for _, v in V])
        for i, (n, v) in enumerate(V):
            w, h = decided(v), y + 12 + 36 * i
            dr.text((x + 14, h + 4), n, font=FT[16, 0], fill=(255, 255, 255))
            u = x + 70
            for r, c in sorted(v.items(), key=lambda q: -q[1]):
                b = max(14, int(330 * c / max(top, sum(v.values()))))
                dr.rectangle((u, h + 2, u + b, h + 24), fill=(60, 150, 80) if r == w else (92, 97, 108)); u += b + 3
            s = sorted(v.items(), key=lambda q: -q[1])
            dr.text((x + 425, h + 4), ', '.join(f'{arrow(r)}: {c}' for r, c in s[:2]), font=FT[16, 0], fill=GRN if w else GRAY)
    # 6: result on the image
    R = I.copy()
    lab = []
    for n, k, Q, r, _ in F:
        q = np.int32(np.round(Q)); w = decided(votes.get(n, {})) if k == 'sky' else r
        if not w:
            continue
        c = GRN if k == 'sky' else (255, 120, 120) if r == 1 else (120, 170, 255)
        cv2.polylines(R, [q], True, (0, 0, 0), 5, cv2.LINE_AA); cv2.polylines(R, [q], True, c, 2, cv2.LINE_AA)
        if k == 'sky':
            g = Q.mean(0); e = {(1, 0): (Q[1] + Q[2]) / 2, (-1, 0): (Q[0] + Q[3]) / 2, (0, 1): (Q[2] + Q[3]) / 2, (0, -1): (Q[0] + Q[1]) / 2}[tuple(w)]
            cv2.arrowedLine(R, tuple(int(o) for o in g), tuple(int(o) for o in g + 0.85 * (e - g)), (255, 255, 255), 2, cv2.LINE_AA, tipLength=0.35)
        else:
            T = {'column': L('column ', 'cột '), 'side': 'Sky '}[k] + (L('red', 'đỏ') if r == 1 else L('blue', 'xanh'))
            lab.append((Q[:, 0].min() if k == 'column' else Q[:, 0].max() + 4, Q[:, 1].max() + 3 if k == 'column' else Q[:, 1].min() - 2, T, c))
    if ball:
        (p, (u, v, r)), view = ball
        cv2.circle(R, (int(u), int(v)), int(r) + 3, YEL, 2, cv2.LINE_AA)
        lab.append((u - r, v - r - 24, 'Mustika %.1f m' % np.linalg.norm(p - view.O), YEL))
    dr, x, y = panel(img, 5, R, step >= 6)
    if step >= 6:
        for u, v, T, c in lab:
            q = (x + min(max(u, 2), 540) * PW / camera.W, y + min(max(v, 2), 455) * PH / camera.H)
            dr.text(q, T, font=FT[14, 0], fill=c, stroke_width=2, stroke_fill=(0, 0, 0))
    return img


# ---------- video ----------
files = [(float(f[-11:-4]), f) for f in sorted(glob.glob(D + a.robot + '_*.png'))]
files = [q for q in files if a.t0 <= q[0] - OFF <= a.t1]
assert files, 'no images in this time range'
load = lambda f: cv2.imread(f)[:, :, ::-1].copy()
seen, votes, best, agree = [], {}, None, {True: 0, False: 0}
for t, f in files:                                               # first pass: process everything, find the clearest image for the introduction
    I = load(f); r = process(I, t, votes)
    v = {k: dict(q) for k, q in votes.items()}
    seen.append((t, f, r, v))
    for n, q in per[near(TC, t)]['cells'].items():               # cross-check with what the robot itself decided during the match
        w = decided(v.get(n, {}))
        if w and q[10]:
            agree[tuple(q[10]) == tuple(w)] += 1
    K = [cv2.contourArea(np.float32(q[2])) for q in r[1] if q[1] == 'sky' and q[3] and decided(v.get(q[0], {}))]
    s = (sum(K) if len(K) >= 4 else 0, t)                        # many blocks, seen large
    best = max(best or (s, len(seen) - 1), (s, len(seen) - 1))
FPS = 10
W = cv2.VideoWriter('appsrc ! videoconvert ! video/x-raw,format=I420 ! x264enc pass=quant quantizer=20 speed-preset=veryfast key-int-max=50 ! '
                    f'video/x-h264,profile=high ! h264parse ! mp4mux faststart=true ! filesink location="{a.out}"', cv2.CAP_GSTREAMER, 0, FPS, (1920, 1080))
assert W.isOpened(), 'cannot open the video writer (is gstreamer1.0-plugins-ugly missing?)'
put = lambda im, n: [W.write(np.array(im)[:, :, ::-1]) for _ in range(n)]
t, f, r, v = seen[best[1]]
for s in range(1, 7):
    im = frame(load(f), t, v, r, s); d = ImageDraw.Draw(im)
    d.rectangle((0, 1046, 1920, 1080), fill=(44, 50, 62)); d.text((960, 1063), EXP[s - 1], font=FT[20, 0], fill=(255, 255, 255), anchor='mm')
    put(im, 5 * FPS)
im.save(os.path.splitext(a.out)[0] + '_steps.png')
for t, f, r, v in seen:                                          # 5 images per second in match time -> 2 video frames each = real match speed
    im = frame(load(f), t, v, r)
    if a.still and abs(t - OFF - a.still) < 0.11:
        im.save(os.path.splitext(a.out)[0] + '_still.png')
    put(im, 2)
W.release()
print(f'{len(seen)} images, intro at {seen[best[1]][0] - OFF:.1f} s; same decision as the robot: {agree[True]}, different: {agree[False]}; {a.out}')
