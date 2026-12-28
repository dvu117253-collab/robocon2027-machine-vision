"""make_video.py FOLDER OUT.mp4 : cuts match.mp4 from 2 s before the start of the match and overlays the clock and scores (score.txt)."""
import os
import sys
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from record import FPS, mo  # noqa: E402

d, out = sys.argv[1:3]
END, TRUOC, SAU = 180.0, 2.0, 4.0
t0 = float(open(f'{d}/match.txt').read())
R = np.array([list(map(float, q.split())) for q in open(f'{d}/score.txt') if len(q.split()) == 4])      # simulation time, match time, red, blue
bat_dau = R[0, 0] - R[0, 1]
F = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 40)
kho = {}


def chu(t, mau):
    """Text with a black outline (supports accents), cached to avoid redrawing every frame."""
    if (t, mau) not in kho:
        w = int(F.getlength(t)) + 12
        a = Image.new('RGBA', (w, 58), (0, 0, 0, 0))
        ImageDraw.Draw(a).text((6, 4), t, font=F, fill=(*mau, 255), stroke_width=3, stroke_fill=(0, 0, 0, 255))
        kho[t, mau] = np.array(a)
    return kho[t, mau]


def dan(I, a, x):
    h, w = a.shape[:2]
    k = a[:, :, 3:] / 255.0
    I[10:10 + h, x:x + w] = (I[10:10 + h, x:x + w] * (1 - k) + a[:, :, 2::-1] * k).astype(np.uint8)


c = cv2.VideoCapture(f'{d}/match.mp4')
W, H = int(c.get(3)), int(c.get(4))
v, i, n = mo(out, W, H, 24), 0, 0
while True:
    ok, I = c.read()
    if not ok:
        break
    t = t0 + i / FPS
    i += 1
    m = t - bat_dau
    if m < -TRUOC:
        continue
    if m > R[-1, 1] + SAU:
        break
    q = R[max(int(np.searchsorted(R[:, 0], t, 'right')) - 1, 0)] if m >= 0 else (0, 0, 0, 0)
    con = max(0, int(np.ceil(END - max(m, 0.0))))
    het = m >= min(END, R[-1, 1])
    dan(I, chu('RED %d' % q[2], (255, 96, 96)), 60)
    a = chu('TIME UP' if het else '%d:%02d' % (con // 60, con % 60), (255, 255, 255))
    dan(I, a, (W - a.shape[1]) // 2)
    a = chu('BLUE %d' % q[3], (96, 176, 255))
    dan(I, a, W - 60 - a.shape[1])
    v.write(I)
    n += 1
v.release()
print('%s: %.1f s, %d frames' % (out, n / FPS, n))
