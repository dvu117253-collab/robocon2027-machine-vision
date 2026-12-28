"""Xu ly anh cho camera mau thuong (khong co anh do sau).
Chuoi xu ly: loc nhieu -> HSV -> nguong mau -> mo/dong hinh thai -> duong vien / trong tam vung mau.
Khoi Sky: bien doi phoi canh (homography) mat khoi ve anh vuong nhin thang, roi so trong tam nua do va nua xanh.
Bong Mustika: duong vien mau vang, do tron, khoang cach tinh tu ban kinh da biet.
Thuan OpenCV + numpy, khong phu thuoc ROS nen thu duoc bang anh da ghi."""
import math
import cv2
import numpy as np

W, H, F = 640, 480, 320 / math.tan(0.8)
MOUNT, PITCH = np.array([-0.12, 0.28, 0.66]), 0.20      # vi tri, goc cui cua camera tren than (trung voi urdf)
N = 48                                                  # canh anh mat khoi sau khi nan phang
SQ = np.array([[0, 0], [N, 0], [N, N], [0, N]], np.float32)
KER = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
BALL_R = 0.105


def segment(I):
    """Anh RGB -> mat na do / xanh / vang (0, 255)."""
    hsv = cv2.cvtColor(cv2.GaussianBlur(I, (3, 3), 0), cv2.COLOR_RGB2HSV)
    red = cv2.inRange(hsv, (0, 110, 45), (8, 255, 255)) | cv2.inRange(hsv, (171, 110, 45), (180, 255, 255))      # tay TR mau cam (sac 14) khong lot vao
    out = dict(red=red, blue=cv2.inRange(hsv, (105, 110, 40), (130, 255, 255)), yellow=cv2.inRange(hsv, (22, 110, 60), (36, 255, 255)))
    return {k: cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_OPEN, KER), cv2.MORPH_CLOSE, KER) for k, m in out.items()}


class View:
    """Camera o vi tri p, huong R (than -> san) luc chup: chieu diem san vao anh."""
    def __init__(self, R, p):
        c, s = math.cos(PITCH), math.sin(PITCH)
        self.R, self.O = R @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]), R @ MOUNT + p

    def project(self, P):
        """Diem san (n, 3) -> pixel (n, 2); None neu co diem nam sau camera hoac ra ngoai anh."""
        D = (np.asarray(P, float) - self.O) @ self.R
        if (D[:, 0] < 0.15).any():
            return None
        q = np.column_stack([W / 2 - F * D[:, 1] / D[:, 0], H / 2 - F * D[:, 2] / D[:, 0]])
        return q if (q >= 1).all() and (q[:, 0] <= W - 2).all() and (q[:, 1] <= H - 2).all() else None

    def ray(self, u, v):
        d = self.R @ np.array([1.0, (W / 2 - u) / F, (H / 2 - v) / F])
        return d / np.linalg.norm(d)


def rectify(mask, quad):
    """Nan tu giac quad (4 goc trong anh) ve anh vuong N x N. None neu mat qua nho / qua det."""
    q = np.asarray(quad, np.float32)
    side = np.linalg.norm(q - np.roll(q, -1, 0), axis=1)
    if cv2.contourArea(q) < 60 or side.min() < 4.5:
        return None
    return cv2.warpPerspective(mask, cv2.getPerspectiveTransform(q, SQ), (N, N), flags=cv2.INTER_LINEAR) > 127


def halves(M, quad):
    """Mat khoi hai mau: vector (don vi: canh khoi) tu trong tam nua xanh sang trong tam nua do; None neu khong ro hai nua."""
    r, b = rectify(M['red'], quad), rectify(M['blue'], quad)
    if r is None:
        return None
    m = N // 12                                         # bo vien: lan mau cua khoi ben canh
    r, b = r[m:-m, m:-m], b[m:-m, m:-m]
    fr, fb = r.mean(), b.mean()
    if not (0.25 < fr < 0.70 and 0.25 < fb < 0.70 and fr + fb > 0.70):
        return None
    cr, cb = (np.array([q[1].mean(), q[0].mean()]) for q in (np.nonzero(r), np.nonzero(b)))
    d = (cr - cb) / N
    return d if 0.30 < np.linalg.norm(d) < 0.60 and min(abs(d)) < 0.35 * max(abs(d)) else None


def sky_top(M, view, x, y, yaw, top, h=0.10):
    """Khoi Sky nam ngua hai mau: nua do quay ve huong nao, (+-1, 0) / (0, +-1) theo truc khoi (lech truc san duoi 45 do)."""
    a = (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4
    c, s = math.cos(a), math.sin(a)
    P = [(x + c * u - s * v, y + s * u + c * v, top) for u, v in ((-h, -h), (h, -h), (h, h), (-h, h))]      # truc ngang cua anh nan = u, truc doc = v
    q = view.project(P)
    d = None if q is None else halves(M, q)
    if d is None:
        return None, q
    return ((int(np.sign(d[0])), 0) if abs(d[0]) > abs(d[1]) else (0, int(np.sign(d[1])))), q


def side_face(view, x, y, yaw, z0, z1, h):
    """4 goc (tren trai, tren phai, duoi phai, duoi trai) cua mat dung quay ve camera."""
    f = math.atan2(view.O[1] - y, view.O[0] - x)
    a = round((f - yaw) / (math.pi / 2)) * math.pi / 2 + yaw
    n, t = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    c = np.array([x, y]) + n * h
    return view.project([(*(c + k * t * h), z) for k, z in ((-1, z1), (1, z1), (1, z0), (-1, z0))])


def sky_side(M, view, x, y, yaw, top, h=0.10):
    """Khoi Sky tren dinh thap: +1 mau do ngua len, -1 mau xanh, 0 khong ro."""
    q = side_face(view, x, y, yaw, top - 2 * h, top, h)
    d = None if q is None else halves(M, q)
    return (0 if d is None or abs(d[1]) < abs(d[0]) else -int(np.sign(d[1]))), q


def column(M, view, x, y, yaw, z0, z1, h=0.175):
    """Cot khoi Earth cua doi nao: +1 do, -1 xanh, 0 khong ro (bi che)."""
    q = side_face(view, x, y, yaw, z0, z1, h)
    if q is None:
        return 0, q
    r, b = rectify(M['red'], q), rectify(M['blue'], q)
    if r is None:
        return 0, q
    r, b = r.mean(), b.mean()
    return (1 if r > 0.6 and b < 0.1 else -1 if b > 0.6 and r < 0.1 else 0), q


def balls(M, view):
    """Bong Mustika: [(tam san uoc luong x, y, z), (u, v, r)] cho moi vung vang du tron."""
    out = []
    for c in cv2.findContours(M['yellow'], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        A = cv2.contourArea(c)
        if A < 60:
            continue
        (u, v), r = cv2.minEnclosingCircle(c)
        if A / (math.pi * r * r) < 0.70 or u - r < 1 or u + r > W - 2 or v - r < 1 or v + r > H - 2:
            continue
        r = math.sqrt(A / math.pi)
        d = view.ray(u, v)
        cs = float(d @ view.R[:, 0])                    # lech truc quang: qua cau hien ra to hon 1/cos^1.5
        out.append((view.O + d * (F * BALL_R / (r * cs ** 1.5) / 1.0), (u, v, r)))
    return out


def yellow_at(M, view, p):
    """Ti le diem anh vang trong hinh tron ma qua bong o p phai chiem; None neu khong nam tron trong anh."""
    q = view.project([p])
    if q is None:
        return None
    r = 0.7 * F * BALL_R / max(np.linalg.norm(np.asarray(p) - view.O), 0.2)
    u, v = q[0]
    if u - r < 1 or v - r < 1 or u + r > W - 2 or v + r > H - 2 or r < 3:
        return None
    k = np.zeros((H, W), np.uint8)
    cv2.circle(k, (int(round(u)), int(round(v))), int(r), 255, -1)
    return float((M['yellow'][k > 0] > 0).mean())
