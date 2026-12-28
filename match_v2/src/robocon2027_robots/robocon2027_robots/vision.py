"""Nhan biet tu lidar 3D + camera: khoi / cot / thap o cac o tren san, khoi dang kep trong tay, robot khac, mau khoi Sky.
Thuan numpy + OpenCV, khong phu thuoc ROS: dung chung cho nut perceive_node va phan tich ngoai tuyen (tools/eval_sensors.py).
Quy tac: mot o chi duoc coi la TRONG khi tia lidar xuyen qua cho do; bi che khuat thi giu tri nho cu."""
import math
import cv2
import numpy as np
import os
from . import camera
from .field import earth_col, sky_blocks, SPOTS, terrain
from .locate import Map, Ins, Rz, LIDAR

EH, SH = 0.175, 0.10
START = {'robot_TR_red': (-5.15, -5.15, 0.0, 0.0), 'robot_BR_red': (-4.35, -5.15, 0.0, 0.0),
         'robot_TR_blue': (5.15, -5.15, 0.0, math.pi), 'robot_BR_blue': (4.35, -5.15, 0.0, math.pi)}


P0 = np.diag([0.012 ** 2, 0.012 ** 2, 0.03 ** 2])          # khoi xep san: tin ban ve co 1 cm
SYS = np.diag([0.0015 ** 2, 0.0015 ** 2, 0.004 ** 2])       # sai so he thong moi lan quet (khong giam khi nhieu diem)
PRO = np.diag([0.0004 ** 2, 0.0004 ** 2, 0.001 ** 2])


WATCH = bool(os.environ.get('WATCH'))

class Cell:
    """Mot cho co the co chong khoi. x, y: tam; h: nua canh khoi duoi; tops: cac do cao noc co the co."""
    def __init__(self, name, x, y, base, h, tops, full, r):
        self.name, self.x0, self.y0, self.base, self.h, self.tops, self.r = name, x, y, base, h, tops, r
        self.x, self.y, self.yaw, self.top = x, y, 0.0, (full or 0.0)
        self.full = bool(full)
        self.live = name[0] != 'E' and name[0] != 'K'      # o co the co khoi moi dua toi
        self.lump = 0.0                  # noc cua vat la chua nhan ra trong o (0 = khong co)
        self.P = P0.copy()               # hiep phuong sai (x, y, goc)
        self.t_still = -9.0              # dung yen (va khong ai cham vao) tu luc nao
        self.t_seen = -9.0               # lan cuoi nhin ro o nay
        self.away, self.jump, self.tn = 0, 0, 0
        self.moved = None                # cho moi (x, y, so lan, luc) dang cho xac nhan
        self.color, self.cn, self.t_col = 0, 0, -9.0
        self.vote = {}
        self.sky = None                  # khoi Sky tren dinh thap: (x, y, goc, so diem, luc do), do rieng vi no co the lech so voi cot duoi
        self.team = 0                    # cot Earth mau gi: +1 do, -1 xanh, 0 chua biet (camera doc)
        self.red = None                  # huong nua mau do cua khoi Sky con o kho (camera doc)

    def forget(self):
        self.x, self.y, self.yaw, self.P, self.full, self.top, self.color, self.cn = self.x0, self.y0, 0.0, P0.copy(), False, 0.0, 0, 0


def make_cells(m):
    """m = +1 doi do, -1 doi xanh (guong x)."""
    C = [Cell(f'E{i}{j}', m * earth_col(i, j)[0], earth_col(i, j)[1], 0.0, EH, (0.35, 0.70), 0.70, 0.08) for j in range(2) for i in range(5)]
    C += [Cell(f'K{c}{r}', q['x'], q['y'], 0.0, SH, (0.20, 0.40), 0.20, 0.10) for (c, r), q in sky_blocks().items()]
    C += [Cell('TE', m * -3.38, -1.02, 0.6, EH, (0.95, 1.30), None, 0.12), Cell('TS', m * -3.46, -1.475, 0.6, SH, (0.80, 1.00), None, 0.09),
          Cell('XS', m * -3.46, -1.69, 0.6, SH, (0.80, 1.00), None, 0.09)]          # cho TR xep cap Sky du phong (strategy.TX)
    C += [Cell(k, m * x, y, z, EH, (z + 0.35, z + 0.70, z + 0.90), None, 0.15) for k, (x, y, z) in SPOTS.items()]
    return C


def fit_box(Q, x, y, yaw, h, top, L, sp=0.03, sy=0.04, sig=0.007, edge=True):
    """Khop hinh hop vuong nua canh h, noc cao top vao diem Q. L: vi tri lidar. Tra (x, y, yaw, phuong sai, so diem khop, so diem nam trong long hop)."""
    x0, y0, a0 = x, y, yaw
    n = 0
    A = np.eye(3)
    side = Q[:, 2] < top - 0.013
    S, T = Q[side], Q[~side & (Q[:, 2] < top + 0.02)]
    for g in (0.045, 0.022, 0.018):
        c, s = math.cos(yaw), math.sin(yaw)
        lu, lv = c * (L[0] - x) + s * (L[1] - y), -s * (L[0] - x) + c * (L[1] - y)
        A = np.diag([(sig / sp) ** 2, (sig / sp) ** 2, (sig / sy) ** 2])
        b = np.array([(x - x0) * A[0, 0], (y - y0) * A[1, 1], (yaw - a0) * A[2, 2]])
        n = 0
        dx, dy = S[:, 0] - x, S[:, 1] - y
        u, v = c * dx + s * dy, -s * dx + c * dy
        for q, o, lq, nx, ny, sg in ((u, v, lu, c, s, -1.0), (v, u, lv, -s, c, 1.0)):
            if abs(lq) < h:
                continue
            f = math.copysign(1.0, lq)
            r = q - f * h
            k = (np.abs(r) < g) & (np.abs(o) < h - 0.004)
            if k.any():
                rk, ok_ = r[k], o[k]
                J = np.column_stack([np.full(len(rk), -nx), np.full(len(rk), -ny), -sg * ok_])      # d(r)/d(x, y, yaw)
                w = 1.0 / (1.0 + (rk / 0.012) ** 2)
                A += (J * w[:, None]).T @ J
                b += (J * w[:, None]).T @ rk
                n += len(rk)
            e = np.abs(o) - h                       # diem nam tren mat nay nhung tho ra ngoai mep: keo hop doc theo mat
            k = (np.abs(r) < 0.02) & (e > 0) & (e < 0.06)
            if edge and k.any():
                ax = np.array([-s, c]) if nx == c and ny == s else np.array([c, s])
                A[:2, :2] += k.sum() * np.outer(ax, ax)
                b[:2] -= ax * np.copysign(e[k], o[k]).sum()
        if len(T):                                  # diem tren noc: chi rang buoc khong duoc tho ra ngoai canh
            dx, dy = T[:, 0] - x, T[:, 1] - y
            u, v = c * dx + s * dy, -s * dx + c * dy
            k = (np.abs(u) < h + 0.03) & (np.abs(v) < h + 0.03)
            n += int(k.sum())
            for q, nx, ny in ((u[k], c, s), (v[k], -s, c)):
                e = np.abs(q) - h
                j = e > 0
                if j.any():
                    r = np.copysign(e[j], q[j])
                    A[:2, :2] += j.sum() * 0.5 * np.array([[nx * nx, nx * ny], [nx * ny, ny * ny]])
                    b[0] -= 0.5 * nx * r.sum()
                    b[1] -= 0.5 * ny * r.sum()
        d = np.linalg.solve(A, -b)
        x, y, yaw = x + d[0], y + d[1], yaw + d[2]
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = Q[:, 0] - x, Q[:, 1] - y
    u, v = np.abs(c * dx + s * dy), np.abs(-s * dx + c * dy)
    inside = int(((u < h - 0.03) & (v < h - 0.03) & (Q[:, 2] < top - 0.03)).sum())
    # hiep phuong sai chi tinh tu diem do: huong nao khong thay mat (vd chi thay mot mat, truot doc theo mat) thi phuong sai rat lon
    A -= np.diag([(sig / sp) ** 2 - (sig / 0.12) ** 2, (sig / sp) ** 2 - (sig / 0.12) ** 2, (sig / sy) ** 2 - (sig / 0.3) ** 2])
    return x, y, yaw, sig ** 2 * np.linalg.inv(A) + SYS, n, inside


class Vision:
    def __init__(self, robot):
        self.robot = robot
        self.m = 1.0 if robot.endswith('red') else -1.0
        self.map = Map()
        self.ins = Ins(*START[robot])
        tr = '_TR_' in robot                                # TR can kho khoi + Transfer; BR can Transfer + 8 o xay thap
        self.cells = [c for c in make_cells(self.m) if tr or c.name[0] not in 'EK']
        self.by = {c.name: c for c in self.cells}
        self.j = {}
        self.arm_h = 0.40 if '_TR_' in robot else 0.235
        self.dir = None
        self.hand = None
        me, other = ('red', 'blue') if self.m > 0 else ('blue', 'red')
        role = robot[6:8]
        self.trk = {'mate': dict(p=np.array(START[f'robot_{"BR" if role == "TR" else "TR"}_{me}'][:2]), t=None, on=False, tr=role == 'BR'),
                    'foeTR': dict(p=np.array(START[f'robot_TR_{other}'][:2]), t=None, on=False, tr=True),
                    'foeBR': dict(p=np.array(START[f'robot_BR_{other}'][:2]), t=None, on=False, tr=False)}
        self.trk.pop('foeBR' if role == 'TR' else 'foeTR')
        self.info = {}
        self.err = None                                     # loi tinh toan gan nhat, perceive_node in ra
        self.emp = 0                                        # TR: so lan quet lien tiep NHIN XUYEN qua cho bong trong nia (nia trong that, khong phai bi che)
        self.hb = None                                      # BR: tam bong lech tam tay (truoc, trai, len) va luc do
        self.ball, self.near_ball = None, 0                 # qua bong Mustika: [x, y, z, so diem, luc do, dung yen tu luc]; so lan nhin ro tru bong ma khong thay bong
        self.junk = []                                      # vat la tren L1/L2: khoi roi, thap do, doi thu
        self.cand, self.t_yel = None, -9.0                  # vat giong qua cau lidar vua thay; luc camera xac nhan no mau vang
        self.not_yellow = 0                                 # so anh lien tiep camera khong thay mau vang o cho lidar bao la bong
        self.keep, self.read = False, []                    # ghi lai tung lan doc anh (chi de danh gia)
        self.duel, self.dn = False, 0                       # co doi thu tren san khong

    # ---------- hinh hoc tay ----------
    def tool(self):
        """(x tam dia, z tam dia, mat trong ngon trai, ngon phai) trong he than."""
        j = self.j
        return 0.10 + j.get('slide_joint', 0.0), 0.21 + j.get('lift_joint', 0.0), 0.15 + j.get('left_finger_joint', 0.0), \
            0.15 + min(j.get('right_finger_joint', 0.0), j.get('right_upper_joint', 0.0))

    def selfmask(self, B):
        """Diem nao la chinh minh (than, cot, tay)."""
        x, y, z = B[:, 0], B[:, 1], B[:, 2]
        xc, zd, gl, gr = self.tool()
        ay = np.abs(y)
        me = (np.abs(x) < 0.345) & (ay < 0.345)
        if gl + gr <= 0.362:                                # dang kep: phia tren mui xe chi co mat sau cua khoi (tay trong thi vung nay rong)
            me &= ~((x > 0.24) & (ay < 0.15) & (z > 0.23))
        za = zd + self.arm_h - 0.02
        me |= (x > -0.40) & (x < xc - 0.19) & (ay < 0.27) & (np.abs(z - za) < 0.055)
        fk = self.j.get('left_fork_joint', 0.0)
        fin = (z > zd - 0.075) & (z < zd + max(self.arm_h, 0.285) + 0.045)
        me |= fin & (x > xc - 0.28) & (x < xc + (0.09 if self.arm_h > 0.3 else 0.07)) & (((y > gl - 0.006) & (y < gl + 0.055)) | ((y < -gr + 0.006) & (y > -gr - 0.055)))
        if fk < -0.1:                                   # nia do bong dang cho ra (dang xoay thi che ca vung no quet qua)
            me |= (z < zd + 0.185) & (z > zd + (0.115 if fk < -1.45 else -0.06)) & (x > xc) & (x < xc + 0.27) & (((y > gl - 0.006) & (y < gl + 0.06)) | ((y < -gr + 0.006) & (y > -gr - 0.06)))
        return me

    # ---------- mot lan quet ----------
    def scan(self, t, rng, fix=True):
        """rng: anh khoang cach (tang, tia). Tra True neu dung duoc."""
        rng = np.array(rng)
        rng[:, self.seam] = 0.0                             # tia o mep ghep anh cua gpu_lidar: ~35% lan cho khoang cach sai
        ok = np.isfinite(rng) & (rng > 0.09)
        B = self.dir[ok] * rng[ok][:, None] + LIDAR
        me = self.selfmask(B)
        q = self.ins.at(t)
        if q is None or abs(q[0] - t) > 0.021:
            return False
        Rrp = q[4]
        F = B[~me]
        x, C, n = self.map.fit(F @ Rrp.T, (*q[1], q[3]))
        self.info = dict(n=n, sd=np.sqrt(np.diag(C)))
        if fix:
            self.meas = (t, x, C)
            self.ins.fix(t, x, C)
            q = self.ins.at(t)
        p, yaw = q[1], q[3]
        self.pose = (t, *p, yaw)
        R = Rz(yaw) @ Rrp
        W = F @ R.T + p
        rng = np.where(np.isfinite(rng), rng, 99.0)
        a = np.zeros(ok.sum(), bool)
        a[me] = True
        f = rng[ok]
        f[a] = 0.0                                          # tia trung than / tay minh: coi nhu bi che
        rng[ok] = f
        lab = self.map.label(W)
        k = (lab == 0) & (np.abs(W[:, 0]) < 5.6) & (np.abs(W[:, 1]) < 5.6) & (W[:, 2] > 0.03) & (W[:, 2] < 2.2)
        Q = W[k]
        L = R @ LIDAR + p
        self.R, self.p, self.L, self.rng, self.t = R, p, L, rng, t
        used = np.zeros(len(Q), bool)
        self._hand(F[k], used)
        keep = used.copy()                                  # khoi trong tay: khong thuoc o nao
        self.fly = keep
        self.Q, self.used = Q, used
        idx = np.nonzero(ok.ravel())[0][~me][k][keep]
        rng.ravel()[idx] = 0.0
        self._ball(Q, F[k])
        for c in self.cells:
            self._cell(c, Q, used)
            if c.name[0] in 'LC':
                self._sky(c, Q)
        self._extra(Q, used)
        self._robots(Q[~used])
        return True

    def _thru(self, c, x, y, z0, z1, h):
        """Tia di qua long vat (x, y, z0..z1): (so diem xuyen qua, so diem cham gan do, so diem bi che)."""
        g = 0.5 * h
        P = np.array([(x + a, y + b, z0 + (z1 - z0) * f) for a in (-g, 0.0, g) for b in (-g, 0.0, g) for f in (0.3, 0.7)])
        D = (P - self.L) @ self.R
        d = np.linalg.norm(D, axis=1)
        az = np.arctan2(D[:, 1], D[:, 0])
        el = np.arcsin(D[:, 2] / d)
        i = np.round((az - self.az0) / self.daz).astype(int) % self.rng.shape[1]
        jf = (el - self.el0) / self.delv
        j = np.round(jf).astype(int)
        v = (j >= 0) & (j < self.rng.shape[0]) & (d > 0.3)
        if not v.any():
            return 0, 0, 0
        i, j, d = i[v], j[v], d[v]
        H = self.L + (self.dir[j, i] * d[:, None]) @ self.R.T      # tia gan nhat co that su di qua long khoi khong (o xa cac tang tia cach nhau ca gang tay)
        v = (np.abs(H[:, 0] - x) < 0.85 * h) & (np.abs(H[:, 1] - y) < 0.85 * h) & (H[:, 2] > z0 + 0.03) & (H[:, 2] < z1 - 0.03)
        r, d = self.rng[j[v], i[v]], d[v]
        th = r > d + h * 0.6 + 0.05
        oc = r < d - h * 1.8 - 0.05
        return int(th.sum()), int((~th & ~oc).sum()), int(oc.sum())

    def rays(self, tang, tia, v0=-1.05, v1=0.40):
        """Huong cac tia (trung voi khai bao lidar trong urdf)."""
        az = -math.pi + 2 * math.pi / tia * np.arange(tia)
        el = np.linspace(v0, v1, tang)[:, None]
        self.dir = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el) * np.ones(tia)], 2)
        self.seam = [tia // 8, 3 * tia // 8, 5 * tia // 8, 7 * tia // 8]
        self.az0, self.daz, self.el0, self.delv = -math.pi, 2 * math.pi / tia, v0, (v1 - v0) / (tang - 1)

    def _pts(self, Q, x, y, r, z0, z1):
        return np.nonzero((np.abs(Q[:, 0] - x) < r) & (np.abs(Q[:, 1] - y) < r) & (Q[:, 2] > z0) & (Q[:, 2] < z1))[0]

    def _cell(self, c, Q, used):
        t = self.t
        dist = math.hypot(c.x - self.L[0], c.y - self.L[1])
        if dist > (8.0 if c.live else 3.2):
            return
        h = c.h
        if c.full:
            lay = [c.base] + [q for q in c.tops if q <= c.top + 0.01]
            st = [self._thru(c, c.x, c.y, a, b, h if b - a > 0.3 else SH) for a, b in zip(lay, lay[1:])]
            th, hit = sum(q[0] for q in st), sum(q[1] for q in st)
            i = self._pts(Q, c.x, c.y, h + 0.05, c.base + 0.03, c.top + 0.02)
            if th + hit >= 3 and th > 1.5 * hit:             # nhin xuyen qua: khong con o cho cu
                c.away += 1
                if c.away >= 2:
                    if not self._find(c, Q):
                        c.forget()
                        c.t_still = t
                    c.t_seen = t
                    c.away = 0
                return
            c.away = 0
            zt = self._level(c)
            if abs(zt - c.top) > 0.01:                       # them hoac bot mot lop: xac nhan hai lan
                c.tn += 1
                if c.tn >= 2:
                    c.top, c.t_still, c.tn = zt, t, 0
                    if zt < c.base + 0.8:
                        c.color, c.cn = 0, 0
            else:
                c.tn = 0
            if len(i) < 4:
                if hit >= 3:
                    c.t_seen = t
                    # chi o tren san dau (live): cot trong kho hay bi che, chi con vai diem
                    if c.live and self._relocate(c, Q):      # tia khong bi che, cung khong xuyen qua, ma quanh cho cu khong co diem nao: o ghi lech ca 2 mat cot (loat7/04: lech 14 cm, BR dung cho het tran)
                        i = self._pts(Q, c.x, c.y, h + 0.05, c.base + 0.03, c.top + 0.02)
                        used[i[self._in(Q[i], c, 0.03)]] = True
                return
            low = min(c.top, c.base + 0.70) if h == EH else c.top
            # cot kho ghi lech > 3 cm: khi xe da toi gan thi do lai ca o. Lech > 5 cm thi mat cot phia xe nam ngoai cua so tim diem,
            # khop hop khong bao gio keo ve duoc (loat9/10: E00 lech 66 mm tu giay 59 toi luc kep, TR xo do cot)
            if c.name[0] == 'E' and dist < 2.8 and math.hypot(c.x - c.x0, c.y - c.y0) > 0.03 and self._relocate(c, Q):
                i = self._pts(Q, c.x, c.y, h + 0.05, c.base + 0.03, c.top + 0.02)
                used[i[self._in(Q[i], c, 0.03)]] = True
                return
            if not c.live:                                   # diem cua khoi ben canh khong duoc keo khoi nay
                for q in self.cells:
                    if q is not c and q.full and abs(q.x - c.x) < 0.55 and abs(q.y - c.y) < 0.55 and len(i):
                        w = Q[i]
                        i = i[~(self._in(w, q, 0.006) & ~self._in(w, c, -0.006))]
                if len(i) < 4:
                    return
            P = Q[i]
            x, y, yaw, v, n, ins = fit_box(P[P[:, 2] < low + 0.02], c.x, c.y, c.yaw, h, low, self.L, edge=c.live)
            S_ = P[:, 2] < low - 0.013
            wide = self._pts(Q, c.x, c.y, h + 0.15, c.base + 0.04, low - 0.013)
            wide = wide[~self.fly[wide]]
            loose = len(wide) - int(self._in(Q[wide], c, 0.02).sum()) if c.live else 0
            if ins > 0.25 * n or n < 4 or loose >= 5 or n < 0.5 * len(P):       # khong khop: khoi co the da xe dich
                if self._relocate(c, Q):
                    used[i[self._in(P, c, 0.03)]] = True
                    return
            if n >= 4 and ins <= 0.25 * n:
                z, Pp = np.array([x - c.x, y - c.y, yaw - c.yaw]), c.P + PRO
                Si = np.linalg.inv(Pp + v)
                if z @ Si @ z > 25.0 and math.hypot(z[0], z[1]) > 0.006:      # da bi dich that (chi xet theo huong do duoc)
                    c.jump += 1
                    if c.jump >= 2:
                        c.P = np.diag([0.03 ** 2, 0.03 ** 2, 0.06 ** 2])
                        K = c.P @ np.linalg.inv(c.P + v)
                        d = K @ z
                        c.x, c.y, c.yaw, c.P, c.t_still, c.jump = c.x + d[0], c.y + d[1], c.yaw + d[2], (np.eye(3) - K) @ c.P, t, 0
                else:
                    c.jump = 0
                    K = Pp @ Si
                    d = K @ z
                    c.x, c.y, c.yaw = c.x + d[0], c.y + d[1], c.yaw + d[2]
                    c.P = (np.eye(3) - K) @ Pp
                c.t_seen = t
            used[i[self._in(P, c, 0.03)]] = True
        elif c.name[0] != 'E':
            if self._find(c, Q):
                i = self._pts(Q, c.x, c.y, h + 0.05, c.base + 0.03, c.top + 0.02)
                used[i[self._in(Q[i], c, 0.03)]] = True
                c.t_still = c.t_seen = t
            else:
                a = self._thru(c, c.x0, c.y0, c.base, c.base + 2 * h, h)
                if a[0] >= 3 and a[0] > 2 * a[1]:
                    c.t_seen = t

    def _sky(self, c, Q):
        """Tam that cua khoi Sky tren dinh thap, chi do khi dung gan (sap lat)."""
        if not c.full or c.top < c.base + 0.85 or math.hypot(c.x - self.L[0], c.y - self.L[1]) > 1.8:
            c.sky = None
            return
        i = self._pts(Q, c.x, c.y, 0.27, c.top - 0.17, c.top + 0.02)
        P = Q[i[~self.fly[i]]]
        S = P[P[:, 2] < c.top - 0.015]
        if len(S) < 8:
            return
        g = np.arange(-0.14, 0.1401, 0.01)
        gx, gy = np.meshgrid(c.x + g, c.y + g, indexing='ij')
        gx, gy = gx.ravel()[:, None], gy.ravel()[:, None]
        k = self._score(S[:: len(S) // 300 + 1], gx, gy, SH)
        b = np.nonzero(k >= k.max() - 0.5)[0]                # nhieu tam diem bang nhau: lay giua
        x, y = float(gx[b].mean()), float(gy[b].mean())
        x, y, yaw, v, n, ins = fit_box(P, x, y, 0.0, SH, c.top, self.L, sp=0.05, sy=0.25)
        if n >= 8 and ins <= 0.25 * n and abs(x - c.x) < 0.17 and abs(y - c.y) < 0.17 and abs(yaw) < 0.6 and max(v[0, 0], v[1, 1]) < 0.02 ** 2:
            c.sky = (x, y, yaw, n, self.t)

    def _in(self, P, c, mar):
        s, k = math.sin(c.yaw), math.cos(c.yaw)
        dx, dy = P[:, 0] - c.x, P[:, 1] - c.y
        return (np.abs(k * dx + s * dy) < c.h + mar) & (np.abs(-s * dx + k * dy) < c.h + mar)

    def _level(self, c):
        """Noc hien tai cua chong o c: lop cao nhat ma tia cham vao."""
        top, lay = c.top, [c.base, *c.tops]
        for a, b in zip(lay, lay[1:]):
            th, hit, oc = self._thru(c, c.x, c.y, a, b, c.h if b - a > 0.3 else SH)
            if th + hit < 3:                                 # khong thay ro: giu nhu cu
                continue
            if th > 1.5 * hit:
                return max(a, c.tops[0]) if top >= b - 0.01 else top if top < b else a
            if hit > 1.5 * th and b > top:
                top = b
        return top

    def _score(self, S, gx, gy, h):
        u, v = S[None, :, 0] - gx, S[None, :, 1] - gy
        lu, lv = self.L[0] - gx, self.L[1] - gy
        au, av = np.abs(u), np.abs(v)
        fu = (np.abs(u - np.sign(lu) * h) < 0.016) & (av < h + 0.01) & (np.abs(lu) > h)
        fv = (np.abs(v - np.sign(lv) * h) < 0.016) & (au < h + 0.01) & (np.abs(lv) > h)
        return (fu | fv).sum(1) - 1.5 * ((au < h - 0.025) & (av < h - 0.025)).sum(1)

    def _relocate(self, c, Q):
        """Khoi khong con khop cho cu: tim cho moi. Phai thay cung mot cho 3 lan quet lien tiep moi doi
        (TR chay sat sau cot tung lam cot 'nhay' 11 cm trong 1 lan quet, BR huc do cot)."""
        t, old = self.t, (c.x, c.y, c.yaw, c.P, c.top, c.color, c.cn)
        if self._find(c, Q, True) and math.hypot(c.x - old[0], c.y - old[1]) > 0.012:
            n = c.moved[2] + 1 if c.moved and math.hypot(c.x - c.moved[0], c.y - c.moved[1]) < 0.015 and t - c.moved[3] < 0.15 else 1
            c.moved = (c.x, c.y, n, t)
            if n >= 3:
                c.moved = None
                c.t_still = c.t_seen = t
                if abs(c.top - old[4]) < 0.01:
                    c.color, c.cn = old[5:]
                return True
        c.x, c.y, c.yaw, c.P, c.top, c.color, c.cn = old
        c.full = True
        return False

    def _find(self, c, Q, cur=False):
        """Tim khoi moi trong o: thu nhieu tam, cham diem theo mat hop nhin thay."""
        h = c.h
        i = self._pts(Q, c.x0, c.y0, c.r + h, c.base + 0.04, c.tops[-1] + 0.02)
        i = i[~self.fly[i]]
        c.lump = 0.0
        if len(i) < 8:
            return False
        if not c.live and len(i):
            for q in self.cells:                             # bo cac diem da thuoc khoi ben canh
                if q is not c and q.full and abs(q.x - c.x0) < 0.6 and abs(q.y - c.y0) < 0.6 and len(i):
                    i = i[~self._in(Q[i], q, 0.012)]
            if len(i) < 8:
                return False
        P = Q[i]
        lum = P[(np.abs(P[:, 0] - c.x0) < 0.2) & (np.abs(P[:, 1] - c.y0) < 0.2)]
        c.lump = float(lum[:, 2].max()) if len(lum) >= 5 else 0.0
        S = P[P[:, 2] < min(c.base + 2 * h * (2 if h == EH else 1), c.tops[1]) - 0.013]
        if len(S) < 6:
            return False
        if len(S) > 400:
            S = S[:: len(S) // 400 + 1]
        g = np.arange(-c.r, c.r + 1e-6, 0.02)
        gx, gy = np.meshgrid(c.x0 + g, c.y0 + g, indexing='ij')
        gx, gy = gx.ravel()[:, None], gy.ravel()[:, None]
        score = self._score(S, gx, gy, h)
        best = self._score(S, np.array([[c.x]]), np.array([[c.y]]), h)[0] if cur else 0.0
        b = int(score.argmax())
        if score[b] < max(6, best + (3 if c.live else 0.25 * max(best, 0) + 6)):
            return False
        x, y = float(gx[b, 0]), float(gy[b, 0])
        # do cao: lop cao nhat co diem nam gon tren mat hop
        k = (np.abs(P[:, 0] - x) < h + 0.02) & (np.abs(P[:, 1] - y) < h + 0.02)
        zt = float(np.sort(P[k, 2])[-2]) if k.sum() > 2 else 0.0
        top = min(c.tops, key=lambda q: abs(q - zt))
        if abs(top - zt) > 0.09:
            return False
        low = min(top, c.base + 0.70) if h == EH else top
        x, y, yaw, var, n, ins = fit_box(P[P[:, 2] < low + 0.02], x, y, 0.0, h, low, self.L, sp=0.05, edge=c.live)
        if n < 7 or ins > 0.2 * n or abs(x - c.x0) > c.r or abs(y - c.y0) > c.r:
            return False
        if not c.live and any(q is not c and q.full and abs(q.x - x) < 0.8 * (h + q.h) and abs(q.y - y) < 0.8 * (h + q.h) for q in self.cells):
            return False
        c.x, c.y, c.yaw, c.P, c.top, c.full, c.lump, c.jump, c.tn, c.color, c.cn = x, y, yaw, var, top, True, 0.0, 0, 0, 0, 0
        return True

    def _hand(self, B, used):
        """Khoi dang kep: mat sau (phia robot) cua khoi nam o dau so voi tam dia, do doc theo tay. B: diem trong he than."""
        xc, zd, gl, gr = self.tool()
        self.hand = None
        if gl + gr > 0.362:                                 # tay dang mo
            return
        lo = 0.19 if gl + gr > 0.30 else 0.11               # dang kep (hoac chum quanh) khoi Earth / Sky
        k = (B[:, 1] < gl + 0.03) & (B[:, 1] > -gr - 0.03) & (np.abs(B[:, 0] - xc) < 0.24) & (B[:, 2] > zd - lo) & (B[:, 2] < zd + 0.62)
        he = EH if gl + gr > 0.30 else SH
        f = k & (B[:, 1] < gl - 0.025) & (B[:, 1] > -gr + 0.025) & (np.abs(B[:, 0] - xc + he) < 0.13) & (B[:, 2] > zd - 0.8 * he) & (B[:, 2] < zd + (0.48 if he > 0.15 else 0.085))
        if f.sum() >= 6:                                    # mat sau: mat phang (co the nghieng) day diem nhat
            x, h, best = B[f, 0] + he - xc, B[f, 2] - zd, (0, 0, 0.0)
            for s in (np.arange(-10, 11) * 0.025 if he > 0.15 and np.ptp(h) > 0.25 else (0.0,)):        # do doc theo chieu cao: -14..14 do
                q = np.sort(x - s * h)
                # TR rut tay nhanh, khoi Sky co khi truot 8 cm trong ma kep: gioi han 7.5 cm la 'khong thay', chong lech 8 cm, roi khoi, xe can len va lat
                q = q[np.abs(q) < (0.12 if he < 0.15 and '_TR_' in self.robot else 0.075)]
                if len(q):
                    n = np.searchsorted(q, q + 0.014) - np.arange(len(q))
                    i = int(n.argmax())
                    if n[i] * (1 - 0.2 * abs(s)) > best[0]:
                        best = (n[i] * (1 - 0.2 * abs(s)), n[i], float(np.median(q[i:i + n[i]])), s)
            if best[1] >= 6:
                _, n, o, s = best
                for _ in range(2 if s or n >= 25 else 0):   # tinh chinh bang binh phuong toi thieu tren cac diem thuoc mat phang
                    g = np.abs(x - s * h - o) < 0.012
                    if he < 0.15 or np.ptp(h[g]) < 0.2:
                        break
                    s, o = np.polyfit(h[g], x[g], 1)
                self.hand = (float(o + he * (np.hypot(1.0, s) - 1.0)), int(n), float(np.arctan(s)))      # (lech doc tay o ngang tam dia, so diem, goc nghieng ra truoc)
            if WATCH:                                       # nhat ky: cac lop diem (mm) theo do cao
                b, h = 1000 * x, B[f, 2]
                self.dbg = ' '.join('%.2f:%d/%.0f..%.0f' % (z, m.sum(), *np.percentile(b[m], [10, 90])) for z in np.arange(0.0, 1.3, 0.1) for m in [(h >= z) & (h < z + 0.1)] if m.sum())
        used |= k

    def _extra(self, Q, used):
        """Co vat la (tay robot khac...) sat ben khoi dang cho lay: chua tinh la dung yen."""
        F = Q[~used]
        for c in self.cells:
            if not c.live:
                continue
            top = c.top if c.full else c.tops[1]
            if len(self._pts(F, c.x, c.y, c.h + 0.10, c.base + 0.08, top + 0.10)) >= 4:
                c.t_still = max(c.t_still, self.t)
                c.busy = True
            else:
                c.busy = False

    # ---------- bong Mustika ----------
    BR, PIL_BALL, HB = 0.105, (0.0, 4.25, 0.558), (-3.29, -1.61)      # ban kinh; bong tren tru; cho trao tren Transfer
    def _ball(self, Q, B):
        """Tim qua cau ban kinh 0.105. TR: tren tru bong, hoac dang nam trong nia. BR: bong TR dua ra o Transfer."""
        c = None
        if '_TR_' in self.robot:
            xc, zd, gl, gr = self.tool()
            if gl + gr < 0.19:                               # nia dang khep: bong phai nam truoc dia 0.19
                a = np.array([xc + 0.1875, (gl - gr) / 2, zd + 0.181])
                c = self._sphere(B, a, (0.04, 0.03, 0.04), 8) or self._ball_z(B, a)
                c = None if c is None else (self.R @ c[0] + self.p, c[1])
                if self.j.get('left_fork_joint', 0.0) < -1.45:
                    w = self.R @ a + self.p
                    th, hit, _ = self._thru(None, w[0], w[1], w[2] - 0.10, w[2] + 0.10, 0.09)
                    self.emp = 0 if c is not None or hit else self.emp + (th >= 3)
            d = math.hypot(self.L[0] - self.PIL_BALL[0], self.L[1] - self.PIL_BALL[1])
            if c is None and d < 3.2:
                c = self._sphere(Q, np.array(self.PIL_BALL), (0.06, 0.06, 0.04), 8)
                if d < 2.2:
                    th, hit, _ = self._thru(None, *self.PIL_BALL[:2], 0.50, 0.65, 0.09)
                    self.near_ball = 0 if c is not None else self.near_ball + (th >= 3 and hit <= 2)
        else:
            xc, zd, gl, gr = self.tool()
            self.hb = None
            if 0.185 < gl + gr < 0.23:                       # tay dang kep: neu la bong thi tam bong lech tam tay bao nhieu
                h = np.array([xc, (gl - gr) / 2, zd])
                q = self._sphere(B, h, (0.07, 0.02, 0.05), 10)
                if q:
                    self.hb = (*(q[0] - h), self.t)
            a = np.array([self.m * self.HB[0], self.HB[1], 0.96])
            # cot khoi 35 cm (dang dat hoac con trong tay TR) co diem sat mat Transfer hoac cao hon ngon TR (1.18); bong thi khong
            q = Q[(np.abs(Q[:, 0] - a[0]) < 0.24) & (np.abs(Q[:, 1] - a[1]) < 0.16)][:, 2]
            col = int((((q > 0.64) & (q < 0.72)) | ((q > 1.23) & (q < 1.45))).sum())
            if os.environ.get('BONG') and self.ball:
                print('    cho trao: %d diem cua cot' % col, flush=True)
            if col < 8 and math.hypot(self.L[0] - a[0], self.L[1] - a[1]) < 2.6:
                c = self._sphere(Q, a, (0.12, 0.12, 0.06), 10)       # bong that: 50-60 diem; tay TR khong, hoac bong bi che mot phan: 12-20 diem
                self.cand = (*c[0], self.t) if c else None
                if c and c[1] < 28 and self.t - self.t_yel > 0.6:    # it diem: chi tin khi camera thay dung mau vang o do
                    c = None
        if c is None:
            if self.ball and self.t - self.ball[4] > 1.0:
                self.ball = None
            return
        (x, y, z), n = c
        o = self.ball
        t0 = o[5] if o and math.dist(o[:3], (x, y, z)) < 0.012 else self.t
        k = 0.4 if o and t0 != self.t else 1.0
        self.ball = [*(k * np.array([x, y, z]) + (1 - k) * np.array(o[:3] if o else (x, y, z))), n, self.t, t0]

    def _ball_z(self, Q, a):
        """Tay BR che gan het bong: ngang doc da biet (bong nam trong nia), chi do xem bong cao hon nia bao nhieu (-1..+5 cm)."""
        P = Q[(np.abs(Q - a) < self.BR + 0.06).all(1)]
        if len(P) < 6:
            return None
        zs = np.arange(-0.010, 0.0501, 0.005)
        d = np.linalg.norm(P[None] - (a + np.stack([0 * zs, 0 * zs, zs], 1))[:, None], axis=2)
        s = (np.abs(d - self.BR) < 0.010).sum(1) - 1.0 * (d < self.BR - 0.02).sum(1)
        k = s >= s.max() - 0.5
        if s.max() < 6 or np.ptp(zs[k]) > 0.016:                # khong ro
            return None
        return a + np.array([0, 0, zs[k].mean()]), int(s.max())

    def _sphere(self, Q, a, w, need):
        """Tam qua cau khop nhieu diem nhat quanh a (sai lech toi da w). Tra (tam, so diem) hoac None."""
        P = Q[(np.abs(Q - a) < np.array(w) + self.BR + 0.015).all(1)]
        if len(P) < need:
            return None
        P = P[:: len(P) // 220 + 1]
        dbg = os.environ.get('BONG') and int(self.t * 2) != getattr(self, '_db', 0)
        if dbg:
            self._db = int(self.t * 2)
            print('  BONG %s t%.2f L(%.2f %.2f) diem %d, z %.2f..%.2f' % (self.robot, self.t, self.L[0], self.L[1], len(P), P[:, 2].min(), P[:, 2].max()), flush=True)
        G = np.stack(np.meshgrid(*[np.arange(-v, v + 1e-6, 0.02) for v in w], indexing='ij'), -1).reshape(-1, 3) + a
        d = np.linalg.norm(P[None] - G[:, None], axis=2)
        s = (np.abs(d - self.BR) < 0.013).sum(1) - 1.5 * (d < self.BR - 0.03).sum(1)
        b = s >= s.max() - 0.5
        c = G[b].mean(0)
        for _ in range(8):                                  # tinh chinh: ban kinh da biet, chi tim tam
            v = P - c
            d = np.linalg.norm(v, axis=1) + 1e-9
            g = np.abs(d - self.BR) < 0.016
            if g.sum() < need:
                return None
            J = v[g] / d[g][:, None]
            c = c + np.linalg.solve(J.T @ J + 0.02 * g.sum() * np.eye(3), J.T @ (d[g] - self.BR))
        d = np.linalg.norm(P - c, axis=1)
        if dbg:
            print('    tam (%.3f %.3f %.3f) dung %d, lot trong %d' % (*c, (np.abs(d - self.BR) < 0.014).sum(), (d < self.BR - 0.03).sum()), flush=True)
        n, ins = int((np.abs(d - self.BR) < 0.014).sum()), int((d < self.BR - 0.03).sum())
        return (c, n) if n >= need and ins <= 0.15 * n and (np.abs(c - a) < np.array(w) + 0.02).all() else None

    # ---------- robot khac ----------
    def _robots(self, F):
        t = self.t
        out = []
        if not self.duel:                                   # vung xuat phat + hanh lang ben kia: ngoai robot doi thu thi khong co vat gi cao hon 0.25 m (cach 9 m, moi lan quet chi 4-10 tia trung)
            mx = F[:, 0] * self.m
            n = int(((mx > 2.5) & (mx < 5.45) & (F[:, 1] < -3.4) & (F[:, 1] > -5.45) & (F[:, 2] > 0.25)).sum())
            self.dn = self.dn + 1 if n >= 4 else 0
            if self.dn >= 3:
                self.duel = True
                q = self.trk.get('foeBR')
                if q and not q['on']:
                    q.update(on=True, t=t, z=0.0)           # dang dung (hoac vua roi) o xuat phat
        F = F[F[:, 1] < 4.2]                                 # hai kho khoi Earth, bong Mustika: khong phai robot
        if len(F):
            gx, gy = np.floor((F[:, 0] + 6) / 0.12).astype(int), np.floor((F[:, 1] + 6) / 0.12).astype(int)
            key = gx * 128 + gy
            u, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
            left = {int(q): i for i, (q, n) in enumerate(zip(u, cnt)) if n >= 2}
            while left:
                k0, i0 = left.popitem()
                grp, todo = [i0], [k0]
                while todo:
                    q = todo.pop()
                    for a in (-128, 0, 128):
                        for b in (-1, 0, 1):
                            w = left.pop(q + a + b, None)
                            if w is not None:
                                grp.append(w)
                                todo.append(q + a + b)
                P = F[np.isin(inv, grp)]
                g = terrain(float(np.median(P[:, 0])), float(np.median(P[:, 1])))
                z = P[:, 2].max() - g
                if len(P) < 12 or z < 0.55:
                    continue
                D = P[P[:, 2] < g + 0.75]
                if len(D) < 6:
                    D = P
                lo, hi = np.percentile(D[:, :2], 4, 0), np.percentile(D[:, :2], 96, 0)
                c = (lo + hi) / 2
                for a in (0, 1):                             # chi thay mat gan: tam = mat gan + 0.3 m
                    if hi[a] - lo[a] < 0.5:
                        c[a] = lo[a] + 0.29 if self.L[a] < lo[a] else hi[a] - 0.29 if self.L[a] > hi[a] else c[a]
                out.append((c, float(g), len(P)))
        self.seen_robots = out
        try:
            self._foe_up(F)
        except Exception as e:                              # mat dau doi thu con hon sap ca chuong trinh nhan biet (xe chay mu la lat)
            self.err = f'_foe_up: {type(e).__name__}: {e}'
        free = list(out)
        for k, q in self.trk.items():
            if k == 'foeBR':                                # theo doi rieng o _foe_up
                continue
            best, bd = None, 9.0
            new = k != 'mate' and not q['on']
            for r in free:
                x, y = r[0]
                # lan dau: doi thu phai o san that (khong tren L1/L2) sau ben nua san cua ho, noi dong doi khong bao gio toi, va thay lien tiep 5 lan
                if new and (abs(x) < 2.95 and abs(y) < 2.95 or x * self.m < 1.2):
                    continue
                up, mx = abs(x) < 2.95 and abs(y) < 2.95, x * self.m
                # TR khong len L1/L2 va khong roi nua san cua minh; BR sau khi len L1 thi o tren do. Doi thu chi duoc ghi nhan khi da thay ben nua san cua ho
                if q['tr'] and up or k == 'foeTR' and mx < 0.3 or k == 'mate' and mx > 0.3 and not up or k == 'foeBR' and mx < 0.3 and not up:
                    continue
                # TR tim BR: tam xe khong bao gio nam trong o thap; thap thieu Sky chua khop o khoi hay bi nhan nham la BR (p2 xanh: trao bong cham 6 s)
                if k == 'mate' and not q['tr'] and any(math.hypot(x - a, y - b) < 0.24 for a, b in [(c.x, c.y) for c in self.cells if c.name[0] in 'LC'] + [(self.m * 2.71, -2.71), (self.m * 2.71, 2.71)]):      # ca hai goc L1 rieng cua doi thu (khong co trong cells): thap cua ho bi nham la BR, TR cho 30 s (loat9/08)
                    continue
                d = math.hypot(x - q['p'][0], y - q['p'][1])
                lim = 0.7 + 3.5 * min(t - q['t'], 6.0) if q['t'] is not None else 9.0 if new else 1.2 if t < 8 else 9.0
                if d < min(lim, bd):
                    best, bd = r, d
            if new:
                if best is None or math.hypot(best[0][0] - q['p'][0], best[0][1] - q['p'][1]) > 0.6:
                    q['n'] = 0
                q['n'] = q.get('n', 0) + (best is not None)
                if best is not None:
                    q['p'], q['on'] = np.array(best[0]), q['n'] >= 5
                    if not q['on']:
                        continue
            if best is not None:
                free = [r for r in free if r is not best]
                q['p'], q['t'], q['on'] = np.array(best[0]), t, True
                q['z'] = best[1]
                if abs(best[0][0]) < 2.9 and abs(best[0][1]) < 2.9:
                    q['up'] = True

    def _foe_up(self, F):
        """BR doi thu tren L1/L2: o day ngoai cac thap da biet (o khoi) va chinh minh thi chi con no, nen vai diem lidar cung du."""
        q, t = self.trk.get('foeBR'), self.t
        if q is None or t < 5.0 or not self.duel:
            return
        l2 = (np.abs(F[:, 0]) < 1.86) & (np.abs(F[:, 1]) < 1.56)
        g = np.where(l2, 0.9, 0.6)
        k = (np.abs(F[:, 0]) < 2.95) & (np.abs(F[:, 1]) < 2.95) & (F[:, 2] > g + 0.10) & (np.hypot(F[:, 0] - self.p[0], F[:, 1] - self.p[1]) > 0.52)
        P, g = F[k], g[k]
        # cho dat thap: diem cua khoi (ke ca khi o chua nhan ra khoi) khong phai xe; tam xe khong bao gio vao day. Hai goc L1 ben doi thu khong co trong cells
        for x, y in [(c.x, c.y) for c in self.cells if c.name[0] in 'LC'] + [(self.m * 2.71, -2.71), (self.m * 2.71, 2.71)]:
            k = (np.abs(P[:, 0] - x) > 0.26) | (np.abs(P[:, 1] - y) > 0.26)
            P, g = P[k], g[k]
        # gom thanh vai cum; cum nam yen lau la khoi roi / thap do (hoac doi thu chet may), cum nao dong moi la doi thu dang chay
        L = []
        for _ in range(4):
            if len(P) < 4:
                break
            C = P[:: len(P) // 90 + 1]
            I = (np.abs(P[None, :, 0] - C[:, None, 0]) < 0.42) & (np.abs(P[None, :, 1] - C[:, None, 1]) < 0.42)
            n = I.sum(1)
            b = int(np.argmax(n))
            if n[b] < 4:
                break
            m = np.median(P[I[b]], 0)
            k = (np.abs(P[:, 0] - m[0]) < 0.48) & (np.abs(P[:, 1] - m[1]) < 0.48)
            W, h = P[k], float((P[k, 2] - g[k]).max())
            P, g = P[~k], g[~k]
            if len(W) < 4:
                continue
            lo, hi = np.percentile(W[:, :2], 4, 0), np.percentile(W[:, :2], 96, 0)
            c = (lo + hi) / 2
            for a in (0, 1):                                # chi thay mat gan: tam = mat gan + 0.3 m
                if h > 0.42 and hi[a] - lo[a] < 0.5:
                    c[a] = lo[a] + 0.29 if self.L[a] < lo[a] else hi[a] - 0.29 if self.L[a] > hi[a] else c[a]
            o = min(self.junk, key=lambda o: math.hypot(o['p'][0] - c[0], o['p'][1] - c[1]), default=None)
            if o is None or math.hypot(o['p'][0] - c[0], o['p'][1] - c[1]) > 0.25:
                o = dict(p=c, t0=t, n=0)
                self.junk.append(o)
            o.update(t=t, n=o['n'] + 1, h=max(h, o.get('h', 0.0)))
            home = abs(c[0] - self.m * 2.41) < 0.35 and abs(c[1] + 1.12) < 0.35 and h > 0.6      # cho doi thu dung cho hang: dung yen lau van la no
            L.append((c, len(W), h, o['n'] > 25 and t - o['t0'] > 8.0 and not home))
        self.junk = [o for o in self.junk if t - o['t'] < (15.0 if o['n'] > 25 else 1.0)]
        age = t - q['t'] if q['on'] and q['t'] is not None else 99.0
        far = lambda c: math.hypot(c[0] - q['p'][0], c[1] - q['p'][1])
        # nong co cot nang luon cao hon 0.6 m; mot khoi Earth roi chi 0.35 m. Vat nam yen chi la doi thu neu dang theo doi dung no
        R_ = [r for r in L if r[2] > 0.42 and (not r[3] or q['on'] and far(r[0]) < 0.4) and (far(r[0]) < 0.8 + 3.5 * age or r[1] >= 25 and age > 0.5)]
        if len(R_) > 1 and any(not r[3] for r in R_):
            R_ = [r for r in R_ if not r[3]]
        if not R_:
            q['n'] = q.get('n', 0) if q['on'] else 0
            return
        c = (min(R_, key=lambda r: far(r[0])) if age < 1.0 else max(R_, key=lambda r: r[1]))[0]
        if not q['on']:
            q['n'] = q.get('n', 0) + 1
            if q['n'] < 3:
                return
        q.update(p=c, t=t, on=True, up=True, z=0.9 if abs(c[0]) < 1.55 and abs(c[1]) < 1.55 else 0.6)

    # ---------- camera ----------
    def image(self, t, I, draw=None):
        """I: anh (cao, rong, 3) RGB. Doc mau khoi Sky (o kho, tren thap), mau cot Earth va kiem tra bong Mustika bang xu ly anh (camera.py).
        Lidar cho biet khoi nam o dau, camera cho biet no mau gi. draw: anh de ve ket qua len (video, bao cao)."""
        q = self.ins.at(t)
        if q is None or abs(q[0] - t) > 0.021:
            return
        view, M = camera.View(Rz(q[3]) @ q[4], q[1]), camera.segment(I)
        O = view.O
        def mark(Q, col, txt=''):
            if draw is not None and Q is not None:
                k = np.round(Q).astype(np.int32)
                cv2.polylines(draw, [k], True, (0, 0, 0), 4); cv2.polylines(draw, [k], True, col, 2)
                if txt:
                    for c_, w_ in (((0, 0, 0), 3), (col, 1)):
                        cv2.putText(draw, txt, (int(k[:, 0].min()), int(k[:, 1].min()) - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c_, w_, cv2.LINE_AA)
        TEN = {1: 'do', -1: 'xanh'}
        SAC = {1: (255, 90, 90), -1: (90, 170, 255), 0: (200, 200, 200)}
        for c in self.cells:
            d = math.hypot(c.x - O[0], c.y - O[1])
            if not c.full:
                continue
            if c.name[0] == 'K' and abs(c.top - 0.2) < 0.01 and d < 2.6:
                w, Q = camera.sky_top(M, view, c.x, c.y, c.yaw, c.top)
                if w:                                        # bo phieu: thinh thoang tay robot che mot goc lam doc nham
                    c.vote[w] = c.vote.get(w, 0) + 1
                    v = sorted(c.vote.items(), key=lambda a: -a[1])
                    c.red = v[0][0] if v[0][1] >= 3 and (len(v) < 2 or v[0][1] >= 2 * v[1][1]) else None
                    c.t_col = t
                    mark(Q, (120, 255, 120), 'Sky do->%s%s' % ('+-'[sum(w) < 0], 'xy'[w[0] == 0]))
                self.read.append(('K', c.name, t, w, d)) if self.keep and Q is not None else None
            if c.name[0] not in 'LC' or c.top < c.base + 0.65 or d > 4.5:
                continue
            w, Q = camera.column(M, view, c.x, c.y, c.yaw, c.base + 0.03, c.base + 0.67)
            c.team = w or c.team
            mark(Q, SAC[w], 'cot ' + TEN[w] if w else '')
            if c.top < c.base + 0.85:
                continue
            w, Q = camera.sky_side(M, view, c.x, c.y, c.yaw, c.top)
            if w:
                c.cn = c.cn + 1 if c.color == w else 1
                c.color, c.t_col = w, t
                mark(Q, SAC[w], 'Sky ' + TEN[w])
            self.read.append(('S', c.name, t, w, d)) if self.keep and Q is not None else None
        for p, (u, v, r) in camera.balls(M, view):
            if draw is not None:
                cv2.circle(draw, (int(u), int(v)), int(r) + 2, (255, 255, 0), 2)
                cv2.putText(draw, 'Mustika %.2f m' % np.linalg.norm(p - O), (int(u - r), int(v - r) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1, cv2.LINE_AA)
            self.read.append(('B', tuple(p), t, 1, float(np.linalg.norm(p - O)))) if self.keep else None
        if self.cand and t - self.cand[3] < 0.3 and (camera.yellow_at(M, view, self.cand[:3]) or 0.0) > 0.5:
            self.t_yel = t
        if self.ball and t - self.ball[4] < 0.3:             # lidar thay hinh cau: camera phai thay mau vang o dung cho do
            y = camera.yellow_at(M, view, self.ball[:3])
            self.not_yellow = 0 if y is None or y > 0.15 else self.not_yellow + 1
            if self.not_yellow >= 3:                         # 3 anh lien tiep khong vang: tay robot hoac khoi, khong phai bong
                self.ball = None
        else:
            self.not_yellow = 0
