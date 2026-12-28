"""Perception from 3D lidar + camera: blocks / columns / towers in the field cells, the block in the hand, other robots, Sky block colours.
Pure numpy + OpenCV, no ROS dependency: shared by perceive_node and offline analysis (tools/eval_sensors.py).
Principle: a cell counts as EMPTY only when lidar rays pass through it; if occluded, the old memory is kept."""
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


P0 = np.diag([0.012 ** 2, 0.012 ** 2, 0.03 ** 2])          # blocks set up in advance: trust the drawing to 1 cm
SYS = np.diag([0.0015 ** 2, 0.0015 ** 2, 0.004 ** 2])       # systematic error per scan (does not shrink with more points)
PRO = np.diag([0.0004 ** 2, 0.0004 ** 2, 0.001 ** 2])


WATCH = bool(os.environ.get('WATCH'))

class Cell:
    """A place that may hold a stack of blocks. x, y: centre; h: half side of the lowest block; tops: possible top heights."""
    def __init__(self, name, x, y, base, h, tops, full, r):
        self.name, self.x0, self.y0, self.base, self.h, self.tops, self.r = name, x, y, base, h, tops, r
        self.x, self.y, self.yaw, self.top = x, y, 0.0, (full or 0.0)
        self.full = bool(full)
        self.live = name[0] != 'E' and name[0] != 'K'      # cell where new blocks may be brought
        self.lump = 0.0                  # top of the unrecognised object in the cell (0 = none)
        self.P = P0.copy()               # covariance (x, y, angle)
        self.t_still = -9.0              # standing still (and untouched) since when
        self.t_seen = -9.0               # last time the cell was clearly seen
        self.away, self.jump, self.tn = 0, 0, 0
        self.moved = None                # new place (x, y, count, time) waiting for confirmation
        self.color, self.cn, self.t_col = 0, 0, -9.0
        self.vote = {}
        self.sky = None                  # Sky block on top of the tower: (x, y, angle, point count, time), measured separately because it may be off from the column below
        self.team = 0                    # Earth column colour: +1 red, -1 blue, 0 unknown (read by the camera)
        self.red = None                  # direction of the red half of a Sky block still in storage (read by the camera)

    def forget(self):
        self.x, self.y, self.yaw, self.P, self.full, self.top, self.color, self.cn = self.x0, self.y0, 0.0, P0.copy(), False, 0.0, 0, 0


def make_cells(m):
    """m = +1 red team, -1 blue team (x mirrored)."""
    C = [Cell(f'E{i}{j}', m * earth_col(i, j)[0], earth_col(i, j)[1], 0.0, EH, (0.35, 0.70), 0.70, 0.08) for j in range(2) for i in range(5)]
    C += [Cell(f'K{c}{r}', q['x'], q['y'], 0.0, SH, (0.20, 0.40), 0.20, 0.10) for (c, r), q in sky_blocks().items()]
    C += [Cell('TE', m * -3.38, -1.02, 0.6, EH, (0.95, 1.30), None, 0.12), Cell('TS', m * -3.46, -1.475, 0.6, SH, (0.80, 1.00), None, 0.09),
          Cell('XS', m * -3.46, -1.69, 0.6, SH, (0.80, 1.00), None, 0.09)]          # where TR puts the spare Sky pair (strategy.TX)
    C += [Cell(k, m * x, y, z, EH, (z + 0.35, z + 0.70, z + 0.90), None, 0.15) for k, (x, y, z) in SPOTS.items()]
    return C


def fit_box(Q, x, y, yaw, h, top, L, sp=0.03, sy=0.04, sig=0.007, edge=True):
    """Fits a square box with half side h and top height top to points Q. L: lidar position. Returns (x, y, yaw, variance, fitted points, points inside the box)."""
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
            e = np.abs(o) - h                       # points on this face but sticking out past its edge: pull the box along the face
            k = (np.abs(r) < 0.02) & (e > 0) & (e < 0.06)
            if edge and k.any():
                ax = np.array([-s, c]) if nx == c and ny == s else np.array([c, s])
                A[:2, :2] += k.sum() * np.outer(ax, ax)
                b[:2] -= ax * np.copysign(e[k], o[k]).sum()
        if len(T):                                  # points on the top: only constrain it not to stick out past the edges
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
    # covariance from the measured points only: a direction with no visible face (e.g. only one face visible, sliding along it) gets a very large variance
    A -= np.diag([(sig / sp) ** 2 - (sig / 0.12) ** 2, (sig / sp) ** 2 - (sig / 0.12) ** 2, (sig / sy) ** 2 - (sig / 0.3) ** 2])
    return x, y, yaw, sig ** 2 * np.linalg.inv(A) + SYS, n, inside


class Vision:
    def __init__(self, robot):
        self.robot = robot
        self.m = 1.0 if robot.endswith('red') else -1.0
        self.map = Map()
        self.ins = Ins(*START[robot])
        tr = '_TR_' in robot                                # TR needs the block storage + Transfer; BR needs the Transfer + 8 tower cells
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
        self.err = None                                     # latest computation error, printed by perceive_node
        self.emp = 0                                        # TR: consecutive scans that SEE THROUGH the ball's place in the cradle (truly empty, not occluded)
        self.hb = None                                      # BR: offset of the ball centre from the hand centre (forward, left, up) and time of measurement
        self.ball, self.near_ball = None, 0                 # Mustika ball: [x, y, z, point count, time, still since]; number of times the ball pole was clearly seen without the ball
        self.junk = []                                      # foreign objects on L1/L2: dropped blocks, fallen towers, the opponent
        self.cand, self.t_yel = None, -9.0                  # sphere-like object the lidar just saw; time the camera confirmed it is yellow
        self.not_yellow = 0                                 # consecutive images in which the camera sees no yellow where the lidar reports a ball
        self.keep, self.read = False, []                    # record every image reading (for evaluation only)
        self.duel, self.dn = False, 0                       # is there an opponent on the field

    # ---------- arm geometry ----------
    def tool(self):
        """(disc centre x, disc centre z, inner face of the left finger, right finger) in the body frame."""
        j = self.j
        return 0.10 + j.get('slide_joint', 0.0), 0.21 + j.get('lift_joint', 0.0), 0.15 + j.get('left_finger_joint', 0.0), \
            0.15 + min(j.get('right_finger_joint', 0.0), j.get('right_upper_joint', 0.0))

    def selfmask(self, B):
        """Which points belong to the robot itself (body, column, arm)."""
        x, y, z = B[:, 0], B[:, 1], B[:, 2]
        xc, zd, gl, gr = self.tool()
        ay = np.abs(y)
        me = (np.abs(x) < 0.345) & (ay < 0.345)
        if gl + gr <= 0.362:                                # gripping: only the rear face of the block lies above the robot's nose (when the hand is empty this zone is wide)
            me &= ~((x > 0.24) & (ay < 0.15) & (z > 0.23))
        za = zd + self.arm_h - 0.02
        me |= (x > -0.40) & (x < xc - 0.19) & (ay < 0.27) & (np.abs(z - za) < 0.055)
        fk = self.j.get('left_fork_joint', 0.0)
        fin = (z > zd - 0.075) & (z < zd + max(self.arm_h, 0.285) + 0.045)
        me |= fin & (x > xc - 0.28) & (x < xc + (0.09 if self.arm_h > 0.3 else 0.07)) & (((y > gl - 0.006) & (y < gl + 0.055)) | ((y < -gr + 0.006) & (y > -gr - 0.055)))
        if fk < -0.1:                                   # ball cradle pointing forward (while rotating, mask the whole zone it sweeps)
            me |= (z < zd + 0.185) & (z > zd + (0.115 if fk < -1.45 else -0.06)) & (x > xc) & (x < xc + 0.27) & (((y > gl - 0.006) & (y < gl + 0.06)) | ((y < -gr + 0.006) & (y > -gr - 0.06)))
        return me

    # ---------- one scan ----------
    def scan(self, t, rng, fix=True):
        """rng: range image (layer, ray). Returns True if usable."""
        rng = np.array(rng)
        rng[:, self.seam] = 0.0                             # rays at the image seams of gpu_lidar: ~35% of the time a wrong range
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
        f[a] = 0.0                                          # rays hitting our own body / arm: treat as occluded
        rng[ok] = f
        lab = self.map.label(W)
        k = (lab == 0) & (np.abs(W[:, 0]) < 5.6) & (np.abs(W[:, 1]) < 5.6) & (W[:, 2] > 0.03) & (W[:, 2] < 2.2)
        Q = W[k]
        L = R @ LIDAR + p
        self.R, self.p, self.L, self.rng, self.t = R, p, L, rng, t
        used = np.zeros(len(Q), bool)
        self._hand(F[k], used)
        keep = used.copy()                                  # block in the hand: belongs to no cell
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
        """Rays through the inside of the object (x, y, z0..z1): (points passing through, points hitting near it, points occluded)."""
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
        H = self.L + (self.dir[j, i] * d[:, None]) @ self.R.T      # does the nearest ray really pass inside the block (at the far cells the lidar layers are a hand's breadth apart)
        v = (np.abs(H[:, 0] - x) < 0.85 * h) & (np.abs(H[:, 1] - y) < 0.85 * h) & (H[:, 2] > z0 + 0.03) & (H[:, 2] < z1 - 0.03)
        r, d = self.rng[j[v], i[v]], d[v]
        th = r > d + h * 0.6 + 0.05
        oc = r < d - h * 1.8 - 0.05
        return int(th.sum()), int((~th & ~oc).sum()), int(oc.sum())

    def rays(self, tang, tia, v0=-1.05, v1=0.40):
        """Ray directions (same as the lidar declared in the urdf)."""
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
            if th + hit >= 3 and th > 1.5 * hit:             # seen through: no longer at the old place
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
            if abs(zt - c.top) > 0.01:                       # one layer more or less: confirm twice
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
                    # only field cells (live): storage columns are often occluded with only a few points left
                    if c.live and self._relocate(c, Q):      # rays neither occluded nor passing through, yet no points around the old place: the recorded cell is off from both column faces (loat7/04: 14 cm off, BR waited the whole match)
                        i = self._pts(Q, c.x, c.y, h + 0.05, c.base + 0.03, c.top + 0.02)
                        used[i[self._in(Q[i], c, 0.03)]] = True
                return
            low = min(c.top, c.base + 0.70) if h == EH else c.top
            # storage column recorded > 3 cm off: once the robot is close, remeasure the whole cell. If off by > 5 cm the face towards the robot is outside the point search window,
            # and the box fit can never pull it back (loat9/10: E00 66 mm off from second 59 until the grip, TR nudged the column over)
            if c.name[0] == 'E' and dist < 2.8 and math.hypot(c.x - c.x0, c.y - c.y0) > 0.03 and self._relocate(c, Q):
                i = self._pts(Q, c.x, c.y, h + 0.05, c.base + 0.03, c.top + 0.02)
                used[i[self._in(Q[i], c, 0.03)]] = True
                return
            if not c.live:                                   # points of the neighbouring block must not pull this one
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
            if ins > 0.25 * n or n < 4 or loose >= 5 or n < 0.5 * len(P):       # no fit: the block may have moved
                if self._relocate(c, Q):
                    used[i[self._in(P, c, 0.03)]] = True
                    return
            if n >= 4 and ins <= 0.25 * n:
                z, Pp = np.array([x - c.x, y - c.y, yaw - c.yaw]), c.P + PRO
                Si = np.linalg.inv(Pp + v)
                if z @ Si @ z > 25.0 and math.hypot(z[0], z[1]) > 0.006:      # really moved (judged only along the measurable directions)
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
        """True centre of the Sky block on top of the tower, measured only when standing close (about to flip)."""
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
        b = np.nonzero(k >= k.max() - 0.5)[0]                # several centres with equal scores: take the middle
        x, y = float(gx[b].mean()), float(gy[b].mean())
        x, y, yaw, v, n, ins = fit_box(P, x, y, 0.0, SH, c.top, self.L, sp=0.05, sy=0.25)
        if n >= 8 and ins <= 0.25 * n and abs(x - c.x) < 0.17 and abs(y - c.y) < 0.17 and abs(yaw) < 0.6 and max(v[0, 0], v[1, 1]) < 0.02 ** 2:
            c.sky = (x, y, yaw, n, self.t)

    def _in(self, P, c, mar):
        s, k = math.sin(c.yaw), math.cos(c.yaw)
        dx, dy = P[:, 0] - c.x, P[:, 1] - c.y
        return (np.abs(k * dx + s * dy) < c.h + mar) & (np.abs(-s * dx + k * dy) < c.h + mar)

    def _level(self, c):
        """Current top of the stack in cell c: the highest layer hit by rays."""
        top, lay = c.top, [c.base, *c.tops]
        for a, b in zip(lay, lay[1:]):
            th, hit, oc = self._thru(c, c.x, c.y, a, b, c.h if b - a > 0.3 else SH)
            if th + hit < 3:                                 # not clearly seen: keep as before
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
        """The block no longer fits its old place: find the new one. The same place must be seen in 3 consecutive scans before switching
        (TR passing close behind a column once made it 'jump' 11 cm in one scan, and BR knocked the column over)."""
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
        """Finds a new block in the cell: tries several centres and scores them by the visible box faces."""
        h = c.h
        i = self._pts(Q, c.x0, c.y0, c.r + h, c.base + 0.04, c.tops[-1] + 0.02)
        i = i[~self.fly[i]]
        c.lump = 0.0
        if len(i) < 8:
            return False
        if not c.live and len(i):
            for q in self.cells:                             # drop points already belonging to the neighbouring block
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
        # height: the highest layer with points well inside the box top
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
        """Held block: where its rear face (towards the robot) is relative to the disc centre, measured along the arm. B: points in the body frame."""
        xc, zd, gl, gr = self.tool()
        self.hand = None
        if gl + gr > 0.362:                                 # hand open
            return
        lo = 0.19 if gl + gr > 0.30 else 0.11               # gripping (or surrounding) an Earth / Sky block
        k = (B[:, 1] < gl + 0.03) & (B[:, 1] > -gr - 0.03) & (np.abs(B[:, 0] - xc) < 0.24) & (B[:, 2] > zd - lo) & (B[:, 2] < zd + 0.62)
        he = EH if gl + gr > 0.30 else SH
        f = k & (B[:, 1] < gl - 0.025) & (B[:, 1] > -gr + 0.025) & (np.abs(B[:, 0] - xc + he) < 0.13) & (B[:, 2] > zd - 0.8 * he) & (B[:, 2] < zd + (0.48 if he > 0.15 else 0.085))
        if f.sum() >= 6:                                    # rear face: the plane (possibly tilted) with the most points
            x, h, best = B[f, 0] + he - xc, B[f, 2] - zd, (0, 0, 0.0)
            for s in (np.arange(-10, 11) * 0.025 if he > 0.15 and np.ptp(h) > 0.25 else (0.0,)):        # slope along the height: -14..14 degrees
                q = np.sort(x - s * h)
                # TR retracts its arm fast and a Sky block sometimes slips 8 cm in the gripper: with a 7.5 cm limit it is 'not seen', gets stacked 8 cm off, falls, and the robot runs over it and tips
                q = q[np.abs(q) < (0.12 if he < 0.15 and '_TR_' in self.robot else 0.075)]
                if len(q):
                    n = np.searchsorted(q, q + 0.014) - np.arange(len(q))
                    i = int(n.argmax())
                    if n[i] * (1 - 0.2 * abs(s)) > best[0]:
                        best = (n[i] * (1 - 0.2 * abs(s)), n[i], float(np.median(q[i:i + n[i]])), s)
            if best[1] >= 6:
                _, n, o, s = best
                for _ in range(2 if s or n >= 25 else 0):   # refined by least squares on the points of the plane
                    g = np.abs(x - s * h - o) < 0.012
                    if he < 0.15 or np.ptp(h[g]) < 0.2:
                        break
                    s, o = np.polyfit(h[g], x[g], 1)
                self.hand = (float(o + he * (np.hypot(1.0, s) - 1.0)), int(n), float(np.arctan(s)))      # (offset along the arm at disc height, point count, forward lean angle)
            if WATCH:                                       # log: point layers (mm) by height
                b, h = 1000 * x, B[f, 2]
                self.dbg = ' '.join('%.2f:%d/%.0f..%.0f' % (z, m.sum(), *np.percentile(b[m], [10, 90])) for z in np.arange(0.0, 1.3, 0.1) for m in [(h >= z) & (h < z + 0.1)] if m.sum())
        used |= k

    def _extra(self, Q, used):
        """A foreign object (another robot's arm...) is right next to a block waiting to be taken: do not count it as settled yet."""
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

    # ---------- Mustika ball ----------
    BR, PIL_BALL, HB = 0.105, (0.0, 4.25, 0.558), (-3.29, -1.61)      # radius; ball on the pole; waiting place for the handover on the Transfer
    def _ball(self, Q, B):
        """Finds a sphere of radius 0.105. TR: on the ball pole, or in the cradle. BR: the ball TR holds out at the Transfer."""
        c = None
        if '_TR_' in self.robot:
            xc, zd, gl, gr = self.tool()
            if gl + gr < 0.19:                               # cradle closed: the ball must be 0.19 ahead of the disc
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
            if 0.185 < gl + gr < 0.23:                       # gripping: if it is the ball, how far its centre is from the hand centre
                h = np.array([xc, (gl - gr) / 2, zd])
                q = self._sphere(B, h, (0.07, 0.02, 0.05), 10)
                if q:
                    self.hb = (*(q[0] - h), self.t)
            a = np.array([self.m * self.HB[0], self.HB[1], 0.96])
            # a 35 cm block column (placed or still in TR's hand) has points right at the Transfer floor or above TR's fingers (1.18); a ball does not
            q = Q[(np.abs(Q[:, 0] - a[0]) < 0.24) & (np.abs(Q[:, 1] - a[1]) < 0.16)][:, 2]
            col = int((((q > 0.64) & (q < 0.72)) | ((q > 1.23) & (q < 1.45))).sum())
            if os.environ.get('BALL_DEBUG') and self.ball:
                print('    handover: %d points of a column' % col, flush=True)
            if col < 8 and math.hypot(self.L[0] - a[0], self.L[1] - a[1]) < 2.6:
                c = self._sphere(Q, a, (0.12, 0.12, 0.06), 10)       # real ball: 50-60 points; TR's arm, or a partly hidden ball: 12-20 points
                self.cand = (*c[0], self.t) if c else None
                if c and c[1] < 28 and self.t - self.t_yel > 0.6:    # few points: believe it only if the camera sees yellow exactly there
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
        """BR's arm hides almost the whole ball: the horizontal position is known (the ball is in the cradle), only measure how high the ball is above the cradle (-1..+5 cm)."""
        P = Q[(np.abs(Q - a) < self.BR + 0.06).all(1)]
        if len(P) < 6:
            return None
        zs = np.arange(-0.010, 0.0501, 0.005)
        d = np.linalg.norm(P[None] - (a + np.stack([0 * zs, 0 * zs, zs], 1))[:, None], axis=2)
        s = (np.abs(d - self.BR) < 0.010).sum(1) - 1.0 * (d < self.BR - 0.02).sum(1)
        k = s >= s.max() - 0.5
        if s.max() < 6 or np.ptp(zs[k]) > 0.016:                # unclear
            return None
        return a + np.array([0, 0, zs[k].mean()]), int(s.max())

    def _sphere(self, Q, a, w, need):
        """Centre of the sphere that fits the most points around a (at most w away). Returns (centre, point count) or None."""
        P = Q[(np.abs(Q - a) < np.array(w) + self.BR + 0.015).all(1)]
        if len(P) < need:
            return None
        P = P[:: len(P) // 220 + 1]
        dbg = os.environ.get('BALL_DEBUG') and int(self.t * 2) != getattr(self, '_db', 0)
        if dbg:
            self._db = int(self.t * 2)
            print('  BALL %s t%.2f L(%.2f %.2f) points %d, z %.2f..%.2f' % (self.robot, self.t, self.L[0], self.L[1], len(P), P[:, 2].min(), P[:, 2].max()), flush=True)
        G = np.stack(np.meshgrid(*[np.arange(-v, v + 1e-6, 0.02) for v in w], indexing='ij'), -1).reshape(-1, 3) + a
        d = np.linalg.norm(P[None] - G[:, None], axis=2)
        s = (np.abs(d - self.BR) < 0.013).sum(1) - 1.5 * (d < self.BR - 0.03).sum(1)
        b = s >= s.max() - 0.5
        c = G[b].mean(0)
        for _ in range(8):                                  # refinement: the radius is known, find only the centre
            v = P - c
            d = np.linalg.norm(v, axis=1) + 1e-9
            g = np.abs(d - self.BR) < 0.016
            if g.sum() < need:
                return None
            J = v[g] / d[g][:, None]
            c = c + np.linalg.solve(J.T @ J + 0.02 * g.sum() * np.eye(3), J.T @ (d[g] - self.BR))
        d = np.linalg.norm(P - c, axis=1)
        if dbg:
            print('    centre (%.3f %.3f %.3f) on surface %d, inside %d' % (*c, (np.abs(d - self.BR) < 0.014).sum(), (d < self.BR - 0.03).sum()), flush=True)
        n, ins = int((np.abs(d - self.BR) < 0.014).sum()), int((d < self.BR - 0.03).sum())
        return (c, n) if n >= need and ins <= 0.15 * n and (np.abs(c - a) < np.array(w) + 0.02).all() else None

    # ---------- robot khac ----------
    def _robots(self, F):
        t = self.t
        out = []
        if not self.duel:                                   # start area + corridor on the other side: apart from the opponent robot nothing is taller than 0.25 m (9 m away, only 4-10 rays hit per scan)
            mx = F[:, 0] * self.m
            n = int(((mx > 2.5) & (mx < 5.45) & (F[:, 1] < -3.4) & (F[:, 1] > -5.45) & (F[:, 2] > 0.25)).sum())
            self.dn = self.dn + 1 if n >= 4 else 0
            if self.dn >= 3:
                self.duel = True
                q = self.trk.get('foeBR')
                if q and not q['on']:
                    q.update(on=True, t=t, z=0.0)           # standing at (or just left) the start
        F = F[F[:, 1] < 4.2]                                 # two Earth storages, Mustika ball: not robots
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
                for a in (0, 1):                             # only the near face is visible: centre = near face + 0.3 m
                    if hi[a] - lo[a] < 0.5:
                        c[a] = lo[a] + 0.29 if self.L[a] < lo[a] else hi[a] - 0.29 if self.L[a] > hi[a] else c[a]
                out.append((c, float(g), len(P)))
        self.seen_robots = out
        try:
            self._foe_up(F)
        except Exception as e:                              # losing track of the opponent is better than crashing the whole perception program (the robot would drive blind and tip)
            self.err = f'_foe_up: {type(e).__name__}: {e}'
        free = list(out)
        for k, q in self.trk.items():
            if k == 'foeBR':                                # tracked separately in _foe_up
                continue
            best, bd = None, 9.0
            new = k != 'mate' and not q['on']
            for r in free:
                x, y = r[0]
                # first time: the opponent must be on the ground (not on L1/L2) deep in its own half, where a teammate never goes, and seen 5 times in a row
                if new and (abs(x) < 2.95 and abs(y) < 2.95 or x * self.m < 1.2):
                    continue
                up, mx = abs(x) < 2.95 and abs(y) < 2.95, x * self.m
                # TR never goes onto L1/L2 nor leaves its own half; BR stays on L1 once it is up there. An opponent is registered only after being seen in its own half
                if q['tr'] and up or k == 'foeTR' and mx < 0.3 or k == 'mate' and mx > 0.3 and not up or k == 'foeBR' and mx < 0.3 and not up:
                    continue
                # TR looking for BR: the robot centre is never inside a tower cell; a tower without its Sky that is not yet recognised is often mistaken for BR (p2 blue: ball handover 6 s late)
                if k == 'mate' and not q['tr'] and any(math.hypot(x - a, y - b) < 0.24 for a, b in [(c.x, c.y) for c in self.cells if c.name[0] in 'LC'] + [(self.m * 2.71, -2.71), (self.m * 2.71, 2.71)]):      # both private L1 corners of the opponent (not in cells): their towers were mistaken for BR and TR waited 30 s (loat9/08)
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
        """Opponent BR on L1/L2: up here, apart from the known towers (block cells) and ourselves, it is the only thing, so a few lidar points are enough."""
        q, t = self.trk.get('foeBR'), self.t
        if q is None or t < 5.0 or not self.duel:
            return
        l2 = (np.abs(F[:, 0]) < 1.86) & (np.abs(F[:, 1]) < 1.56)
        g = np.where(l2, 0.9, 0.6)
        k = (np.abs(F[:, 0]) < 2.95) & (np.abs(F[:, 1]) < 2.95) & (F[:, 2] > g + 0.10) & (np.hypot(F[:, 0] - self.p[0], F[:, 1] - self.p[1]) > 0.52)
        P, g = F[k], g[k]
        # tower places: points of blocks (even if the cell has not recognised them yet) are not a robot; a robot centre is never there. The opponent's two L1 corners are not in cells
        for x, y in [(c.x, c.y) for c in self.cells if c.name[0] in 'LC'] + [(self.m * 2.71, -2.71), (self.m * 2.71, 2.71)]:
            k = (np.abs(P[:, 0] - x) > 0.26) | (np.abs(P[:, 1] - y) > 0.26)
            P, g = P[k], g[k]
        # group into a few clusters; a cluster lying still for long is a dropped block / fallen tower (or a dead opponent), a moving one is the opponent driving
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
            for a in (0, 1):                                # only the near face is visible: centre = near face + 0.3 m
                if h > 0.42 and hi[a] - lo[a] < 0.5:
                    c[a] = lo[a] + 0.29 if self.L[a] < lo[a] else hi[a] - 0.29 if self.L[a] > hi[a] else c[a]
            o = min(self.junk, key=lambda o: math.hypot(o['p'][0] - c[0], o['p'][1] - c[1]), default=None)
            if o is None or math.hypot(o['p'][0] - c[0], o['p'][1] - c[1]) > 0.25:
                o = dict(p=c, t0=t, n=0)
                self.junk.append(o)
            o.update(t=t, n=o['n'] + 1, h=max(h, o.get('h', 0.0)))
            home = abs(c[0] - self.m * 2.41) < 0.35 and abs(c[1] + 1.12) < 0.35 and h > 0.6      # the opponent's waiting place for goods: still the opponent even if it stands for long
            L.append((c, len(W), h, o['n'] > 25 and t - o['t0'] > 8.0 and not home))
        self.junk = [o for o in self.junk if t - o['t'] < (15.0 if o['n'] > 25 else 1.0)]
        age = t - q['t'] if q['on'] and q['t'] is not None else 99.0
        far = lambda c: math.hypot(c[0] - q['p'][0], c[1] - q['p'][1])
        # the chassis with its lift column is always taller than 0.6 m; a dropped Earth block is only 0.35 m. A still object is the opponent only if we were already tracking it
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
        """I: image (height, width, 3) RGB. Reads Sky block colours (storage, towers), Earth column colours and checks the Mustika ball by image processing (camera.py).
        The lidar says where a block is, the camera says what colour it is. draw: image to draw the results on (video, report)."""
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
        TEN = {1: 'red', -1: 'blue'}
        SAC = {1: (255, 90, 90), -1: (90, 170, 255), 0: (200, 200, 200)}
        for c in self.cells:
            d = math.hypot(c.x - O[0], c.y - O[1])
            if not c.full:
                continue
            if c.name[0] == 'K' and abs(c.top - 0.2) < 0.01 and d < 2.6:
                w, Q = camera.sky_top(M, view, c.x, c.y, c.yaw, c.top)
                if w:                                        # voting: sometimes the robot's arm hides a corner and causes a misreading
                    c.vote[w] = c.vote.get(w, 0) + 1
                    v = sorted(c.vote.items(), key=lambda a: -a[1])
                    c.red = v[0][0] if v[0][1] >= 3 and (len(v) < 2 or v[0][1] >= 2 * v[1][1]) else None
                    c.t_col = t
                    mark(Q, (120, 255, 120), 'Sky red->%s%s' % ('+-'[sum(w) < 0], 'xy'[w[0] == 0]))
                self.read.append(('K', c.name, t, w, d)) if self.keep and Q is not None else None
            if c.name[0] not in 'LC' or c.top < c.base + 0.65 or d > 4.5:
                continue
            w, Q = camera.column(M, view, c.x, c.y, c.yaw, c.base + 0.03, c.base + 0.67)
            c.team = w or c.team
            mark(Q, SAC[w], 'column ' + TEN[w] if w else '')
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
        if self.ball and t - self.ball[4] < 0.3:             # the lidar sees a sphere: the camera must see yellow exactly there
            y = camera.yellow_at(M, view, self.ball[:3])
            self.not_yellow = 0 if y is None or y > 0.15 else self.not_yellow + 1
            if self.not_yellow >= 3:                         # 3 consecutive images without yellow: a robot arm or a block, not the ball
                self.ball = None
        else:
            self.not_yellow = 0
