"""Tu dinh vi: tich phan IMU (100 Hz) + khop quet lidar 3D voi ban do san (12.5 Hz). Moi thu trong he san that (doi do x<0)."""
import math
import os
from collections import deque
import numpy as np

G = 9.8
LIDAR = np.array([-0.12, -0.30, 0.66])          # vi tri lidar tren than (trung voi urdf)


def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def tilt(x, y, z, w):
    """Quaternion -> phan nghieng (roll, pitch), bo goc huong."""
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return Rz(-np.arctan2(R[1, 0], R[0, 0])) @ R


class Map:
    def __init__(self):
        m = np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'maps', 'field_map.npz'))
        self.idx, self.pl, self.org, self.res = m['idx'], m['planes'].astype(np.float64), m['org'], float(m['res'])
        self.sh = np.array(self.idx.shape)
        # go noi quanh L1 (rong 4 cm, cao 5 cm): hai mat cach nhau 4 cm nen o luoi chi ghi 'gan mep'. Mat trong la moc x duy nhat nhin thay tu kho Sky
        self.lip = [(k, s_ * 2.956, int(np.argmin(np.abs(self.pl[:, k] + s_) + np.abs(self.pl[:, 3] + 2.956) + 9.0 * (np.arange(len(self.pl)) < 2)))) for k in (0, 1) for s_ in (1.0, -1.0)]

    def label(self, W):
        """So hieu mat phang tinh gan moi diem: 0 = khong gan mat nao (khoi, robot), 1 = gan mep, >1 = mat phang."""
        q = np.floor((W - self.org) / self.res).astype(np.int32)
        ok = ((q >= 0) & (q < self.sh)).all(1)
        out = np.ones(len(W), np.uint16)
        q = q[ok]
        out[ok] = self.idx[q[:, 0], q[:, 1], q[:, 2]]
        return out

    def fit(self, B, x):
        """Khop diem B (he than da bo nghieng) voi mat phang san, bat dau tu x = (x, y, z, yaw) do IMU doan. Tra (x, hiep phuong sai, so diem).
        IMU chi troi 1-2 mm giua hai lan quet nen tien nghiem chat, cua so hep: huong nao it mat phang (kho Sky: chi 9 diem) thi khong bi vai diem la keo di 4 cm.
        Neu cua so hep khop duoc qua it diem (vua bi va cham, truot) thi moi thu cua so rong."""
        a = self._fit(B, x, (0.035, 0.022, 0.018), (0.005, 0.005, 0.010, 0.004))
        if a[2] < 0.75 * a[3]:
            b = self._fit(B, x, (0.08, 0.05, 0.03, 0.02), (0.03, 0.03, 0.03, 0.02))
            if b[2] > 1.15 * a[2]:
                a = b
        return a[:3]

    def _fit(self, B, x, gate, sp):
        x0, x = np.asarray(x, float), np.array(x, float)
        pri = (0.008 / np.asarray(sp)) ** 2
        for g in gate:
            H = B @ Rz(x[3]).T
            W = H + x[:3]
            l = self.label(W)
            see = self.pl[:, :3] @ (Rz(x[3]) @ LIDAR + x[:3]) - self.pl[:, 3] > 0.0      # mat quay lung lai lidar thi khong the thay
            see[:2] = False
            m = see[l]
            z = ~m & (W[:, 2] > 0.607) & (W[:, 2] < 0.643) & (np.abs(W[:, 0]) < 2.98) & (np.abs(W[:, 1]) < 2.98)
            if z.any():
                for k, c, i in self.lip:
                    if see[i]:
                        l[z & (np.abs(W[:, k] - c) < g) & (np.abs(W[:, 1 - k]) < 2.92)] = i
                m = see[l]
            p, h, w = self.pl[l[m]], H[m], W[m]
            r = (p[:, :3] * w).sum(1) - p[:, 3]
            k = np.abs(r) < g
            p, h, r = p[k], h[k], r[k]
            J = np.column_stack([p[:, :3], p[:, 1] * h[:, 0] - p[:, 0] * h[:, 1]])
            c = 1.0 / (1.0 + (r / 0.012) ** 2)
            JW = J * c[:, None]
            A = JW.T @ J
            x += np.linalg.solve(A + np.diag(pri), -(JW.T @ r) - pri * (x - x0))
        return x, 6.4e-5 * np.linalg.inv(A + np.diag([0.16, 0.16, 0.16, 0.44])), len(r), int(m.sum())      # hiep phuong sai chi tinh tu lidar (tien nghiem da co trong Ins)


class Ins:
    """Trang thai p, v, yaw. Dung yen luc cho tran: do do lech cua IMU. Sau do tich phan, lidar keo ve dung cho."""
    def __init__(self, x, y, z, yaw):
        self.p, self.v, self.yaw = np.array([x, y, z], float), np.zeros(3), float(yaw)
        self.ba, self.bg = np.zeros(3), 0.0
        self.t = None
        self.h = deque(maxlen=60)                       # (t, p, v, yaw, Rrp)
        self.P = np.array([1e-4, 0.0, 1e-4])            # hiep phuong sai (vi tri, cheo, van toc) dung chung moi truc
        self.Py = 1e-4
        self.n, self.sa, self.sg = 0, np.zeros(3), 0.0
        self.lost, self.gap, self.run = 0, 0.0, 0       # so lan mat goi IMU, khoang mat dai nhat (s), so lan bo lien tiep
        self.odd, self.rej = None, 0                     # lan khop vua bi nghi sai, so lan da bo
        self.R = np.eye(3)
        self.wz = 0.0

    def imu(self, t, q, w, a, rest=False):
        """q, w, a: quaternion (chi lay do nghieng), toc do goc, gia toc trong he than. rest: robot chac chan dang dung yen."""
        if self.t is not None and t <= self.t:
            return False
        dt = 0.0 if self.t is None else min(t - self.t, 0.5)
        gap = max(dt - 0.0125, 0.0)                     # mat goi IMU (may ban): van tich phan du thoi gian, nhung bot tin
        self.lost += gap > 0
        self.gap = max(self.gap, gap)
        self.t = t
        Rrp = tilt(*q)
        a, wz = np.asarray(a, float), (Rrp @ np.asarray(w, float))[2]
        if rest:                                        # do lech = trung binh luc dung yen
            self.n += 1
            self.sa += a - Rrp.T @ np.array([0, 0, G])
            self.sg += wz
            self.ba, self.bg = self.sa / self.n, self.sg / self.n
            self.v[:] = 0.0
        else:
            w0, self.wz = self.wz, wz - self.bg
            self.yaw += (0.5 * (w0 + self.wz) if gap else self.wz) * dt
            self.v += (Rz(self.yaw) @ Rrp @ (a - self.ba) - np.array([0, 0, G])) * dt
            self.p = self.p + self.v * dt
            P, c, V = self.P
            self.P = np.array([P + 2 * c * dt + V * dt * dt, c + V * dt, V + (0.35 * dt) ** 2 + 4e-8])
            self.Py += (0.004 * dt) ** 2 + 4e-9 + (0.5 * abs(self.wz - w0) * gap) ** 2
            if gap:
                self.P[0] += (3.0 * gap * dt) ** 2
                self.P[2] += (3.0 * gap) ** 2
        self.R = Rz(self.yaw) @ Rrp
        self.h.append((t, self.p.copy(), self.v.copy(), self.yaw, Rrp))
        return True

    def at(self, ts):
        """Trang thai da ghi gan luc ts nhat."""
        return min(self.h, key=lambda q: abs(q[0] - ts)) if self.h else None

    def fix(self, ts, x, C):
        """Lidar bao luc ts robot o x = (x, y, z, yaw) voi hiep phuong sai C: sua ca hien tai lan lich su."""
        q = self.at(ts)
        if q is None or abs(q[0] - ts) > 0.021:
            return None
        d = np.asarray(x[:3]) - q[1]
        dy = (x[3] - q[3] + np.pi) % (2 * np.pi) - np.pi
        # IMU chi troi duoi 1-2 mm giua hai lan quet: lidar bao lech hon the nhieu la khop nham (it diem, vat la). Hai lan lien tiep bao giong nhau thi moi tin
        if self.n and max(abs(d[0]), abs(d[1])) > 0.012 + 4 * math.sqrt(self.P[0]) or abs(dy) > 0.012 + 4 * math.sqrt(self.Py):
            o, self.odd = self.odd, np.array([d[0], d[1], dy])
            if (o is None or np.abs(o - self.odd).max() > 0.006) and self.run < 3:
                self.rej += 1
                self.run += 1
                return None
            self.P[0], self.Py = max(self.P[0], d[0] ** 2, d[1] ** 2), max(self.Py, dy * dy)      # lidar noi mai nhu vay thi IMU moi la ben sai
            self.P[2] = max(self.P[2], 0.02 ** 2)
        else:
            self.odd = None
        self.run = 0
        P, c, V = self.P
        R = np.array([C[0][0], C[1][1], C[2][2]]) * 4 + 1e-6
        K1, K2 = P / (P + R), c / (P + R)
        ky = self.Py / (self.Py + C[3][3] * 4 + 4e-7)
        dp, dv = K1 * d, K2 * d
        k1, k2 = K1[:2].min(), K2[:2].min()
        self.P = np.array([P * (1 - k1), c * (1 - k1), max(V - k2 * c, 1e-8)])
        self.Py *= 1 - ky
        self.h = deque(((t, p + dp + dv * (t - ts), v + dv, y + ky * dy, Rr) if t >= ts - 1e-6 else (t, p, v, y, Rr) for t, p, v, y, Rr in self.h), maxlen=60)
        self.p = self.p + dp + dv * (self.t - ts)
        self.v = self.v + dv
        self.yaw += ky * dy
        return d, dy
