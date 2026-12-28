"""Self-localisation: IMU integration (100 Hz) + 3D lidar scan matching against the field map (12.5 Hz). Everything in the true field frame (red team x<0)."""
import math
import os
from collections import deque
import numpy as np

G = 9.8
LIDAR = np.array([-0.12, -0.30, 0.66])          # lidar position on the body (same as in the urdf)


def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def tilt(x, y, z, w):
    """Quaternion -> tilt part (roll, pitch), heading dropped."""
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return Rz(-np.arctan2(R[1, 0], R[0, 0])) @ R


class Map:
    def __init__(self):
        m = np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'maps', 'field_map.npz'))
        self.idx, self.pl, self.org, self.res = m['idx'], m['planes'].astype(np.float64), m['org'], float(m['res'])
        self.sh = np.array(self.idx.shape)
        # raised strip around L1 (4 cm wide, 5 cm high): its two faces are 4 cm apart so the grid cell only says 'near an edge'. The inner face is the only x reference visible from the Sky storage
        self.lip = [(k, s_ * 2.956, int(np.argmin(np.abs(self.pl[:, k] + s_) + np.abs(self.pl[:, 3] + 2.956) + 9.0 * (np.arange(len(self.pl)) < 2)))) for k in (0, 1) for s_ in (1.0, -1.0)]

    def label(self, W):
        """Index of the static plane near each point: 0 = near none (block, robot), 1 = near an edge, >1 = a plane."""
        q = np.floor((W - self.org) / self.res).astype(np.int32)
        ok = ((q >= 0) & (q < self.sh)).all(1)
        out = np.ones(len(W), np.uint16)
        q = q[ok]
        out[ok] = self.idx[q[:, 0], q[:, 1], q[:, 2]]
        return out

    def fit(self, B, x):
        """Fits points B (body frame, tilt removed) to the field planes, starting from the IMU prediction x = (x, y, z, yaw). Returns (x, covariance, point count).
        The IMU drifts only 1-2 mm between scans, so the prior is tight and the window narrow: directions with few planes (Sky storage: only 9 points) are not dragged 4 cm by a few points.
        Only if the narrow window matches too few points (just hit something, slipped) is the wide window tried."""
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
            see = self.pl[:, :3] @ (Rz(x[3]) @ LIDAR + x[:3]) - self.pl[:, 3] > 0.0      # a face turned away from the lidar cannot be seen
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
        return x, 6.4e-5 * np.linalg.inv(A + np.diag([0.16, 0.16, 0.16, 0.44])), len(r), int(m.sum())      # covariance from the lidar only (the prior is already in Ins)


class Ins:
    """State p, v, yaw. Standing still before the match: measure the IMU bias. Then integrate, with the lidar pulling it back in place."""
    def __init__(self, x, y, z, yaw):
        self.p, self.v, self.yaw = np.array([x, y, z], float), np.zeros(3), float(yaw)
        self.ba, self.bg = np.zeros(3), 0.0
        self.t = None
        self.h = deque(maxlen=60)                       # (t, p, v, yaw, Rrp)
        self.P = np.array([1e-4, 0.0, 1e-4])            # covariance (position, cross, velocity) shared by all axes
        self.Py = 1e-4
        self.n, self.sa, self.sg = 0, np.zeros(3), 0.0
        self.lost, self.gap, self.run = 0, 0.0, 0       # number of IMU dropouts, longest gap (s), number of consecutive rejections
        self.odd, self.rej = None, 0                     # last suspicious fit, number of rejections
        self.R = np.eye(3)
        self.wz = 0.0

    def imu(self, t, q, w, a, rest=False):
        """q, w, a: quaternion (used only for tilt), angular rate, acceleration in the body frame. rest: the robot is certainly standing still."""
        if self.t is not None and t <= self.t:
            return False
        dt = 0.0 if self.t is None else min(t - self.t, 0.5)
        gap = max(dt - 0.0125, 0.0)                     # IMU packets lost (busy computer): still integrate the full time, but trust it less
        self.lost += gap > 0
        self.gap = max(self.gap, gap)
        self.t = t
        Rrp = tilt(*q)
        a, wz = np.asarray(a, float), (Rrp @ np.asarray(w, float))[2]
        if rest:                                        # bias = average while standing still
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
        """Recorded state nearest to time ts."""
        return min(self.h, key=lambda q: abs(q[0] - ts)) if self.h else None

    def fix(self, ts, x, C):
        """The lidar says that at time ts the robot was at x = (x, y, z, yaw) with covariance C: correct both the present and the history."""
        q = self.at(ts)
        if q is None or abs(q[0] - ts) > 0.021:
            return None
        d = np.asarray(x[:3]) - q[1]
        dy = (x[3] - q[3] + np.pi) % (2 * np.pi) - np.pi
        # the IMU drifts less than 1-2 mm between scans: a much larger lidar correction is a wrong fit (few points, foreign object). Believe it only if two in a row agree
        if self.n and max(abs(d[0]), abs(d[1])) > 0.012 + 4 * math.sqrt(self.P[0]) or abs(dy) > 0.012 + 4 * math.sqrt(self.Py):
            o, self.odd = self.odd, np.array([d[0], d[1], dy])
            if (o is None or np.abs(o - self.odd).max() > 0.006) and self.run < 3:
                self.rej += 1
                self.run += 1
                return None
            self.P[0], self.Py = max(self.P[0], d[0] ** 2, d[1] ** 2), max(self.Py, dy * dy)      # if the lidar keeps saying so, it is the IMU that is wrong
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
