#!/usr/bin/env python3
"""LiDAR-inertial SLAM: builds a 3D map of the field and tracks the robot in it WITHOUT the field drawing or any stored map.
Known in advance: only the start pose (it fixes the origin of the map) and that the robot stands still before the start signal.

1. Prediction   the IMU is integrated at 100 Hz (locate.Ins; bias measured while standing still)
2. Tracking     every scan (12.5 Hz) is matched to the map built so far: point-to-plane ICP over x, y, z, yaw (roll and pitch come from the IMU)
3. Mapping      a new keyframe is added to the map after 0.3 m, 20 degrees or 3 s
4. Occupancy    ray casting through a 5 cm voxel grid: cells that rays pass through later become free, so moved blocks and robots disappear

Usage: slam.py RAW_DIR OUT_DIR [TR|BR]     (RAW_DIR from record_sensors.py; truth.npz is only read at the end, to measure the error)"""
import json
import math
import os
import sys
import time
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../src/robocon2027_robots'))
from robocon2027_robots.locate import Ins, Rz, LIDAR
from robocon2027_robots.vision import Vision, START

VOX, ORG, DIM = 0.05, np.array([-6.6, -6.6, -0.4]), np.array([264, 264, 56])


class Scans:
    """Range images -> points and surface normals in the body frame (robot itself and carried blocks removed)."""
    def __init__(self, robot):
        self.V = Vision(f'robot_{robot}_red')
        self.V.rays(40, 640)

    def points(self, rng, js):
        V = self.V
        V.j = json.loads(js)
        r = rng.astype(np.float32) / 4000.0
        r[:, V.seam] = 0.0                                  # invalid rays at the seams of the simulated lidar
        P = V.dir * r[:, :, None] + LIDAR
        ok = (r > 0.09) & (r < 13.5)
        f = P.reshape(-1, 3)
        ok &= ~V.selfmask(f).reshape(ok.shape)
        ok &= ~((P[:, :, 0] > -0.4) & (P[:, :, 0] < 1.15) & (np.abs(P[:, :, 1]) < 0.42) & (P[:, :, 2] > 0.10))          # zone of the arm and of the block it carries
        return P, r, ok

    @staticmethod
    def normals(P, r, ok):
        """Normal at each pixel from its neighbours in the range image (3 columns left / right, 1 layer up / down); only on smooth surfaces."""
        N, good, K = np.zeros_like(P), np.zeros_like(ok), 3
        A, B, o_ = np.roll(P, -K, 1), np.roll(P, K, 1), np.roll(ok, -K, 1) & np.roll(ok, K, 1)      # the scan is a full circle
        a, b = (A - B)[1:-1], P[2:] - P[:-2]
        n = np.cross(a, b)
        l = np.linalg.norm(n, axis=2)
        c = P[1:-1]
        n = n / np.maximum(l, 1e-9)[:, :, None]
        flat = np.ones(l.shape, bool)
        for q in (A[1:-1], B[1:-1], P[2:], P[:-2]):
            flat &= np.abs(((q - c) * n).sum(2)) < 0.02
        o = ok[1:-1] & o_[1:-1] & ok[2:] & ok[:-2]
        N[1:-1], good[1:-1] = n, o & flat & (l > 1e-7) & (np.linalg.norm(b, axis=2) < 0.8)
        return N, good


def thin(P, N, size, rs):
    """One random point per voxel."""
    i = rs.permutation(len(P))
    k = np.floor(P[i] / size).astype(np.int64)
    _, u = np.unique(k[:, 0] * 4000003 + k[:, 1] * 2003 + k[:, 2], return_index=True)
    return P[i[u]], N[i[u]]


class Map:
    def __init__(self):
        self.P, self.N, self.T, self.tree = np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0), None

    def add(self, P, N, t):
        if self.tree is not None:                           # add only what is new: the first observation of a surface stays the reference, so the map does not creep
            d, _ = self.tree.query(P, distance_upper_bound=0.05, workers=4)
            P, N = P[~np.isfinite(d)], N[~np.isfinite(d)]
        self.P, self.N, self.T = np.vstack([self.P, P]), np.vstack([self.N, N]), np.append(self.T, np.full(len(P), t))
        self.tree = cKDTree(self.P)

    def fit(self, B, NB, x):
        """Point-to-plane ICP. B, NB: levelled points / normals (tilt removed). x: predicted (x, y, z, yaw). Returns (x, covariance, inliers)."""
        x = np.array(x, float)
        for it, gate in enumerate((0.15, 0.08, 0.05, 0.05)):
            R = Rz(x[3])
            W, NW = B @ R.T + x[:3], NB @ R.T
            d, i = self.tree.query(W, distance_upper_bound=max(gate * 1.5, 0.10), workers=4)
            m = np.isfinite(d)
            W, NW, n, q = W[m], NW[m], self.N[i[m]], self.P[i[m]]
            e = ((W - q) * n).sum(1)
            k = (np.abs(e) < gate) & (np.abs((NW * n).sum(1)) > 0.9)
            if k.sum() < 150:
                return None
            W, n, e = W[k], n[k], e[k]
            L = W - x[:3]
            J = np.column_stack([n, n[:, 1] * L[:, 0] - n[:, 0] * L[:, 1]])
            s = max(1.5 * np.median(np.abs(e)), 0.003)
            w = 1.0 / (1.0 + (e / (2 * s)) ** 2)            # robust weights: moved blocks and other robots
            H = (J * w[:, None]).T @ J
            dx = np.linalg.solve(H + 1e-6 * np.eye(4), -(J * w[:, None]).T @ e)
            x += dx
            if it >= 2 and np.abs(dx).max() < 2e-4:
                break
        return x, np.linalg.inv(H + 1e-6 * np.eye(4)) * 0.006 ** 2 * 4, int(k.sum())


class Grid:
    """Log-odds occupancy voxels."""
    def __init__(self):
        self.L = np.zeros(DIM, np.float32)

    def idx(self, P):
        q = np.floor((P - ORG) / VOX).astype(np.int32)
        return q[((q >= 0) & (q < DIM)).all(1)]

    def add(self, O, W):
        """O: lidar position, W: end points."""
        D = W - O
        l = np.linalg.norm(D, axis=1)
        free = np.zeros(DIM, bool)
        for s in np.arange(0.2, l.max(), VOX * 0.9):        # all rays advance together
            k = l > s + 0.12
            q = self.idx(O + D[k] * (s / l[k])[:, None])
            free[q[:, 0], q[:, 1], q[:, 2]] = True
        hit = np.zeros(DIM, bool)
        q = self.idx(W)
        hit[q[:, 0], q[:, 1], q[:, 2]] = True
        self.L[free & ~hit] -= 0.4
        self.L[hit] += 0.85
        np.clip(self.L, -2.5, 3.5, out=self.L)


def run(raw, robot, progress=False):
    z = np.load(f'{raw}/{robot}.npz')
    I, T, rng, js, t0 = z['imu'], z['t'], z['rng'], z['js'], float(z['t0'])
    S, M, G, rs = Scans(robot), Map(), Grid(), np.random.default_rng(0)
    ins, dead = Ins(*START[f'robot_{robot}_red']), Ins(*START[f'robot_{robot}_red'])        # dead: IMU alone, for comparison
    traj, keys, last, i, tim, fail = [], [], None, 0, [], 0
    still = np.nonzero(T < t0 - 0.1)[0]
    if len(still) > 5:                                      # first map: median of the scans taken while standing still (less noise)
        q = rng[still].astype(np.float32); q[q == 0] = np.nan
        with np.errstate(all='ignore'):
            q = np.nan_to_num(np.nanmedian(q, 0)).astype(np.uint16)
        rng[still] = q
    for n, t in enumerate(T):
        while i < len(I) and I[i, 0] <= t + 1e-6:
            q = I[i]
            for k in (ins, dead):
                k.imu(q[0], q[1:5], q[5:8], q[8:11], rest=q[0] < t0 - 0.05)
            i += 1
        c0 = time.perf_counter()
        s = ins.at(t)
        if s is None or abs(s[0] - t) > 0.021:
            continue
        Rrp = s[4]
        P, r, ok = S.points(rng[n], js[n])
        N, good = S.normals(P, r, ok)
        B, NB = P[good] @ Rrp.T, N[good] @ Rrp.T
        if M.tree is not None:
            b, nb = thin(B, NB, 0.12, rs)
            if len(b) > 3000:
                j = rs.choice(len(b), 3000, replace=False)
                b, nb = b[j], nb[j]
            f = M.fit(b, nb, (*s[1], s[3]))
            if f is None or t < t0:
                fail += f is None and t >= t0
            else:
                ins.fix(t, f[0], f[1])
                s = ins.at(t)
        x = np.array([*s[1], s[3]])
        new = last is None or t > t0 and (np.linalg.norm(x[:3] - last[1][:3]) > 0.3 or abs((x[3] - last[1][3] + math.pi) % (2 * math.pi) - math.pi) > math.radians(20) or t - last[0] > 3.0)
        if new and (M.tree is None or f is not None):
            R = Rz(x[3])
            p, nn = thin(B, NB, 0.05, rs)
            M.add(p @ R.T + x[:3], nn @ R.T, t - t0)
            last = (t, x)
            keys.append(n)
        tim.append(time.perf_counter() - c0)
        if n % 4 == 0:                                      # occupancy: about 3 scans per second, every second ray
            A = R0 = Rz(x[3]) @ Rrp
            u = ok.copy(); u[:, n // 4 % 2::2] = False
            G.add(A @ LIDAR + x[:3], P[u] @ R0.T + x[:3])
        e = dead.at(t)
        traj.append((t - t0, *x, *e[1], e[3]))
        if progress and n % 500 == 0:
            print(robot, n, len(T), 'map', len(M.P), flush=True)
    return np.array(traj), M, G, dict(keyframes=len(keys), scans=len(T), no_match=int(fail), ms=round(float(np.median(tim) * 1000), 1), ms95=round(float(np.percentile(tim, 95) * 1000), 1)), t0


def errors(traj, truth, t0):
    """Compare with the true pose from Gazebo. The truth arrives with a small unknown delay, so one constant time shift is estimated first."""
    tt, best = truth[:, 0] - t0, None
    yaw = np.unwrap(np.arctan2(2 * (truth[:, 7] * truth[:, 6] + truth[:, 4] * truth[:, 5]), 1 - 2 * (truth[:, 5] ** 2 + truth[:, 6] ** 2)))
    k = (traj[:, 0] > 0) & (traj[:, 0] < tt[-1] - 0.2)
    q = traj[k]
    for s in np.arange(-0.06, 0.061, 0.004):
        g = np.column_stack([np.interp(q[:, 0] + s, tt, truth[:, c]) for c in (1, 2, 3)])
        e = np.linalg.norm(q[:, 1:3] - g[:, :2], axis=1)
        if best is None or np.median(e) < best[0]:
            best = (np.median(e), s, g, np.interp(q[:, 0] + s, tt, yaw))
    _, s, g, y = best
    v = np.linalg.norm(np.gradient(g[:, :2], q[:, 0], axis=0), axis=1)
    e, d = np.linalg.norm(q[:, 1:3] - g[:, :2], axis=1), np.linalg.norm(q[:, 5:7] - g[:, :2], axis=1)
    dy = np.abs((q[:, 4] - y + np.pi) % (2 * np.pi) - np.pi)
    slow = v < 0.05
    mm = lambda a: round(float(a) * 1000, 1)
    return dict(shift_ms=mm(s), rmse_mm=mm(np.sqrt((e ** 2).mean())), median_mm=mm(np.median(e)), max_mm=mm(e.max()), still_mean_mm=mm(e[slow].mean()), still_max_mm=mm(e[slow].max()), still_n=int(slow.sum()), z_median_mm=mm(np.median(np.abs(q[:, 3] - g[:, 2]))),
                yaw_median_deg=round(float(math.degrees(np.median(dy))), 3), end_mm=mm(e[-10:].mean()), imu_only_end_m=round(float(d[-10:].mean()), 2), path_m=round(float(np.linalg.norm(np.diff(g[:, :2], axis=0), axis=1).sum()), 1)), np.column_stack([q[:, 0], g, e, d])


if __name__ == '__main__':
    raw, out = sys.argv[1:3]
    os.makedirs(out, exist_ok=True)
    for robot in sys.argv[3:] or ('TR', 'BR'):
        c = time.time()
        traj, M, G, info, t0 = run(raw, robot)
        info['seconds'] = round(time.time() - c, 1)
        e, cmp_ = errors(traj, np.load(f'{raw}/truth.npz')[robot], t0)
        np.savez_compressed(f'{out}/{robot}_slam.npz', traj=traj, P=M.P, N=M.N, T=M.T, L=G.L, cmp=cmp_, org=ORG, vox=VOX)
        json.dump({**info, **e}, open(f'{out}/{robot}_slam.json', 'w'), indent=1)
        print(robot, json.dumps({**info, **e}), flush=True)
