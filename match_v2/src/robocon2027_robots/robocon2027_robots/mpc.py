"""mpc.py : whole-body MPC for gripping / releasing: the robot body and the compensating arm axis (the slide, or both fingers shifting sideways) are computed TOGETHER in one problem,
so the robot reverses continuously (without stopping) while the hand stays still relative to the floor. Needs only numpy: the QP is solved with ADMM (OSQP style), with precomputed matrices.

Along the approach direction u: b = body position relative to the reversal point (negative while approaching), e = extra arm extension relative to the reversal point.
Hand still at the block  <=>  b + e = 0 and vb + ve = 0, enforced within the 'window' that starts at step k0 and lasts m steps."""
import math
import numpy as np

TS = 0.04                    # prediction steps; solved again every 4 control ticks (100 Hz)


class TurnMPC:
    def __init__(self, N=20, ab=4.0, ax=9.0, vx=1.6, win=5):
        self.N, self.ab, self.ax, self.vx, self.win = N, ab, ax, vx, win
        L = np.tril(np.ones((N, N)))
        self.V = TS * L                                              # van toc = v0 + V a
        self.P = TS * TS * (np.maximum(np.arange(N)[:, None] - np.arange(N)[None, :] + 0.5, 0.0) * L)      # position = p0 + v0 t + P a
        self.tk = TS * np.arange(1, N + 1)
        self.WV, self.WE, self.WR = 1.0, 0.6, np.r_[np.full(N, 2e-4), np.full(N, 1e-4)]
        VV, PP = self.V.T @ self.V, self.P.T @ self.P
        self.H = np.zeros((2 * N, 2 * N))
        self.H[:N, :N], self.H[N:, N:] = self.WV * VV, self.WE * PP
        self.H += np.diag(self.WR)
        self.cache, self.warm = {}, None

    def _mat(self, k0, m):
        """Constraint matrix and KKT inverse for one window position (computed once, then cached)."""
        key = (k0, m)
        if key not in self.cache:
            N, O, E = self.N, np.zeros((self.N, self.N)), np.eye(self.N)
            w = slice(k0, k0 + m)
            A = np.vstack([np.hstack(r) for r in ([E, O], [O, E], [self.V, O], [O, self.V], [self.P, O], [O, self.P], [self.P[w], self.P[w]], [self.V[w], self.V[w]])])
            rho = np.concatenate([np.full(2 * N, 0.02), np.full(2 * N, 0.5), np.full(2 * N, 20.0), np.full(m, 300.0), np.full(m, 10.0)])
            K = np.linalg.inv(self.H + (A.T * rho) @ A)
            self.cache[key] = (A, K, K @ (A.T * rho), rho)
        return self.cache[key]

    def prepare(self):
        for k0 in range(self.N - self.win + 1):
            self._mat(k0, self.win)
        for m in range(2, self.win):
            self._mat(0, m)
        return self

    def t_turn(self, b, v):
        """Shortest time for the body to reach the reversal point (b = 0) with zero speed."""
        d, a = max(-b, 0.0), self.ab
        if v < 0:
            return -v / a + self.t_turn(b - v * v / (2 * a), 0.0)
        if d <= v * v / (2 * a):                                     # must brake from now on
            return v / a
        vp = min(math.sqrt(a * d + v * v / 2), max(self.vmax, v))
        s = (2 * vp * vp - v * v) / (2 * a)
        return (2 * vp - v) / a + max(d - s, 0.0) / vp

    def solve(self, b, vb, e, ve, k0, m, vmax, vout, elim, over=0.01, it=60):
        """Returns (body acceleration [N], arm acceleration [N], largest error within the window (m))."""
        N, t = self.N, self.tk
        k0 = min(k0, N - m)
        A, K, KA, rho = self._mat(k0, m)
        one, w = np.ones(N), slice(k0, k0 + m)
        pb, pe = b + vb * t, e + ve * t
        lo = np.concatenate([-self.ab * one, -self.ax * one, (-vout - vb) * one, (-self.vx - ve) * one, -9.0 * one, elim[0] - pe, -0.002 - (pb + pe)[w], np.full(m, -0.03 - vb - ve)])
        hi = np.concatenate([self.ab * one, self.ax * one, (vmax - vb) * one, (self.vx - ve) * one, over - pb, elim[1] - pe, 0.002 - (pb + pe)[w], np.full(m, 0.03 - vb - ve)])
        hi = np.maximum(hi, lo)
        ref = np.where(np.arange(N) < k0 + m // 2, vmax, -vout) - vb
        g = np.concatenate([-self.WV * (self.V.T @ ref), self.WE * (self.P.T @ pe)])
        n = len(lo)
        if self.warm is None or len(self.warm[0]) != n:
            z, y = np.clip(np.zeros(n), lo, hi), np.zeros(n)
        else:
            z, y = np.clip(self.warm[0], lo, hi), self.warm[1]
        Kg = K @ g
        for _ in range(it):
            u = KA @ (z - y) - Kg
            q = 1.6 * (A @ u) - 0.6 * z
            zn = np.clip(q + y, lo, hi)
            y = y + q - zn
            z = zn
        self.warm = (z, y)
        ab, ax = np.clip(u[:N], -self.ab, self.ab), np.clip(u[N:], -self.ax, self.ax)
        err = float(np.abs((pb + pe + self.P @ (ab + ax))[w]).max())
        return ab, ax, err

    vmax = 3.0
