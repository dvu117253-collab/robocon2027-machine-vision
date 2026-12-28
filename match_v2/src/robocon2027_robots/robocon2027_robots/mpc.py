"""mpc.py : MPC toan than cho luc kep / tha khoi: than xe va truc bu cua tay (tay truot, hoac hai ngon dich ngang) duoc tinh CHUNG trong mot bai toan,
de xe quay dau lien tuc (khong dung lai) trong khi tay dung yen so voi san. Chi can numpy: QP giai bang ADMM (kieu OSQP), ma tran tinh san.

Theo huong vao u: b = vi tri than so voi diem quay dau (am khi con dang toi), e = tay vuon them bao nhieu so voi luc xe o diem quay dau.
Tay dung yen tai khoi  <=>  b + e = 0 va vb + ve = 0, bat buoc trong 'cua so' tu buoc k0, dai m buoc."""
import math
import numpy as np

TS = 0.04                    # buoc du doan; moi 4 nhip dieu khien (100 Hz) giai lai mot lan


class TurnMPC:
    def __init__(self, N=20, ab=4.0, ax=9.0, vx=1.6, win=5):
        self.N, self.ab, self.ax, self.vx, self.win = N, ab, ax, vx, win
        L = np.tril(np.ones((N, N)))
        self.V = TS * L                                              # van toc = v0 + V a
        self.P = TS * TS * (np.maximum(np.arange(N)[:, None] - np.arange(N)[None, :] + 0.5, 0.0) * L)      # vi tri = p0 + v0 t + P a
        self.tk = TS * np.arange(1, N + 1)
        self.WV, self.WE, self.WR = 1.0, 0.6, np.r_[np.full(N, 2e-4), np.full(N, 1e-4)]
        VV, PP = self.V.T @ self.V, self.P.T @ self.P
        self.H = np.zeros((2 * N, 2 * N))
        self.H[:N, :N], self.H[N:, N:] = self.WV * VV, self.WE * PP
        self.H += np.diag(self.WR)
        self.cache, self.warm = {}, None

    def _mat(self, k0, m):
        """Ma tran rang buoc va nghich dao KKT cho mot vi tri cua so (tinh mot lan roi nho lai)."""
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
        """Thoi gian ngan nhat de than xe toi diem quay dau (b = 0) voi van toc 0."""
        d, a = max(-b, 0.0), self.ab
        if v < 0:
            return -v / a + self.t_turn(b - v * v / (2 * a), 0.0)
        if d <= v * v / (2 * a):                                     # phai phanh ngay tu bay gio
            return v / a
        vp = min(math.sqrt(a * d + v * v / 2), max(self.vmax, v))
        s = (2 * vp * vp - v * v) / (2 * a)
        return (2 * vp - v) / a + max(d - s, 0.0) / vp

    def solve(self, b, vb, e, ve, k0, m, vmax, vout, elim, over=0.01, it=60):
        """Tra ve (gia toc than [N], gia toc tay [N], sai lech lon nhat cua cua so (m))."""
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
