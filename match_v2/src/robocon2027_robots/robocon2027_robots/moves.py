"""Ky nang gap / dat dung chung cho TR va BR (toa do trong he do)."""
import os
import math
import time
from .core import RobotCore, DISC_X0, DISC_Z0, clamp
from .field import terrain, wrap, EB, SB
from .mpc import TurnMPC, TS as MTS

MPC = os.environ.get('MPC', '1') == '1'          # than xe + tay tinh chung khi kep cot Earth / tha len Transfer (mpc.py); MPC=0: cach cu

SKYN = os.environ.get('SKYN', '1') == '1'        # rut ngan chuyen Sky: lat khoi A sat dat, bot cho khi kep / chong / dat; SKYN=0: cach cu

XE, XS = 0.515, 0.44          # khoang cach tam xe -> tam khoi khi mang (Earth / Sky)
XR = 0.77                     # tam voi xa: BR dung ngoai go L1 van gap duoc khoi trong Transfer
ZE = 0.17                     # cao dia xoay khi kep cot Earth (so voi san)
OPEN_E, OPEN_S = 0.245, 0.135
FORK_X, FORK_Z, FORK_H = 0.1875, 0.15, 0.0785      # nia do bong: tam bong truoc dia 0.1875, num cao hon dia 0.15, nua be rong khi do
FORK_UP = FORK_Z + 0.031        # tam bong nam cao hon dia bao nhieu khi da nam trong nia
OPEN_N = 0.194                 # mo hep khi cot ben canh chi cach 60 mm (hang sau cua kho Earth)

class Aim:
    """Tam khoi sap kep: doc lai tu mat nhin trong luc tien vao, khoa khi tay bat dau vuon."""
    def __init__(self, r, bx, by, near=0.15, dx=0.0):
        self.r, self.x0, self.y0, self.x, self.y, self.lock, self.near, self.dx = r, bx, by, bx + dx, by, False, near, dx      # dx: co y ngam lech

    def __call__(self):
        if not self.lock:
            q = self.r.see.at(self.x0, self.y0, r=self.near, still=0.0)
            if q:
                self.x, self.y = q[0] + self.dx, q[1]
        return self.x - self.x0, self.y - self.y0


class Turn:
    """Noi TurnMPC vao go(): xe quay dau lien tuc o cuoi duong trong khi tay dung yen so voi san.
    axis 'slide': tay truot bu (xe toi doc theo tay); 'sh': hai ngon dich ngang bu (xe toi ngang tay).
    x0: tay vuon bao nhieu luc xe o diem quay dau; hand(): lech cua tay so voi khoi theo huong vao (m)."""
    def __init__(self, r, axis, win, side=1.0, x0=0.0, a=4.0, vout=1.5, elim=(0.0, 0.18), over=0.008, tail=45, short=0.0):
        self.r, self.axis, self.win, self.side, self.x0, self.a, self.vout, self.elim, self.over, self.tail, self.short = r, axis, win, side, x0, a, vout, elim, over, tail, short      # short: quay dau som hon bao nhieu, tay bu
        key = (axis, round(win / MTS))
        if key not in r.mpcs:
            r.mpcs[key] = TurnMPC(ax=9.0 if axis == 'slide' else 14.0, vx=1.6 if axis == 'slide' else 0.55, win=max(2, round(win / MTS) + 1)).prepare()
        self.q = r.mpcs[key]
        self.q.warm = None
        self.on = self.end = self.ok = self.done = self.still = False
        self.left, self.n, self.t0, self.v0 = 9.0, 0, None, 0.0
        self.log = [0.0, 0.0, 0.0, 0.0, 0]             # lech tay lon nhat trong cua so, than vuot xa nhat, sai so QP, ms, so lan giai

    def lim(self):
        r = self.r
        return min(self.a, 0.95 * 9.81 * 0.27 / (0.24 + max(r.legs) + 0.12 * r.L.p) * 0.7)      # cung gioi han voi _base: than cang cao phanh cang nhe

    def take(self, rem, sp):
        if not self.on and rem < sp * sp / (2 * self.lim()) + 0.14 * sp + 0.04:
            self.on, self.v0 = True, max(sp, 0.5)
        return self.on

    def finish(self):
        self.done = self.ok = True

    def step(self, rem, v):
        r, q = self.r, self.q
        if self.done:
            if self.axis == 'sh':
                r.shv = self.side * self.ve
            return None
        dt = r.dt or 0.01
        b = -rem + v * 0.02                            # tre tu lenh den chuyen dong
        if self.axis == 'slide':
            e, ve = r.S.p + 0.10 - self.x0, r.S.v
        else:
            e, ve = self.side * r.shc, getattr(self, 've', 0.0)
        if self.n % 4 == 0:
            q.ab, q.vmax = self.lim(), self.v0
            self.left = 0.0 if self.t0 is not None else max(q.t_turn(b + self.short, v) - self.win / 2, 0.0)
            k0 = max(0, int(round(self.left / MTS)) - 1)
            m = q.win if self.t0 is None else max(2, min(q.win, int(round((self.win - r.t + self.t0) / MTS)) + 1))
            c = time.perf_counter()
            self.A, self.X, err = q.solve(b, v, e, ve, k0, m, self.v0, self.vout, (min(self.elim[0], e), self.elim[1]), self.over)
            self.log[3], self.log[4], self.log[2] = max(self.log[3], 1e3 * (time.perf_counter() - c)), self.log[4] + 1, err
        else:
            self.left = max(self.left - dt, 0.0) if self.t0 is None else 0.0
        k = min(self.n % 4 * dt / MTS, 0.99)
        a, x = (1 - k) * self.A[0] + k * self.A[1], (1 - k) * self.X[0] + k * self.X[1]
        self.n += 1
        v = v + a * dt
        near = self.t0 is not None or self.left < 0.03 and abs(b) < self.elim[1] + 0.01
        if self.axis == 'sh' or near:                  # giu tay dung yen tai khoi: bu dung phan than xe dang lech
            t = min(max(-b, self.elim[0] - (0.0 if self.axis == 'sh' else 0.02)), self.elim[1])
            vm = 0.55 if self.axis == 'sh' else 1.6
            d = min(max(t - e, -vm * dt), vm * dt)
            if self.axis == 'slide':                   # khong giat: tay chi doi toc do toi da 12 m/s2
                d = min(max(d, (ve - 12.0 * dt) * dt), (ve + 12.0 * dt) * dt)
            ve, e = d / dt, e + d
        else:
            ve = min(max(ve + x * dt, -1.6), 1.6)
            e += ve * dt
        self.ve = ve
        if self.axis == 'slide':
            r.S.p = min(max(e + self.x0 - 0.10, 0.0), 0.76)
            r.S.v = ve; r.S.goal = r.S.p; r.Shold = True
        else:
            r.shc = r.sh = self.side * e; r.shold = True
        h, u = abs(b + e), abs(v + ve)
        if self.t0 is None and near and h < 0.008 and u < 0.12:
            self.t0, self.still = r.t, True
        if self.t0 is not None:
            self.log[0], self.log[1] = max(self.log[0], h), max(self.log[1], b)
        return v

    def say(self, what):
        r = self.r
        if os.environ.get('WATCH') and self.t0 is not None:
            print('[%6.2f] %s MPC %s: cua so %.2f s, tay lech %.0f mm, than vuot %+.0f mm, ra voi %+.2f m/s | QP %.1f ms x%d, sai %.0f mm' % (r.t - r.tstart, r.robot[6:], what, r.t - self.t0, 1e3 * self.log[0], 1e3 * self.log[1],
                  r.v[0] * math.cos(r.yaw) + r.v[1] * math.sin(r.yaw) if self.axis == 'slide' else math.hypot(r.v[0], r.v[1]), self.log[3], self.log[4], 1e3 * self.log[2]), flush=True)
        elif os.environ.get('WATCH'):
            print('[%6.2f] %s MPC %s: khong vao duoc cua so' % (r.t - r.tstart, r.robot[6:], what), flush=True)


class Skills(RobotCore):
    mpcs, put_at = {}, None

    def put_turn(self, bx, by, yaw, path=(), carry=0.07, hold=ZE, reach=XE, floor=0.6, sky=False, late=9.0, **kw):
        """Tha cot trong luc xe quay dau: ha cot sat san khi con dang phanh, tay truot giu cot dung yen vua du de cham san va mo ngon."""
        self.put_at = (bx, by)
        turn = Turn(self, 'slide', 0.20, x0=reach, a=3.9, elim=(-0.03, 0.18), over=0.02, vout=1.0) if sky else Turn(self, 'slide', 0.16, x0=reach, a=3.9)
        gap = 0.030 if sky else 0.022
        p1 = self.pose_for(bx, by, yaw, reach)
        level = lambda: clamp(floor - self.z, -0.05, 0.05)             # than chua len het do cao cua Transfer thi tay ha it hon
        def hand():
            yield from self.arm(z=hold + carry, x=reach, tol=0.03, timeout=6.0)
            t = self.t
            while not turn.end and (turn.left > (0.34 if sky else 0.27) or math.hypot(self.x - p1[0], self.y - p1[1]) > late):                   # khoi truot trong tay bao nhieu: lidar do luc dang phanh
                off = self.see.held(self.t - 0.08) if hasattr(self.see, 'held') else None
                if turn.on and off is not None and abs(off) < 0.08:
                    turn.x0 = reach - off
                yield
            self.L.vmax = 2.0
            while not turn.end and not turn.still:
                self.L.goal = clamp(hold + gap + level() - DISC_Z0, 0.0, self.lift_max)
                yield
            if turn.end:                                              # khong vao duoc cua so: lam nhu cu, xe dung yen
                yield from self.regrip_x(reach)
            if sky:                                                   # khoi nam lech trong tay +-13 mm: ha toi luc cham
                yield from self.touch_down(hold, over=0.012, rock=False)
                yield from self.release(0.05)
                self.t_put = self.t
                turn.say('tha cap Sky')
                turn.finish()
                return
            yield from self.arm(z=hold + 0.004, tol=0.005)
            lean = abs(self.see.lean()) if hasattr(self.see, 'lean') else 0.0
            yield from (self.release(0.028, dwell=0.20) if lean > 0.045 else self.release(0.018))
            self.t_put = self.t
            turn.say('tha cot')
            turn.finish()
        yield from self.par(self.go([*path, p1], tol=0.010, ytol=0.015, rein=turn, **kw), hand())

    def pose_for(self, bx, by, yaw, d, sh=0.0):
        """Tu the xe de tam tay (vuon d, dich ngang sh sang trai) nam dung tai (bx, by)."""
        return (bx - d * math.cos(yaw) + sh * math.sin(yaw), by - d * math.sin(yaw) - sh * math.cos(yaw), yaw)

    def shift_near(self, p, sh, dist=0.9):
        """Chi dich ngang hai ngon khi da toi gan dich (o cua Transfer khong du cho)."""
        yield from self.until(lambda: math.hypot(self.x - p[0], self.y - p[1]) < dist, 12.0)
        self.sh = sh

    def aligned(self, p, yaw, lat=0.015, dyaw=0.04, dist=1e9):
        """Xe da thang hang voi duong vao (p, yaw) va con cach p khong qua dist."""
        dx, dy = self.x - p[0], self.y - p[1]
        return (abs(-dx * math.sin(yaw) + dy * math.cos(yaw)) < lat and abs(wrap(self.yaw - yaw)) < dyaw
                and abs(dx * math.cos(yaw) + dy * math.sin(yaw)) < dist)

    def pick_col(self, bx, by, yaw, back=0.40, vin=1.5, lift=0.05, via=(), hold=ZE, **kw):
        """Gap cot 2 khoi Earth bang cach lao xe vao: thu tay khi xoay, thang hang moi duoi tay, kep, nhac."""
        p0, p1 = self.pose_for(bx, by, yaw, XE + back), self.pose_for(bx, by, yaw, XE)
        def hand():
            yield from self.arm(z=0.24, x=0.10, half=OPEN_E, wait=False)
            yield from self.until(lambda: self.aligned(p0, yaw, dist=0.12) or self.aligned(p1, yaw, dist=0.4), 9.0)
            yield from self.arm(z=hold, x=XE)
        yield from self.par(self.go([*via, p0, (*p1, vin)], tol=0.010, ytol=0.012, cut=0.03, gate=(0.24, 0.010), **kw), hand())
        yield from self.grip(EB / 2)
        yield from self.arm(z=hold + lift, tol=0.02)

    def slide_in(self, bx, by, yaw, z, half, lat0=0.010, bias=0.0, yaw0=0.0, aim=None, sh=0.0):
        """Tay thu san, cho xe thang hang (lech < 8 mm, < 0.8 do) roi vua phanh vua vuon ngon toi dung tam khoi."""
        yield from self.arm(z=max(z, 0.22), x=0.12, half=half, wait=False)
        aim = aim or Aim(self, bx, by)
        ahead = lambda: (aim.x - self.x) * math.cos(yaw) + (aim.y - self.y) * math.sin(yaw) + bias
        lat = lambda: abs(-(aim.x - self.x) * math.sin(yaw) + (aim.y - self.y) * math.cos(yaw) - sh)
        jam = self.jam
        yield from self.until(lambda: self.jam > jam or lat() < lat0 and abs(self.v[1] * math.cos(yaw) - self.v[0] * math.sin(yaw)) < 0.25 and abs(wrap(self.yaw - yaw)) < (yaw0 or max(0.02, lat0)) and ahead() < 1.05, 9.0)
        aim.lock = True                             # tay sap che khoi: thoi do lai
        self.cmp('luc vuon tay', aim.x, aim.y, (half if not isinstance(half, tuple) else half[0]) < 0.17)
        t = self.t
        while self.t - t < 3.0 and self.jam == jam:
            d = min(ahead(), 0.86)
            yield from self.arm(z=z, x=d, wait=False)
            if abs(ahead() - DISC_X0 - self.j('slide_joint')) < 0.008 and math.hypot(self.v[0], self.v[1]) < 0.05 and abs(self.j('lift_joint') + DISC_Z0 - z) < 0.01:
                return
            yield

    def snatch(self, yaw, z, aim, reach, bias=0.0, slack=0.035, hb=EB / 2, half=0.225, upper=True, turn=None):
        """Kep cot Earth luc xe CON DANG PHANH / DOI CHIEU (xe toi theo huong ngang ngon): ngon mo con ho 50 mm moi ben nen luon vao som,
        hai ngon dich ngang bu phan xe chua toi, khep truoc khi tay truot dung han. Chi dung khi xe toi doc theo truc ngon."""
        c, s, jam = math.cos(yaw), math.sin(yaw), self.jam
        ahead = lambda: (aim.x - self.x) * c + (aim.y - self.y) * s + bias
        lat = lambda: -(aim.x - self.x) * s + (aim.y - self.y) * c
        rot, mp = (lambda: abs(wrap(self.yaw - yaw))), turn is not None
        slack = 0.052 if mp else slack              # MPC: hai ngon da dich san 5 cm ve phia khoi
        yield from self.arm(z=max(z, 0.22), x=0.12, half=half, wait=False)      # mo 0.225 (khong phai 0.245): xe vuot qua 2 cm cung khong quet hang cot phia sau
        yield from self.until(lambda: self.jam > jam or abs(lat()) < 0.50 and rot() < 0.10 and ahead() < reach + 0.05, 9.0)      # xe da toi dung tam doc theo tay: con lao toi ma vuon san la dau ngon huc cot
        def go_in():                                # luc dau ngon cham mat khoi (0.06 s nua) thi xe con lech ngang bao nhieu
            self.S.goal, self.S.vmax = clamp(ahead() - hb - 0.105 - DISC_X0 - 0.10 * max(self.v[0] * c + self.v[1] * s, 0.0), 0.0, 0.45), 2.0      # cho san ngay truoc mat khoi
            e, v = abs(lat()), abs(-self.v[0] * s + self.v[1] * c)
            k = 1.0 - 0.06 * v / max(2.0 * e, 1e-3)
            return self.jam > jam or rot() < 0.03 and e * max(k, 0.0) ** 2 < slack
        yield from self.until(go_in, 3.0)
        aim.lock = True                             # tay sap che khoi: thoi do lai
        t = self.t
        while self.t - t < 1.5 and self.jam == jam:
            if not mp or turn.end:
                self.sh = clamp(lat(), -0.05, 0.05)
            yield from self.arm(z=z, x=min(ahead(), 0.86), wait=False)
            if ahead() - DISC_X0 - self.j('slide_joint') < 0.08 and abs(lat() - self.shc) < 0.008 and abs(lat()) < (0.045 if mp else 0.03) and self.j('lift_joint') + DISC_Z0 - z < 0.03:
                break
            yield
        if self.jam > jam:
            return
        self.snap = True                            # tay con dang vuon not: van phanh bang gia toc luc khong tai
        def follow():                               # ngon dang khep: xe con troi not vai mm
            t = self.t
            while self.j('left_finger_joint') > hb + 0.006 and self.t - t < 0.6:
                if not mp or turn.end:
                    self.sh = clamp(lat(), -0.05, 0.05)
                yield
            self.snap = False
        yield from self.par(self.grip(hb, dwell=0.06, upper=upper, trim=-bias), follow())

    def reach_col(self, bx, by, yaw, path=(), reach=XR, lift=0.05, hold=ZE, half=OPEN_E, turn=0.0, lat0=0.010, yaw0=0.0, sh=0.0, fast=False, dodge=0.0, way=0.0, vout=2.0, abrake=4.6, **kw):
        """Gap cot 2 khoi Earth: xe dung ngoai, tay truot thang ra, kep, nhac. sh: xe khong dung thang hang duoc (sat rao) thi dich ngang hai ngon."""
        self.sh = sh
        b = self.bias(turn, 0.55)
        aim, jam = Aim(self, bx, by, dx=dodge), self.jam
        if fast and MPC and way:
            turn = Turn(self, 'sh', 0.26, side=way, a=abrake, vout=vout, elim=(-0.05, 0.05), over=0.0, tail=34, short=0.012)
            def hand():
                yield from self.snatch(yaw, hold, aim, reach, b, turn=turn)
                if self.jam == jam:
                    yield from self.arm(z=hold + lift, tol=lift - 0.012)
                turn.say('kep cot')
                turn.finish()
                turn.ok = self.jam == jam
            yield from self.par(self.go([*path, self.pose_for(bx, by, yaw, reach - b)], tol=0.007, ytol=0.012, shift=aim, rein=turn, **kw), hand())
            if self.jam == jam:
                self.cmp('cot luc kep', aim.x, aim.y, False)
            return
        if fast:
            yield from self.par(self.go([*path, self.pose_for(bx, by, yaw, reach - b)], tol=0.007, ytol=0.012, shift=aim, **kw), self.snatch(yaw, hold, aim, reach, b))
        else:
            yield from self.par(self.go([*path, self.pose_for(bx, by, yaw, reach - b, sh)], tol=0.007, ytol=0.012, shift=aim, **kw), self.slide_in(bx, by, yaw, hold, half, lat0=lat0, bias=b, yaw0=yaw0, aim=aim, sh=sh))
        if self.jam > jam:                          # ngon vuong cot: khong kep bua, de ben goi lui ra ngam lai
            return
        bx, by = aim.x, aim.y
        self.cmp('cot luc kep', bx, by, False)
        if not fast:
            yield from self.grip(EB / 2, trim=-b)
        # ngon phai (gioi han luc) binh thuong dung o 0.161-0.174; dung som hon la bi vuong, kep khong chat: cot se nghieng 13 do khi nhac va do tren Transfer
        for _ in range(2):
            if max(self.j('right_finger_joint'), self.j('right_upper_joint')) < EB / 2 + 0.0012:
                break
            print('[%6.2f] %s ngon phai vuong (%.3f %.3f), kep lai' % (self.t - self.tstart, self.robot[6:], self.j('right_finger_joint'), self.j('right_upper_joint')), flush=True)
            yield from self.release(0.018)
            yield from self.grip(EB / 2, trim=-b)
        yield from self.arm(z=hold + lift, tol=lift - 0.012 if fast else 0.02)      # kep nhanh: vua nhac khoi san 12 mm la xe di duoc
        if fast:
            self.sh = 0.0                           # dua khoi ve giua xe trong luc chay

    def firm(self):
        """Kep cot chac: ca hai khau ngon phai deu ti vao khoi (binh thuong 0.161-0.174). Mot khau lot qua hoac bi vuong: khoi tren se do luc nhac."""
        a, b = self.j('right_finger_joint'), self.j('right_upper_joint', 0.165)
        return max(a, b) < EB / 2 + 0.004 and min(a, b) > EB / 2 - 0.020

    def regrip_x(self, reach):
        """Khoi truot trong tay luc leo doc / phanh (toi 4-5 cm): lidar do mat sau cua khoi, vuon hoac rut tay bu lai de khoi ha dung tam va khong cham mui xe."""
        if not hasattr(self.see, 'held'):
            return
        t = self.t - 0.03
        yield from self.until(lambda: self.see.held(t) is not None, 0.18)
        off = self.see.held(t)
        if os.environ.get('WATCH') and off is not None and abs(off) <= 0.008 or off is None and os.environ.get('WATCH'):
            from .debug import held
            print('[%6.2f] %s khoi trong tay do %s, that %s' % (self.t - self.tstart, self.robot[6:], 'khong thay' if off is None else '%+.0f nghieng %.1f' % (1000 * off, math.degrees(self.see.lean())), held(self)), flush=True)
        if off is not None and 0.008 < abs(off) < 0.08:
            self.cmp_say(off)
            yield from self.arm(x=clamp(reach - off, 0.30, 0.86), tol=0.008, timeout=0.6)

    def cmp_say(self, off):
        if os.environ.get('WATCH'):
            from .debug import held
            print('[%6.2f] %s khoi truot %+.0f mm trong tay, bu lai (that %s) n %d | %s' % (self.t - self.tstart, self.robot[6:], 1000 * off, held(self), self.see.hand[1], 'do nghieng %.1f ' % math.degrees(self.see.lean()) + self.see.hd), flush=True)

    def turned(self, K):
        """Ngay truoc khi lat: doc lai huong mau bang camera (da toi gan, thay ro hon luc o xa)."""
        own = self.see.red(K['x'], K['y'])
        if own and tuple(own) != tuple(K['own']):
            print('[%6.2f] %s camera nhin gan: khoi (%.2f %.2f) mau quay huong %s, luc xa doc %s' % (self.t - self.tstart, self.robot[6:], K['x'], K['y'], own, K['own']), flush=True)
            return {**K, 'own': own}
        return K

    def place_col(self, bx, by, yaw, path=(), back=0.30, carry=0.07, hold=ZE, tol=0.010, reach=XE, sh=0.0, glide=False, **kw):
        p1 = self.pose_for(bx, by, yaw, reach, sh)
        def early():                                                   # con ~0.25 s nua la dung: do khoi truot trong tay, ha san xuong sat san
            yield from self.arm(z=hold + carry, x=reach, tol=0.03, timeout=6.0)
            # cot nghieng / xe con lao toi ma da ha sat san: goc day cot quet san, ty vao go mep L2 va ket ca xe (loat6/02)
            yield from self.until(lambda: math.hypot(self.x - p1[0], self.y - p1[1]) < 0.045 and math.hypot(self.v[0], self.v[1]) < 0.5 and abs(wrap(self.yaw - yaw)) < 0.05, 12.0)
            tilt = min(0.18 * abs(self.see.lean()), 0.03) if hasattr(self.see, 'lean') else 0.0
            off = self.see.held(self.t - 0.10) if hasattr(self.see, 'held') else None
            yield from self.arm(z=hold + 0.014 + tilt, x=clamp(reach - off, 0.30, 0.86) if off is not None and 0.008 < abs(off) < 0.08 else reach, tol=0.008)
        if glide:
            yield from self.par(self.go([*path, p1], tol=tol, ytol=0.015, **kw), early(), self.shift_near(p1, sh))
        else:
            yield from self.place_far(path, p1, tol, hold, carry, reach, sh, **kw)
        lean = abs(self.see.lean()) if hasattr(self.see, 'lean') else 0.0
        yield from self.arm(z=hold + 0.004, tol=0.004)
        if lean > 0.045:                            # cot nghieng trong tay: mo ngon rong, cho cot nga ve dung thang roi moi rut tay, neu khong ngon keo lech cot
            if os.environ.get('WATCH'):
                print('[%6.2f] %s cot nghieng %.1f do trong tay, cho dung vung' % (self.t - self.tstart, self.robot[6:], math.degrees(lean)), flush=True)
            yield from self.release(0.028, dwell=0.20)
        else:
            yield from self.release(0.018)
        self.t_put = self.t                         # tu luc nay lidar nhin lai moi thay cot dung rieng
        if back:
            yield from self.go([self.pose_for(bx, by, yaw, reach + back)], tol=0.05, vend=0.8)

    def place_far(self, path, p1, tol, hold, carry, reach, sh, **kw):
        yield from self.par(self.go([*path, p1], tol=tol, ytol=0.015, **kw), self.arm(z=hold + carry, x=reach, tol=0.03), self.shift_near(p1, sh))
        yield from self.regrip_x(reach)

    def unhand(self, keep=0.11):
        """Rut tay khoi khoi vua dat truoc khi xe di ngang."""
        yield from self.arm(x=0.12, wait=False)
        yield from self.until(lambda: self.j('slide_joint') < keep, 0.6)

    def leave(self, bx, by, yaw, reach, back=0.07):
        """Vua rut tay vua lui xe mot chut: banh truoc khong quet vao thap khi di ngang."""
        yield from self.par(self.unhand(), self.go([self.pose_for(bx, by, yaw, reach + back, self.sh)], tol=0.02, ytol=0.05, vend=0.6))
        self.sh = 0.0

    # ---------- bong Mustika: nia do o dau ngon TR ----------
    def ball_scoop(self, bx, by, yaw, z, zup, **kw):
        """Luon nia vao hai ben bong roi khep cho 4 num tron do duoi tam bong, nhac thang len. z: cao tam bong tren tru."""
        self.fork = -math.pi / 2
        zd = z - 0.034 - FORK_Z                              # cao dia de num nam thap hon tam bong 34 mm
        tx, ty = bx - FORK_X * math.cos(yaw), by - FORK_X * math.sin(yaw)
        yield from self.par(self.go([self.pose_for(bx, by, yaw, 0.70)], tol=0.007, ytol=0.012, **kw), self.slide_in(tx, ty, yaw, zd, 0.13),
                            self.until(lambda: self.fork_out(), 2.0))
        off = self.m * (-(bx - self.x) * math.sin(yaw) + (by - self.y) * math.cos(yaw))      # bong lech ve ben trai xe
        self.loaded = True
        self.gl, self.gr, self.gu = FORK_H + off, FORK_H - off, 0.16
        yield from self.until(lambda: self.j('right_finger_joint') < FORK_H - off + 0.003 and self.j('left_finger_joint') < FORK_H + off + 0.003, 0.8)
        self.soft = (5.0, 3.0, 2.5, 2.0)            # bong chi nam tren 4 num, khong bi kep: than va tay cung giat mot luc la bong lan ra
        yield from self.arm(z=zd + zup, tol=0.02, vz=0.35, timeout=1.5)

    def fork_out(self):
        return self.j('left_fork_joint') < -1.5 and self.j('right_fork_joint') < -1.5

    # ---------- khoi Sky ----------
    def sky_grab(self, bx, by, yaw, reach, top=0.10, via=(), square=True, dmin=-0.17, pull=0.0, **kw):
        """Ha tay tu tren xuong kep 1 khoi Sky (top = cao tam khoi so voi san)."""
        # khoi bi quet xoay vai do tu truoc: xe xoay theo, neu khong ngon chi ngam vao hai canh, luc nhac / lat khoi tuot xoay
        d = self.see.skew(bx, by) if square and hasattr(self.see, 'skew') else 0.0
        self.seen_skew = d
        self.skewed = d if 0.025 < abs(d) < 0.17 and d > dmin else 0.0       # dmin: phia xoay do xe se ty vao khoi ben canh
        if self.skewed:
            print('[%6.2f] %s khoi (%.2f %.2f) xoay lech %.1f do, xoay xe theo' % (self.t - self.tstart, self.robot[6:], bx, by, math.degrees(d)), flush=True)
        yaw += self.skewed
        p = self.pose_for(bx, by, yaw, reach)       # toi gan moi vuon tay: vuon som thi ngon ngoac vao thanh L1 / bac thang luc xe con dang quay
        yield from self.par(self.go([*via, p], tol=0.010, ytol=0.012, **kw),
                            self.seq(self.until(lambda: math.hypot(self.x - p[0], self.y - p[1]) < 1.4, 20.0),
                                     self.arm(z=top + 0.24, x=reach, half=OPEN_S, tol=0.03)))      # cao hon noc khoi ben canh 9 cm: xe lac cung khong quet
        # xe dung lech toi da 1 cm: dua hai ngon ve dung tam khoi, neu khong luc kep se keo khoi co vao khoi ben canh
        q = self.see.near(bx, by, self.z + 0.10, 0.10)
        if q:
            self.cmp('Sky luc ha tay', q[0], q[1], True, self.z + 0.15)
        def center():                               # xe con troi not vai mm va lech huong nua do: ngam lien tuc toi luc kep
            if q:
                self.sh = clamp(-(q[0] - self.x) * math.sin(self.yaw) + (q[1] - self.y) * math.cos(self.yaw), -0.015, 0.015)
        if q:
            c, s = math.cos(yaw), math.sin(yaw)
            reach = clamp((q[0] - self.x) * c + (q[1] - self.y) * s, reach - 0.02, min(reach + 0.02, 0.86))
        yield from self.par(self.arm(z=top, x=reach, tol=0.006), self.until(lambda: center() or abs(self.j('lift_joint') + DISC_Z0 - top) < 0.03, 0.8))
        self.sh += pull                             # keo khoi tach khoi goc khoi ben canh truoc khi nhac: hai goc cham nhau thi nhac len keo theo khoi kia (s7, s5: sky_11 bi quet)
        yield from self.grip(SB / 2, upper=False, dwell=0.05 if SKYN else 0.10)
        return reach

    def sky_flip(self, d, z, at=0.34 if SKYN else 0.365):
        """Nhac khoi len z va lat 90 do: d = +1/-1 la huong (theo mui xe) cua nua mau doi minh -> mau do ngua len.
        at: do cao bat dau lat. SKYN: con ~17 do nua la xong thi cho lam viec tiep (ha tay mat lau hon phan lat con lai)."""
        yield from self.par(self.arm(z=z, tol=0.025 if SKYN else 0.015),       # goc khoi quet vong tron 0.141 m: phai cao hon noc khoi ben canh roi moi lat
                            self.seq(self.until(lambda: self.j('lift_joint') + DISC_Z0 > at, 1.0), self.arm(spin=self.spin - d * math.pi / 2, stol=0.30 if SKYN else 0.06)))

    def low_ok(self, A, side):
        """Lat khoi A sat dat duoc khong: truoc / sau A trong, va khoi cheo (neu co) chi nam o phia doi dien voi phia A duoc xich sang (side > 0: trai)."""
        for K in self.K.values():
            q = self.see.at(K['x'], K['y'], r=0.14, still=0.0)
            if not q or math.hypot(q[0] - A['x'], q[1] - A['y']) < 0.10:
                continue
            a, l = self.off(q[0], q[1])
            a0, l0 = self.off(A['x'], A['y'])
            a, l = abs(a - a0), l - l0
            if a < 0.32 and (abs(l) < 0.17 or abs(l) < 0.24 and l * side >= 0):
                return False
        return True

    def _own(self, q, yaw):
        return round(q['own'][0] * math.cos(yaw) + q['own'][1] * math.sin(yaw))

    def look(self, K):
        """Ngam theo cho khoi dang nam that (co the da bi quet lech vai cm), khong theo ban ve."""
        q = self.see.at(K['x'], K['y'], r=0.14, still=0.0)
        own = self.see.red(K['x'], K['y'])                  # camera: nua mau doi minh quay ve phia nao
        if own and own != tuple(K['own']):
            print('[%6.2f] %s camera thay khoi (%.2f %.2f) mau quay huong %s, khac ban ve %s' % (self.t - self.tstart, self.robot[6:], K['x'], K['y'], own, K['own']), flush=True)
            K = {**K, 'own': own}
        if q and q[2] < 0.25:
            K = {**K, 'x': q[0], 'y': q[1]}
        self.cmp('Sky', K['x'], K['y'], True, 0.15)
        return K

    def rel(self, *a):
        if os.environ.get('WATCH'):
            from .debug import skyrel
            skyrel(self, *a)

    def cmp(self, *a):
        if os.environ.get('WATCH'):
            from .debug import compare
            compare(self, *a)

    def sky_pair(self, A, B, ya=0.0, ra=0.78, yb=None, rb=None, rs=None, via=(), viab=(), vias=(), turn=0.0, nudge=(0.0, 0.0), square=True, pull=0.0, **kw):
        """A, B: dict(x, y, own). Lat A tai cho, lat B roi chong B len A, kep ca hai.
        (ya, ra), (yb, rb): huong xe va tam voi khi gap A, B; rs: tam voi khi chong B len A (xe huong yb).
        nudge: lat xong dat A xich ra (truoc, trai) cho khoi co vao goc cac khoi ben canh."""
        yb = ya if yb is None else yb
        rb = ra if rb is None else rb
        rs = ra if rs is None else rs
        A0 = A
        A, B = self.look(A), self.look(B)
        r = yield from self.sky_grab(A['x'], A['y'], ya, ra, via=via, square=square, **kw)
        # lat sat dat chi ho khoi ben canh ~1 cm: khoi da bi quet lech / xoay thi nhac cao roi moi lat (loat5/03: goc khoi quet trung khoi ke, hong ca chuyen sau)
        moved = math.hypot(A['x'] - A0['x'], A['y'] - A0['y']) > 0.007 or abs(self.seen_skew) > 0.018
        low = SKYN and not self.skewed and not moved and self.low_ok(A, nudge[1])
        self.sh += nudge[1]
        flip = self.sky_flip(self._own(self.turned(A), ya), 0.21, at=0.180) if low else self.sky_flip(self._own(self.turned(A), ya), 0.40)
        if self.skewed:                             # dang nhac khoi thi xoay xe ve thang: dat xuong khoi vuong goc voi san
            yield from self.par(flip, self.seq(self.until(lambda: self.j('lift_joint') + DISC_Z0 > 0.32, 1.0), self.go([self.pose_for(A['x'], A['y'], ya, r)], tol=0.008, ytol=0.012)))
        else:
            yield from flip
        yield from self.arm(z=0.106, x=min(r + nudge[0], 0.86), tol=0.006)
        yield from self.release(0.022)
        yield from self.arm(z=0.30, tol=0.045 if SKYN else 0.02)       # day tam ngon thap hon tam dia 45 mm, noc khoi 0.20: chua du cao ma vuon di la quet khoi vua dat
        self.sh = 0.0
        yield from self.sky_grab(B['x'], B['y'], yb, rb, via=viab, square=square, pull=pull, **kw)
        A, B = self.look(A), self.turned(B)
        zb = 0.42 if SKYN else 0.52
        if SKYN:
            self.soft = (6.5, 5.5, 9.0, 14.0)       # rut tay ngang 14 m/s2 (cong trong luc van nhe hon luc nhac thang len 9 m/s2)
        else:
            yield from self.arm(z=0.30, tol=0.05)
        up = lambda: self.j('lift_joint') + DISC_Z0 > 0.335      # day khoi phai cao han noc khoi ben canh (0.20) roi moi rut tay / chay xe
        yield from self.par(self.sky_flip(self._own(B, yb), zb),
                            self.seq(self.until(up, 1.0), self.go([*vias, self.pose_for(A['x'], A['y'], yb, rs, self.sh)], tol=0.006, ytol=0.01)),
                            self.seq(self.until(up, 1.0), self.arm(x=rs, tol=0.004)))
        # moi khoi truot ~1.3 cm trong tay luc lat, chieu tuy huong lat: ngam lai hai khoi that roi moi chong
        self.soft = None
        if not SKYN:
            yield from self.wait(0.05)
        c, s = math.cos(yb), math.sin(yb)
        def gauge():
            return self.see.near(A['x'], A['y'], self.z + (0.0 if SKYN else 0.10), 0.08), self.see.near(self.x + c * rs, self.y + s * rs, self.z + zb)      # +0.0: khoi B treo tren (noc 0.52) khong bi nham la A
        apart = lambda a, b: (b[0] - a[0]) * c + (b[1] - a[1]) * s if a and b else 0.0
        a2, b2 = gauge()
        if not (a2 and b2) or not -0.022 < apart(a2, b2) < 0.008:      # binh thuong -21..+6 mm; ngoai khoang nay la so do luc tay con dang chay (m4 xanh: +16 -> hai khoi lech 23 mm, BR khong nhan ra cap da yen)
            yield from self.wait(0.12)
            a2, b2 = gauge()
            if not (a2 and b2):                     # chong mu la hai khoi lech nhau, khoi tren roi doc duong: cho them cho toi khi thay ca hai
                yield from self.until(lambda: all(gauge()), 0.6)
                a2, b2 = gauge()
        off = clamp(apart(a2, b2), -0.035, 0.115)                    # duong: khoi B truot ra phia truoc trong ma kep (do duoc toi 82 mm), thu tay lai bu
        if os.environ.get('WATCH'):
            print('[%6.2f] %s chong Sky: lat %s, lech %s mm' % (self.t - self.tstart, self.robot[6:], 'thap' if low else 'cao', round(1000 * off) if a2 and b2 else 'khong thay'), flush=True)
        yield from self.arm(z=0.306, x=rs - off, tol=0.006)
        yield from self.release(0.022)
        b = min(self.bias(turn, 0.45), 0.86 - rs)
        d = clamp((a2[0] - self.x) * c + (a2[1] - self.y) * s - rs, -0.03, 0.03) if a2 else 0.0      # cap khoi that nam lech tam voi bao nhieu
        d = min(d, 0.86 - rs - b)
        yield from self.arm(z=0.10, x=rs + d + b, tol=0.006)
        yield from self.grip(SB / 2, trim=-b, dwell=0.06 if SKYN else 0.10)
        yield from self.arm(z=0.37, tol=0.06 if SKYN else 0.03)       # day khoi duoi phai cao han noc khoi ben canh (0.20) roi moi cho xe chay
        self.sh = 0.0

    def reach_sky(self, bx, by, yaw, path=(), reach=XR, n=2, lift=0.05, turn=0.0, lat0=0.010, fast=False, way=0.0, vout=2.0, abrake=2.4, z=0.10, **kw):
        """z: tam khoi duoi cung can lay cao bao nhieu so voi san (0.10: khoi sat san, 0.30: khoi tren cua cap)."""
        b = self.bias(turn, 0.61)
        aim = Aim(self, bx, by)
        if fast and MPC and way:
            jam = self.jam
            tn = Turn(self, 'sh', 0.26, side=way, a=abrake, vout=vout, elim=(-0.05, 0.05), over=0.0, tail=34, short=0.012)
            def hand():
                yield from self.snatch(yaw, z, aim, reach, b, hb=SB / 2, half=0.17, upper=n > 1, turn=tn)
                if self.jam == jam:
                    yield from self.arm(z=z + lift, tol=lift - 0.012)
                tn.say('kep cap Sky')
                tn.finish()
                tn.ok = self.jam == jam
            yield from self.par(self.go([*path, self.pose_for(bx, by, yaw, reach - b)], tol=0.007, ytol=0.012, shift=aim, rein=tn, **kw), hand())
            self.sh = 0.0
            return
        go = self.go([*path, self.pose_for(bx, by, yaw, reach - b)], tol=0.007, ytol=0.012, shift=aim, **kw)
        if fast:
            yield from self.par(go, self.snatch(yaw, z, aim, reach, b, hb=SB / 2, half=0.17, upper=n > 1))
        else:
            yield from self.par(go, self.slide_in(bx, by, yaw, z, 0.19, lat0=lat0, bias=b, aim=aim))
            self.cmp('cap Sky luc kep', aim.x, aim.y, True)
            yield from self.grip(SB / 2, upper=n > 1, trim=-b)
        yield from self.arm(z=z + lift, tol=lift - 0.012 if fast else 0.02)
        if fast:
            self.sh = 0.0

    def off(self, x, y):
        """(x, y) cach tam xe bao nhieu: (doc theo mui xe, ngang sang trai)."""
        dx, dy, c, s = x - self.x, y - self.y, math.cos(self.yaw), math.sin(self.yaw)
        return dx * c + dy * s, dy * c - dx * s

    def calm_arm(self, timeout=0.5):
        """Cho than xe het lac va truc truot dung han dung cho."""
        n = [0]
        def ok():
            q = abs(self.jv.get('slide_joint', 0.0)) < 0.015 and abs(self.j('slide_joint') - self.S.p + self.trim) < 0.003 and abs(self.pitch) < 0.005 and abs(self.roll) < 0.005
            n[0] = n[0] + 1 if q else 0
            return n[0] >= 4
        yield from self.until(ok, timeout)

    def sky_turn(self, bx, by, yaw, z, reach=0.80):
        """Lat nguoc tai cho khoi Sky tren dinh thap (cuop thap, luat 3.5.8): kep, nhac 10 cm, quay 180 do, dat lai. Xe da dung cach thap reach, tay dang thu.
        Truc quay phai di qua tam KHOI: lech e thi lat xong khoi nam lech 2e, vai lan la roi khoi thap. Nen ngam khoi that roi moi kep, va dat lai dung giua cot."""
        yield from self.settle(0.3, 0.3)
        t = self.t
        seen = lambda: self.see.sky(bx, by, t) if hasattr(self.see, 'sky') else None
        yield from self.until(seen, 0.35)
        q = seen() or (bx, by)
        self.rel(bx, by, 'ngam (%+.0f %+.0f) %s' % (1000 * (q[0] - bx), 1000 * (q[1] - by), 'thay' if seen() else 'KHONG thay'))
        d, l = self.off(*q)
        if d > 0.855 or d < 0.70 or abs(l) > 0.06:            # qua tam tay: nhich xe
            yield from self.go([self.pose_for(*q, yaw, reach)], tol=0.012, ytol=0.012, vmax=0.8, amax=1.5)
            yield from self.settle(0.3, 0.3)
            d, l = self.off(*q)
        self.sh = clamp(l, -0.07, 0.07)
        yield from self.arm(z=z, half=0.155, tol=0.02)        # chinh ngang luc tay con thu, roi moi vuon thang vao: ngon khong huc khoi
        d, l = self.off(*q)
        self.sh = clamp(l, -0.07, 0.07)
        yield from self.arm(z=z, x=clamp(d, 0.5, 0.86), tol=0.006)
        yield from self.calm_arm()                            # khoi dinh chat vao cot (ma sat rat lon): kep luc tay con troi la keo lech ca thap
        self.rel(bx, by, 'truoc kep')
        yield from self.grip(SB / 2, upper=False)
        self.rel(bx, by, 'da kep')
        if not self.held(SB / 2):
            yield from self.release(0.055)
            return False
        self.soft = (5.0, 2.5, 7.0)
        yield from self.arm(z=z + 0.10, tol=0.01)              # nua duong cheo khoi 141 mm: nhac 10 cm la du quay, robot van duoi 1200 mm
        d, l = self.off(bx, by)                               # dat lai vao giua cot, khong phai cho cu cua khoi
        self.sh = clamp(l, -0.07, 0.07)
        d = clamp(d, 0.5, 0.86)
        yield from self.arm(spin=self.spin + math.pi, x=d, tol=0.02)
        self.soft = None
        yield from self.settle(0.4, 0.4)
        yield from self.until(lambda: abs(self.shc - self.sh) < 0.002, 0.6)
        self.rel(bx, by, 'da lat')
        yield from self.regrip_x(d)
        yield from self.calm_arm()
        yield from self.touch_down(z, over=0.02)
        yield from self.release(0.055, dwell=0.05)
        self.rel(bx, by, 'da tha')
        return True

    def place_sky(self, bx, by, yaw, z, path=(), reach=0.55, clear=0.05, high=None, late=0.7, x=None, low=False, over=0.014, wide=0.022, sh=0.0, quick=False, **kw):
        """Dat chong Sky, tam khoi duoi cung o cao z so voi san duoi chan.
        high: do cao mang di duong, chi ha xuong khi con cach dich < late (m)."""
        p1 = self.pose_for(bx, by, yaw, reach, sh)
        def hand():
            if high is not None:
                yield from self.arm(z=high, x=x, wait=False)
                yield from self.until(lambda: math.hypot(self.x - p1[0], self.y - p1[1]) < late, 12.0)
                if low:                                     # ha than da nang bang chan
                    self.hi = 0.0
            yield from self.arm(z=z + clear, x=reach, tol=0.01)
        yield from self.par(self.go([*path, p1], tol=0.008, ytol=0.012, **kw), hand(), self.shift_near(p1, sh))
        if quick:                                       # len Transfer: BR ngam lai bang lidar, lech vai mm khong sao
            yield from self.settle(0.8, 0.2)
            yield from self.regrip_x(reach)
        else:
            yield from self.settle(0.5 if MPC else 0.4, 0.25 if MPC else 0.4)
            yield from self.regrip_x(reach)
            yield from self.calm_arm(0.12 if MPC else 0.35)
        yield from self.touch_down(z, over=over)
        yield from self.release(wide, dwell=0.05)
