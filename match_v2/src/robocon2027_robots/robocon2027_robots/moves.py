"""Grip / place skills shared by TR and BR (coordinates in the red frame)."""
import os
import math
import time
from .core import RobotCore, DISC_X0, DISC_Z0, clamp
from .field import terrain, wrap, EB, SB
from .mpc import TurnMPC, TS as MTS

MPC = os.environ.get('MPC', '1') == '1'          # robot body + arm computed together when gripping an Earth column / releasing on the Transfer (mpc.py); MPC=0: old way

SKYN = os.environ.get('SKYN', '1') == '1'        # shorter Sky trip: flip block A close to the floor, less waiting when gripping / stacking / placing; SKYN=0: old way

XE, XS = 0.515, 0.44          # distance robot centre -> block centre while carrying (Earth / Sky)
XR = 0.77                     # long reach: BR standing outside the L1 strip can still grip blocks on the Transfer
ZE = 0.17                     # disc height when gripping an Earth column (above the floor)
OPEN_E, OPEN_S = 0.245, 0.135
FORK_X, FORK_Z, FORK_H = 0.1875, 0.15, 0.0785      # ball cradle: ball centre 0.1875 ahead of the disc, nubs 0.15 above the disc, half-width while supporting
FORK_UP = FORK_Z + 0.031        # how far the ball centre is above the disc when it sits in the cradle
OPEN_N = 0.194                 # narrow opening when the neighbouring column is only 60 mm away (back row of the Earth storage)

class Aim:
    """Centre of the block about to be gripped: reread from perception while approaching, locked when the arm starts extending."""
    def __init__(self, r, bx, by, near=0.15, dx=0.0):
        self.r, self.x0, self.y0, self.x, self.y, self.lock, self.near, self.dx = r, bx, by, bx + dx, by, False, near, dx      # dx: deliberate aiming offset

    def __call__(self):
        if not self.lock:
            q = self.r.see.at(self.x0, self.y0, r=self.near, still=0.0)
            if q:
                self.x, self.y = q[0] + self.dx, q[1]
        return self.x - self.x0, self.y - self.y0


class Turn:
    """Connects TurnMPC to go(): the robot reverses continuously at the end of its path while the hand stays still relative to the floor.
    axis 'slide': the slide compensates (approach along the arm); 'sh': both fingers shift sideways to compensate (approach across the arm).
    x0: arm extension when the robot is at the reversal point; hand(): offset of the hand from the block along the approach (m)."""
    def __init__(self, r, axis, win, side=1.0, x0=0.0, a=4.0, vout=1.5, elim=(0.0, 0.18), over=0.008, tail=45, short=0.0):
        self.r, self.axis, self.win, self.side, self.x0, self.a, self.vout, self.elim, self.over, self.tail, self.short = r, axis, win, side, x0, a, vout, elim, over, tail, short      # short: how much earlier the robot reverses, the arm makes up for it
        key = (axis, round(win / MTS))
        if key not in r.mpcs:
            r.mpcs[key] = TurnMPC(ax=9.0 if axis == 'slide' else 14.0, vx=1.6 if axis == 'slide' else 0.55, win=max(2, round(win / MTS) + 1)).prepare()
        self.q = r.mpcs[key]
        self.q.warm = None
        self.on = self.end = self.ok = self.done = self.still = False
        self.left, self.n, self.t0, self.v0 = 9.0, 0, None, 0.0
        self.log = [0.0, 0.0, 0.0, 0.0, 0]             # largest hand error within the window, farthest body overshoot, QP error, ms, number of solves

    def lim(self):
        r = self.r
        return min(self.a, 0.95 * 9.81 * 0.27 / (0.24 + max(r.legs) + 0.12 * r.L.p) * 0.7)      # same limit as _base: the higher the body, the gentler the braking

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
        b = -rem + v * 0.02                            # delay from command to motion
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
        if self.axis == 'sh' or near:                  # keep the hand still at the block: compensate exactly for the body's current error
            t = min(max(-b, self.elim[0] - (0.0 if self.axis == 'sh' else 0.02)), self.elim[1])
            vm = 0.55 if self.axis == 'sh' else 1.6
            d = min(max(t - e, -vm * dt), vm * dt)
            if self.axis == 'slide':                   # no jerks: the arm changes speed by at most 12 m/s2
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
            print('[%6.2f] %s MPC %s: window %.2f s, hand error %.0f mm, body overshoot %+.0f mm, leaves at %+.2f m/s | QP %.1f ms x%d, error %.0f mm' % (r.t - r.tstart, r.robot[6:], what, r.t - self.t0, 1e3 * self.log[0], 1e3 * self.log[1],
                  r.v[0] * math.cos(r.yaw) + r.v[1] * math.sin(r.yaw) if self.axis == 'slide' else math.hypot(r.v[0], r.v[1]), self.log[3], self.log[4], 1e3 * self.log[2]), flush=True)
        elif os.environ.get('WATCH'):
            print('[%6.2f] %s MPC %s: window not reached' % (r.t - r.tstart, r.robot[6:], what), flush=True)


class Skills(RobotCore):
    mpcs, put_at = {}, None

    def put_turn(self, bx, by, yaw, path=(), carry=0.07, hold=ZE, reach=XE, floor=0.6, sky=False, late=9.0, **kw):
        """Release a column while the robot reverses: lower it close to the floor while still braking, the slide keeps the column still just long enough to touch down and open the fingers."""
        self.put_at = (bx, by)
        turn = Turn(self, 'slide', 0.20, x0=reach, a=3.9, elim=(-0.03, 0.18), over=0.02, vout=1.0) if sky else Turn(self, 'slide', 0.16, x0=reach, a=3.9)
        gap = 0.030 if sky else 0.022
        p1 = self.pose_for(bx, by, yaw, reach)
        level = lambda: clamp(floor - self.z, -0.05, 0.05)             # if the body has not fully risen to the Transfer height, the arm goes down less
        def hand():
            yield from self.arm(z=hold + carry, x=reach, tol=0.03, timeout=6.0)
            t = self.t
            while not turn.end and (turn.left > (0.34 if sky else 0.27) or math.hypot(self.x - p1[0], self.y - p1[1]) > late):                   # how far the block slipped in the hand: measured by lidar while braking
                off = self.see.held(self.t - 0.08) if hasattr(self.see, 'held') else None
                if turn.on and off is not None and abs(off) < 0.08:
                    turn.x0 = reach - off
                yield
            self.L.vmax = 2.0
            while not turn.end and not turn.still:
                self.L.goal = clamp(hold + gap + level() - DISC_Z0, 0.0, self.lift_max)
                yield
            if turn.end:                                              # the window cannot be reached: do it the old way, with the robot standing still
                yield from self.regrip_x(reach)
            if sky:                                                   # the block sits +-13 mm off in the hand: lower until contact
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
            turn.say('release column')
            turn.finish()
        yield from self.par(self.go([*path, p1], tol=0.010, ytol=0.015, rein=turn, **kw), hand())

    def pose_for(self, bx, by, yaw, d, sh=0.0):
        """Robot pose that puts the hand centre (reach d, lateral shift sh to the left) exactly at (bx, by)."""
        return (bx - d * math.cos(yaw) + sh * math.sin(yaw), by - d * math.sin(yaw) - sh * math.cos(yaw), yaw)

    def shift_near(self, p, sh, dist=0.9):
        """Shift the two fingers sideways only near the target (at the Transfer cell there is not enough room)."""
        yield from self.until(lambda: math.hypot(self.x - p[0], self.y - p[1]) < dist, 12.0)
        self.sh = sh

    def aligned(self, p, yaw, lat=0.015, dyaw=0.04, dist=1e9):
        """The robot is aligned with the approach line (p, yaw) and at most dist from p."""
        dx, dy = self.x - p[0], self.y - p[1]
        return (abs(-dx * math.sin(yaw) + dy * math.cos(yaw)) < lat and abs(wrap(self.yaw - yaw)) < dyaw
                and abs(dx * math.cos(yaw) + dy * math.sin(yaw)) < dist)

    def pick_col(self, bx, by, yaw, back=0.40, vin=1.5, lift=0.05, via=(), hold=ZE, **kw):
        """Grip a column of 2 Earth blocks by driving in: arm retracted while turning, extend only once aligned, grip, lift."""
        p0, p1 = self.pose_for(bx, by, yaw, XE + back), self.pose_for(bx, by, yaw, XE)
        def hand():
            yield from self.arm(z=0.24, x=0.10, half=OPEN_E, wait=False)
            yield from self.until(lambda: self.aligned(p0, yaw, dist=0.12) or self.aligned(p1, yaw, dist=0.4), 9.0)
            yield from self.arm(z=hold, x=XE)
        yield from self.par(self.go([*via, p0, (*p1, vin)], tol=0.010, ytol=0.012, cut=0.03, gate=(0.24, 0.010), **kw), hand())
        yield from self.grip(EB / 2)
        yield from self.arm(z=hold + lift, tol=0.02)

    def slide_in(self, bx, by, yaw, z, half, lat0=0.010, bias=0.0, yaw0=0.0, aim=None, sh=0.0):
        """Arm kept retracted; wait until the robot is aligned (error < 8 mm, < 0.8 degrees), then brake and extend the fingers to the block centre at the same time."""
        yield from self.arm(z=max(z, 0.22), x=0.12, half=half, wait=False)
        aim = aim or Aim(self, bx, by)
        ahead = lambda: (aim.x - self.x) * math.cos(yaw) + (aim.y - self.y) * math.sin(yaw) + bias
        lat = lambda: abs(-(aim.x - self.x) * math.sin(yaw) + (aim.y - self.y) * math.cos(yaw) - sh)
        jam = self.jam
        yield from self.until(lambda: self.jam > jam or lat() < lat0 and abs(self.v[1] * math.cos(yaw) - self.v[0] * math.sin(yaw)) < 0.25 and abs(wrap(self.yaw - yaw)) < (yaw0 or max(0.02, lat0)) and ahead() < 1.05, 9.0)
        aim.lock = True                             # the arm is about to occlude the block: stop remeasuring
        self.cmp('when extending', aim.x, aim.y, (half if not isinstance(half, tuple) else half[0]) < 0.17)
        t = self.t
        while self.t - t < 3.0 and self.jam == jam:
            d = min(ahead(), 0.86)
            yield from self.arm(z=z, x=d, wait=False)
            if abs(ahead() - DISC_X0 - self.j('slide_joint')) < 0.008 and math.hypot(self.v[0], self.v[1]) < 0.05 and abs(self.j('lift_joint') + DISC_Z0 - z) < 0.01:
                return
            yield

    def snatch(self, yaw, z, aim, reach, bias=0.0, slack=0.035, hb=EB / 2, half=0.225, upper=True, turn=None):
        """Grip an Earth column while the robot is STILL BRAKING / REVERSING (approaching across the fingers): the open fingers leave 50 mm on each side, so extend early,
        shift both fingers sideways to cover what the robot has not yet travelled, and close before the slide stops completely. Only for approaches along the finger axis."""
        c, s, jam = math.cos(yaw), math.sin(yaw), self.jam
        ahead = lambda: (aim.x - self.x) * c + (aim.y - self.y) * s + bias
        lat = lambda: -(aim.x - self.x) * s + (aim.y - self.y) * c
        rot, mp = (lambda: abs(wrap(self.yaw - yaw))), turn is not None
        slack = 0.052 if mp else slack              # MPC: both fingers already shifted 5 cm towards the block
        yield from self.arm(z=max(z, 0.22), x=0.12, half=half, wait=False)      # open 0.225 (not 0.245): even a 2 cm overshoot does not sweep the row behind
        yield from self.until(lambda: self.jam > jam or abs(lat()) < 0.50 and rot() < 0.10 and ahead() < reach + 0.05, 9.0)      # the robot has reached the centre along the arm: extending early while still rushing in makes the fingertips hit the column
        def go_in():                                # lateral error of the robot at the moment the fingertips touch the block face (in 0.06 s)
            self.S.goal, self.S.vmax = clamp(ahead() - hb - 0.105 - DISC_X0 - 0.10 * max(self.v[0] * c + self.v[1] * s, 0.0), 0.0, 0.45), 2.0      # wait right in front of the block face
            e, v = abs(lat()), abs(-self.v[0] * s + self.v[1] * c)
            k = 1.0 - 0.06 * v / max(2.0 * e, 1e-3)
            return self.jam > jam or rot() < 0.03 and e * max(k, 0.0) ** 2 < slack
        yield from self.until(go_in, 3.0)
        aim.lock = True                             # the arm is about to occlude the block: stop remeasuring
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
        self.snap = True                            # the arm is still finishing its extension: keep braking with the unloaded acceleration
        def follow():                               # the fingers are closing: the robot still drifts a few mm
            t = self.t
            while self.j('left_finger_joint') > hb + 0.006 and self.t - t < 0.6:
                if not mp or turn.end:
                    self.sh = clamp(lat(), -0.05, 0.05)
                yield
            self.snap = False
        yield from self.par(self.grip(hb, dwell=0.06, upper=upper, trim=-bias), follow())

    def reach_col(self, bx, by, yaw, path=(), reach=XR, lift=0.05, hold=ZE, half=OPEN_E, turn=0.0, lat0=0.010, yaw0=0.0, sh=0.0, fast=False, dodge=0.0, way=0.0, vout=2.0, abrake=4.6, **kw):
        """Grip a column of 2 Earth blocks: the robot stops outside, the slide extends straight out, grip, lift. sh: if the robot cannot line up (next to the fence), shift the two fingers sideways."""
        self.sh = sh
        b = self.bias(turn, 0.55)
        aim, jam = Aim(self, bx, by, dx=dodge), self.jam
        if fast and MPC and way:
            turn = Turn(self, 'sh', 0.26, side=way, a=abrake, vout=vout, elim=(-0.05, 0.05), over=0.0, tail=34, short=0.012)
            def hand():
                yield from self.snatch(yaw, hold, aim, reach, b, turn=turn)
                if self.jam == jam:
                    yield from self.arm(z=hold + lift, tol=lift - 0.012)
                turn.say('grip column')
                turn.finish()
                turn.ok = self.jam == jam
            yield from self.par(self.go([*path, self.pose_for(bx, by, yaw, reach - b)], tol=0.007, ytol=0.012, shift=aim, rein=turn, **kw), hand())
            if self.jam == jam:
                self.cmp('column at grip', aim.x, aim.y, False)
            return
        if fast:
            yield from self.par(self.go([*path, self.pose_for(bx, by, yaw, reach - b)], tol=0.007, ytol=0.012, shift=aim, **kw), self.snatch(yaw, hold, aim, reach, b))
        else:
            yield from self.par(self.go([*path, self.pose_for(bx, by, yaw, reach - b, sh)], tol=0.007, ytol=0.012, shift=aim, **kw), self.slide_in(bx, by, yaw, hold, half, lat0=lat0, bias=b, yaw0=yaw0, aim=aim, sh=sh))
        if self.jam > jam:                          # finger blocked by the column: do not grip anyway, let the caller back out and aim again
            return
        bx, by = aim.x, aim.y
        self.cmp('column at grip', bx, by, False)
        if not fast:
            yield from self.grip(EB / 2, trim=-b)
        # the right finger (force limited) normally stops at 0.161-0.174; stopping earlier means it is blocked and the grip is loose: the column would lean 13 degrees when lifted and fall on the Transfer
        for _ in range(2):
            if max(self.j('right_finger_joint'), self.j('right_upper_joint')) < EB / 2 + 0.0012:
                break
            print('[%6.2f] %s right finger blocked (%.3f %.3f), gripping again' % (self.t - self.tstart, self.robot[6:], self.j('right_finger_joint'), self.j('right_upper_joint')), flush=True)
            yield from self.release(0.018)
            yield from self.grip(EB / 2, trim=-b)
        yield from self.arm(z=hold + lift, tol=lift - 0.012 if fast else 0.02)      # fast grip: the robot can drive as soon as the block is 12 mm off the floor
        if fast:
            self.sh = 0.0                           # move the block to the middle of the robot while driving

    def firm(self):
        """Is the column gripped firmly: both right finger pads must rest on the blocks (normally 0.161-0.174). If one pad slips past or is blocked, the upper block falls when lifted."""
        a, b = self.j('right_finger_joint'), self.j('right_upper_joint', 0.165)
        return max(a, b) < EB / 2 + 0.004 and min(a, b) > EB / 2 - 0.020

    def regrip_x(self, reach):
        """The block slips in the hand on slopes / when braking (up to 4-5 cm): the lidar measures its rear face, and the arm extends or retracts to compensate so the block lands on centre and does not touch the robot's nose."""
        if not hasattr(self.see, 'held'):
            return
        t = self.t - 0.03
        yield from self.until(lambda: self.see.held(t) is not None, 0.18)
        off = self.see.held(t)
        if os.environ.get('WATCH') and off is not None and abs(off) <= 0.008 or off is None and os.environ.get('WATCH'):
            from .debug import held
            print('[%6.2f] %s block in hand measured %s, true %s' % (self.t - self.tstart, self.robot[6:], 'not seen' if off is None else '%+.0f tilt %.1f' % (1000 * off, math.degrees(self.see.lean())), held(self)), flush=True)
        if off is not None and 0.008 < abs(off) < 0.08:
            self.cmp_say(off)
            yield from self.arm(x=clamp(reach - off, 0.30, 0.86), tol=0.008, timeout=0.6)

    def cmp_say(self, off):
        if os.environ.get('WATCH'):
            from .debug import held
            print('[%6.2f] %s block slipped %+.0f mm in hand, compensating (true %s) n %d | %s' % (self.t - self.tstart, self.robot[6:], 1000 * off, held(self), self.see.hand[1], 'measured tilt %.1f ' % math.degrees(self.see.lean()) + self.see.hd), flush=True)

    def turned(self, K):
        """Right before flipping: reread the colour direction with the camera (now close, clearer than from far away)."""
        own = self.see.red(K['x'], K['y'])
        if own and tuple(own) != tuple(K['own']):
            print('[%6.2f] %s camera close-up: block (%.2f %.2f) colour points to %s, read from afar %s' % (self.t - self.tstart, self.robot[6:], K['x'], K['y'], own, K['own']), flush=True)
            return {**K, 'own': own}
        return K

    def place_col(self, bx, by, yaw, path=(), back=0.30, carry=0.07, hold=ZE, tol=0.010, reach=XE, sh=0.0, glide=False, **kw):
        p1 = self.pose_for(bx, by, yaw, reach, sh)
        def early():                                                   # ~0.25 s before stopping: measure the block's slip in the hand and lower it close to the floor
            yield from self.arm(z=hold + carry, x=reach, tol=0.03, timeout=6.0)
            # column leaning / robot still rushing in but already lowered: the column's bottom corner drags on the floor, pushes against the L2 edge strip and the robot gets stuck (loat6/02)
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
        if lean > 0.045:                            # column leaning in the hand: open the fingers wide and let the column settle upright before retracting, otherwise the fingers drag it off centre
            if os.environ.get('WATCH'):
                print('[%6.2f] %s column leans %.1f deg in hand, waiting for it to settle' % (self.t - self.tstart, self.robot[6:], math.degrees(lean)), flush=True)
            yield from self.release(0.028, dwell=0.20)
        else:
            yield from self.release(0.018)
        self.t_put = self.t                         # only from now on does the lidar see the column standing by itself
        if back:
            yield from self.go([self.pose_for(bx, by, yaw, reach + back)], tol=0.05, vend=0.8)

    def place_far(self, path, p1, tol, hold, carry, reach, sh, **kw):
        yield from self.par(self.go([*path, p1], tol=tol, ytol=0.015, **kw), self.arm(z=hold + carry, x=reach, tol=0.03), self.shift_near(p1, sh))
        yield from self.regrip_x(reach)

    def unhand(self, keep=0.11):
        """Pull the arm away from the block just placed before driving sideways."""
        yield from self.arm(x=0.12, wait=False)
        yield from self.until(lambda: self.j('slide_joint') < keep, 0.6)

    def leave(self, bx, by, yaw, reach, back=0.07):
        """Retract the arm while backing up a little: the front wheels do not brush the tower when driving sideways."""
        yield from self.par(self.unhand(), self.go([self.pose_for(bx, by, yaw, reach + back, self.sh)], tol=0.02, ytol=0.05, vend=0.6))
        self.sh = 0.0

    # ---------- Mustika ball: cradle on the TR fingertips ----------
    def ball_scoop(self, bx, by, yaw, z, zup, **kw):
        """Slide the cradle along both sides of the ball, close so the 4 round nubs support it below its centre, lift straight up. z: height of the ball centre on the pole."""
        self.fork = -math.pi / 2
        zd = z - 0.034 - FORK_Z                              # disc height that puts the nubs 34 mm below the ball centre
        tx, ty = bx - FORK_X * math.cos(yaw), by - FORK_X * math.sin(yaw)
        yield from self.par(self.go([self.pose_for(bx, by, yaw, 0.70)], tol=0.007, ytol=0.012, **kw), self.slide_in(tx, ty, yaw, zd, 0.13),
                            self.until(lambda: self.fork_out(), 2.0))
        off = self.m * (-(bx - self.x) * math.sin(yaw) + (by - self.y) * math.cos(yaw))      # ball offset to the left of the robot
        self.loaded = True
        self.gl, self.gr, self.gu = FORK_H + off, FORK_H - off, 0.16
        yield from self.until(lambda: self.j('right_finger_joint') < FORK_H - off + 0.003 and self.j('left_finger_joint') < FORK_H + off + 0.003, 0.8)
        self.soft = (5.0, 3.0, 2.5, 2.0)            # the ball only rests on 4 nubs, it is not clamped: if body and arm jerk together it rolls out
        yield from self.arm(z=zd + zup, tol=0.02, vz=0.35, timeout=1.5)

    def fork_out(self):
        return self.j('left_fork_joint') < -1.5 and self.j('right_fork_joint') < -1.5

    # ---------- Sky blocks ----------
    def sky_grab(self, bx, by, yaw, reach, top=0.10, via=(), square=True, dmin=-0.17, pull=0.0, **kw):
        """Lower the arm from above and grip one Sky block (top = height of the block centre above the floor)."""
        # block already rotated a few degrees by an earlier brush: rotate the robot with it, otherwise the fingers hold only two edges and the block twists out when lifted / flipped
        d = self.see.skew(bx, by) if square and hasattr(self.see, 'skew') else 0.0
        self.seen_skew = d
        self.skewed = d if 0.025 < abs(d) < 0.17 and d > dmin else 0.0       # dmin: turning that way would push the robot against the neighbouring block
        if self.skewed:
            print('[%6.2f] %s block (%.2f %.2f) rotated %.1f deg, turning the robot with it' % (self.t - self.tstart, self.robot[6:], bx, by, math.degrees(d)), flush=True)
        yaw += self.skewed
        p = self.pose_for(bx, by, yaw, reach)       # extend only when close: extending early hooks the fingers on the L1 wall / steps while the robot is still turning
        yield from self.par(self.go([*via, p], tol=0.010, ytol=0.012, **kw),
                            self.seq(self.until(lambda: math.hypot(self.x - p[0], self.y - p[1]) < 1.4, 20.0),
                                     self.arm(z=top + 0.24, x=reach, half=OPEN_S, tol=0.03)))      # 9 cm above the top of the neighbouring blocks: no contact even if the robot sways
        # the robot stops up to 1 cm off: move both fingers to the block centre, otherwise gripping drags the block into its neighbour
        q = self.see.near(bx, by, self.z + 0.10, 0.10)
        if q:
            self.cmp('Sky when lowering', q[0], q[1], True, self.z + 0.15)
        def center():                               # the robot still drifts a few mm and is half a degree off: keep aiming until the grip
            if q:
                self.sh = clamp(-(q[0] - self.x) * math.sin(self.yaw) + (q[1] - self.y) * math.cos(self.yaw), -0.015, 0.015)
        if q:
            c, s = math.cos(yaw), math.sin(yaw)
            reach = clamp((q[0] - self.x) * c + (q[1] - self.y) * s, reach - 0.02, min(reach + 0.02, 0.86))
        yield from self.par(self.arm(z=top, x=reach, tol=0.006), self.until(lambda: center() or abs(self.j('lift_joint') + DISC_Z0 - top) < 0.03, 0.8))
        self.sh += pull                             # pull the block away from its neighbour's corner before lifting: touching corners lift the neighbour too (s7, s5: sky_11 was swept)
        yield from self.grip(SB / 2, upper=False, dwell=0.05 if SKYN else 0.10)
        return reach

    def sky_flip(self, d, z, at=0.34 if SKYN else 0.365):
        """Lift the block to z and flip it 90 degrees: d = +1/-1 is the direction (along the robot's nose) of our colour half -> our colour faces up.
        at: height at which the flip starts. SKYN: with ~17 degrees left the next task may start (lowering the arm takes longer than the rest of the flip)."""
        yield from self.par(self.arm(z=z, tol=0.025 if SKYN else 0.015),       # the block's corner sweeps a circle of 0.141 m: it must be above the neighbours' tops before flipping
                            self.seq(self.until(lambda: self.j('lift_joint') + DISC_Z0 > at, 1.0), self.arm(spin=self.spin - d * math.pi / 2, stol=0.30 if SKYN else 0.06)))

    def low_ok(self, A, side):
        """Can block A be flipped close to the floor: free space in front of / behind A, and the diagonal block (if any) only on the side opposite to where A is shifted (side > 0: left)."""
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
        """Aim at where the block really is (it may have been moved a few cm), not at the drawing."""
        q = self.see.at(K['x'], K['y'], r=0.14, still=0.0)
        own = self.see.red(K['x'], K['y'])                  # camera: which way our colour half points
        if own and own != tuple(K['own']):
            print('[%6.2f] %s camera sees block (%.2f %.2f) colour towards %s, differs from drawing %s' % (self.t - self.tstart, self.robot[6:], K['x'], K['y'], own, K['own']), flush=True)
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
        """A, B: dict(x, y, own). Flip A in place, flip B and stack it on A, then grip both.
        (ya, ra), (yb, rb): robot heading and reach when gripping A, B; rs: reach when stacking B on A (robot heading yb).
        nudge: after flipping, put A down slightly shifted (forward, left) so it does not rub against the neighbours' corners."""
        yb = ya if yb is None else yb
        rb = ra if rb is None else rb
        rs = ra if rs is None else rs
        A0 = A
        A, B = self.look(A), self.look(B)
        r = yield from self.sky_grab(A['x'], A['y'], ya, ra, via=via, square=square, **kw)
        # flipping close to the floor leaves only ~1 cm to the neighbours: a block that was moved / rotated is lifted high before flipping (loat5/03: the corner hit the next block and ruined the whole next trip)
        moved = math.hypot(A['x'] - A0['x'], A['y'] - A0['y']) > 0.007 or abs(self.seen_skew) > 0.018
        low = SKYN and not self.skewed and not moved and self.low_ok(A, nudge[1])
        self.sh += nudge[1]
        flip = self.sky_flip(self._own(self.turned(A), ya), 0.21, at=0.180) if low else self.sky_flip(self._own(self.turned(A), ya), 0.40)
        if self.skewed:                             # turn the robot straight while holding the block: it is put down square to the field
            yield from self.par(flip, self.seq(self.until(lambda: self.j('lift_joint') + DISC_Z0 > 0.32, 1.0), self.go([self.pose_for(A['x'], A['y'], ya, r)], tol=0.008, ytol=0.012)))
        else:
            yield from flip
        yield from self.arm(z=0.106, x=min(r + nudge[0], 0.86), tol=0.006)
        yield from self.release(0.022)
        yield from self.arm(z=0.30, tol=0.045 if SKYN else 0.02)       # the finger pad bottom is 45 mm below the disc centre and the block top is at 0.20: extending before being high enough sweeps the block just placed
        self.sh = 0.0
        yield from self.sky_grab(B['x'], B['y'], yb, rb, via=viab, square=square, pull=pull, **kw)
        A, B = self.look(A), self.turned(B)
        zb = 0.42 if SKYN else 0.52
        if SKYN:
            self.soft = (6.5, 5.5, 9.0, 14.0)       # horizontal arm retraction at 14 m/s2 (combined with gravity still less than the 9 m/s2 straight lift)
        else:
            yield from self.arm(z=0.30, tol=0.05)
        up = lambda: self.j('lift_joint') + DISC_Z0 > 0.335      # the block's bottom must be above the neighbours' tops (0.20) before retracting the arm / driving
        yield from self.par(self.sky_flip(self._own(B, yb), zb),
                            self.seq(self.until(up, 1.0), self.go([*vias, self.pose_for(A['x'], A['y'], yb, rs, self.sh)], tol=0.006, ytol=0.01)),
                            self.seq(self.until(up, 1.0), self.arm(x=rs, tol=0.004)))
        # each block slips ~1.3 cm in the hand while flipping, in a direction that depends on the flip: aim at both real blocks again before stacking
        self.soft = None
        if not SKYN:
            yield from self.wait(0.05)
        c, s = math.cos(yb), math.sin(yb)
        def gauge():
            return self.see.near(A['x'], A['y'], self.z + (0.0 if SKYN else 0.10), 0.08), self.see.near(self.x + c * rs, self.y + s * rs, self.z + zb)      # +0.0: block B hanging above (top 0.52) is not mistaken for A
        apart = lambda a, b: (b[0] - a[0]) * c + (b[1] - a[1]) * s if a and b else 0.0
        a2, b2 = gauge()
        if not (a2 and b2) or not -0.022 < apart(a2, b2) < 0.008:      # normally -21..+6 mm; outside this range the value was measured while the arm was still moving (m4 blue: +16 -> blocks 23 mm apart, BR did not see the pair as settled)
            yield from self.wait(0.12)
            a2, b2 = gauge()
            if not (a2 and b2):                     # stacking blind leaves the blocks misaligned and the upper one falls on the way: wait longer until both are visible
                yield from self.until(lambda: all(gauge()), 0.6)
                a2, b2 = gauge()
        off = clamp(apart(a2, b2), -0.035, 0.115)                    # positive: block B slipped forward in the gripper (up to 82 mm measured), retract the arm to compensate
        if os.environ.get('WATCH'):
            print('[%6.2f] %s stacking Sky: flip %s, offset %s mm' % (self.t - self.tstart, self.robot[6:], 'low' if low else 'high', round(1000 * off) if a2 and b2 else 'not seen'), flush=True)
        yield from self.arm(z=0.306, x=rs - off, tol=0.006)
        yield from self.release(0.022)
        b = min(self.bias(turn, 0.45), 0.86 - rs)
        d = clamp((a2[0] - self.x) * c + (a2[1] - self.y) * s - rs, -0.03, 0.03) if a2 else 0.0      # how far the real pair is from the reach centre
        d = min(d, 0.86 - rs - b)
        yield from self.arm(z=0.10, x=rs + d + b, tol=0.006)
        yield from self.grip(SB / 2, trim=-b, dwell=0.06 if SKYN else 0.10)
        yield from self.arm(z=0.37, tol=0.06 if SKYN else 0.03)       # the bottom of the lower block must be above the neighbours' tops (0.20) before the robot drives
        self.sh = 0.0

    def reach_sky(self, bx, by, yaw, path=(), reach=XR, n=2, lift=0.05, turn=0.0, lat0=0.010, fast=False, way=0.0, vout=2.0, abrake=2.4, z=0.10, **kw):
        """z: height of the lowest block's centre above the floor (0.10: block on the floor, 0.30: upper block of a pair)."""
        b = self.bias(turn, 0.61)
        aim = Aim(self, bx, by)
        if fast and MPC and way:
            jam = self.jam
            tn = Turn(self, 'sh', 0.26, side=way, a=abrake, vout=vout, elim=(-0.05, 0.05), over=0.0, tail=34, short=0.012)
            def hand():
                yield from self.snatch(yaw, z, aim, reach, b, hb=SB / 2, half=0.17, upper=n > 1, turn=tn)
                if self.jam == jam:
                    yield from self.arm(z=z + lift, tol=lift - 0.012)
                tn.say('grip Sky pair')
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
            self.cmp('Sky pair at grip', aim.x, aim.y, True)
            yield from self.grip(SB / 2, upper=n > 1, trim=-b)
        yield from self.arm(z=z + lift, tol=lift - 0.012 if fast else 0.02)
        if fast:
            self.sh = 0.0

    def off(self, x, y):
        """Distance of (x, y) from the robot centre: (along the nose, sideways to the left)."""
        dx, dy, c, s = x - self.x, y - self.y, math.cos(self.yaw), math.sin(self.yaw)
        return dx * c + dy * s, dy * c - dx * s

    def calm_arm(self, timeout=0.5):
        """Wait until the body stops swaying and the slide stops at its place."""
        n = [0]
        def ok():
            q = abs(self.jv.get('slide_joint', 0.0)) < 0.015 and abs(self.j('slide_joint') - self.S.p + self.trim) < 0.003 and abs(self.pitch) < 0.005 and abs(self.roll) < 0.005
            n[0] = n[0] + 1 if q else 0
            return n[0] >= 4
        yield from self.until(ok, timeout)

    def sky_turn(self, bx, by, yaw, z, reach=0.80):
        """Flip the Sky block on top of a tower in place (tower capture, rule 3.5.8): grip, lift 10 cm, rotate 180 degrees, put back. The robot already stands at distance reach from the tower with the arm retracted.
        The rotation axis must pass through the BLOCK centre: with an offset e the block ends up 2e off, and falls after a few flips. So aim at the real block before gripping, and put it back on the centre of the column."""
        yield from self.settle(0.3, 0.3)
        t = self.t
        seen = lambda: self.see.sky(bx, by, t) if hasattr(self.see, 'sky') else None
        yield from self.until(seen, 0.35)
        q = seen() or (bx, by)
        self.rel(bx, by, 'ngam (%+.0f %+.0f) %s' % (1000 * (q[0] - bx), 1000 * (q[1] - by), 'thay' if seen() else 'NOT seen'))
        d, l = self.off(*q)
        if d > 0.855 or d < 0.70 or abs(l) > 0.06:            # beyond reach: move the robot a little
            yield from self.go([self.pose_for(*q, yaw, reach)], tol=0.012, ytol=0.012, vmax=0.8, amax=1.5)
            yield from self.settle(0.3, 0.3)
            d, l = self.off(*q)
        self.sh = clamp(l, -0.07, 0.07)
        yield from self.arm(z=z, half=0.155, tol=0.02)        # correct sideways while the arm is still retracted, then extend straight in: the fingers do not hit the block
        d, l = self.off(*q)
        self.sh = clamp(l, -0.07, 0.07)
        yield from self.arm(z=z, x=clamp(d, 0.5, 0.86), tol=0.006)
        yield from self.calm_arm()                            # the block sticks firmly to the column (very high friction): gripping while the hand still drifts drags the whole tower
        self.rel(bx, by, 'before grip')
        yield from self.grip(SB / 2, upper=False)
        self.rel(bx, by, 'gripped')
        if not self.held(SB / 2):
            yield from self.release(0.055)
            return False
        self.soft = (5.0, 2.5, 7.0)
        yield from self.arm(z=z + 0.10, tol=0.01)              # half the block diagonal is 141 mm: lifting 10 cm is enough to rotate and the robot stays below 1200 mm
        d, l = self.off(bx, by)                               # put back on the centre of the column, not where the block was
        self.sh = clamp(l, -0.07, 0.07)
        d = clamp(d, 0.5, 0.86)
        yield from self.arm(spin=self.spin + math.pi, x=d, tol=0.02)
        self.soft = None
        yield from self.settle(0.4, 0.4)
        yield from self.until(lambda: abs(self.shc - self.sh) < 0.002, 0.6)
        self.rel(bx, by, 'flipped')
        yield from self.regrip_x(d)
        yield from self.calm_arm()
        yield from self.touch_down(z, over=0.02)
        yield from self.release(0.055, dwell=0.05)
        self.rel(bx, by, 'released')
        return True

    def place_sky(self, bx, by, yaw, z, path=(), reach=0.55, clear=0.05, high=None, late=0.7, x=None, low=False, over=0.014, wide=0.022, sh=0.0, quick=False, **kw):
        """Place a Sky stack with the lowest block centre at height z above the floor under the legs.
        high: carrying height on the way, lowered only when closer than late (m) to the target."""
        p1 = self.pose_for(bx, by, yaw, reach, sh)
        def hand():
            if high is not None:
                yield from self.arm(z=high, x=x, wait=False)
                yield from self.until(lambda: math.hypot(self.x - p1[0], self.y - p1[1]) < late, 12.0)
                if low:                                     # lower the body that was raised with the legs
                    self.hi = 0.0
            yield from self.arm(z=z + clear, x=reach, tol=0.01)
        yield from self.par(self.go([*path, p1], tol=0.008, ytol=0.012, **kw), hand(), self.shift_near(p1, sh))
        if quick:                                       # onto the Transfer: BR aims again with its lidar, a few mm do not matter
            yield from self.settle(0.8, 0.2)
            yield from self.regrip_x(reach)
        else:
            yield from self.settle(0.5 if MPC else 0.4, 0.25 if MPC else 0.4)
            yield from self.regrip_x(reach)
            yield from self.calm_arm(0.12 if MPC else 0.35)
        yield from self.touch_down(z, over=over)
        yield from self.release(wide, dwell=0.05)
