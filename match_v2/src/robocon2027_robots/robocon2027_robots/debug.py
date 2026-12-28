import math
from .size import measure


def truth(r):
    """True positions, ONLY for measurement / logging; the strategy does not read them."""
    if not hasattr(r, '_truth'):
        from .world import Blocks
        r._truth = getattr(r.see, 'b', None) or Blocks(r, hz=25)
    return r._truth


def compare(r, what, x, y, small=True, zmax=9.0):
    """Log: how far the position (x, y) SEEN by the robot is from the nearest real block, and how far off the robot's self-localisation is."""
    B = truth(r)
    L = [(math.hypot(r.m * p[0] - x, p[1] - y), k, r.m * p[0] - x, p[1] - y) for k, p in list(B.p.items()) if k.startswith('cube_') and ('sky' in k) == small and p[2] < zmax]
    if L and r.robot in B.p:
        d, k, dx, dy = min(L)
        p = B.p[r.robot]
        print('[%6.2f] %s SEEN %s (%.3f %.3f) true error (%+.0f %+.0f) mm %s | localisation error (%+.0f %+.0f) mm' % (r.t - r.tstart, r.robot[6:], what, x, y, 1000 * dx, 1000 * dy, k[5:], 1000 * (r.m * p[0] - r.x), 1000 * (p[1] - r.y)), flush=True)


def tracer(r, q):
    """TRACE=robot,t0,t1,dt,block..: robot state + block positions in the robot frame (forward, sideways, up, angle error)."""
    T0, T1, DT = float(q[1]), float(q[2]), float(q[3]) if len(q) > 3 else 0.2
    n, B = T0, truth(r)
    while True:
        t = r.t - r.tstart
        if n > t + DT:                              # clock just reset to 0 (start signal)
            n = max(T0, t)
        if n <= t < T1:
            n = t + DT - 1e-6; o = ''
            c, s = math.cos(r.yaw), math.sin(r.yaw); d = 0.1 + r.j('slide_joint')
            near = [k[5:] for k, p in list(B.p.items()) if k.startswith('cube_') and math.hypot(r.m * p[0] - r.x - c * d, p[1] - r.y - s * d) < 0.27 or (k.startswith('cube_') and abs(r.roll) + abs(r.pitch) > 0.08 and math.hypot(r.m * p[0] - r.x, p[1] - r.y) < 0.75)]
            near += [k for k in B.p if k.startswith('mustika') and math.hypot(r.m * B.p[k][0] - r.x - c * d, B.p[k][1] - r.y - s * d) < 0.5]
            for k in dict.fromkeys([*q[4:], *near]):
                k = k if k.startswith('mus') else 'cube_' + k
                if k in B.p:
                    p = B.p[k]; dx, dy = r.m * p[0] - r.x, p[1] - r.y; c, s = math.cos(r.yaw), math.sin(r.yaw)
                    V = [(r.m * v[0] * c + v[1] * s, v[2]) for v in (B.axis(k, q3) for q3 in ((1, 0, 0), (0, 1, 0), (0, 0, 1)))]      # true roll angle around the horizontal axis (0 = flat)
                    v = max(V, key=lambda q2: math.hypot(*q2)); a = math.atan2(v[1], v[0])
                    o += ' | %s fwd %.3f side %.3f up %.3f roll %.1f up %.2f' % (k[5:], c*dx + s*dy, -s*dx + c*dy, p[2] - r.z, (math.degrees(a) + 45) % 90 - 45, B.axis(k, (0, 0, 1))[2])
            print('  T%.2f %.3f %.3f %.3f yaw%.1f p%.1f r%.1f v(%.2f %.2f %.1f) leg %s sl %.2f li %.2f f %.3f %.3f d %.2f %.2f%s' % (t, r.x, r.y, r.z, math.degrees(r.yaw), math.degrees(r.pitch), math.degrees(r.roll), *r.vcmd, ' '.join('%.2f' % l for l in r.legs), r.j('slide_joint'), r.j('lift_joint'), r.j('left_finger_joint'), r.j('right_finger_joint'), r.j('left_disc_joint'), r.j('right_disc_joint'), o), flush=True)
        yield


def _rel(B, rn, k):
    """Position and two axes of block k in the body frame of robot rn (from the same data frame, so no delay error)."""
    _, _, _, x, y, z, w = B.p[rn]
    def inv(v):
        a, b, c = v; x_, y_, z_ = -x, -y, -z
        tx, ty, tz = 2*(y_*c - z_*b), 2*(z_*a - x_*c), 2*(x_*b - y_*a)
        return (a + w*tx + y_*tz - z_*ty, b + w*ty + z_*tx - x_*tz, c + w*tz + x_*ty - y_*tx)
    p, q = B.p[k], B.p[rn]
    return inv((p[0]-q[0], p[1]-q[1], p[2]-q[2])), inv(B.axis(k, (0, 0, 1))), inv(B.axis(k, (1, 0, 0)))


def watcher(r):
    """Report as soon as a gripped block drifts (>12 mm) or tilts (>6 degrees) in the hand."""
    B, ref, t0, last = truth(r), {}, None, None
    seen, ntf = None, r.t
    ang = lambda a, b: math.degrees(math.acos(max(-1.0, min(1.0, sum(i*j for i, j in zip(a, b))))))
    slow = 0.0
    n, sx, mx, at = 0, 0.0, 0.0, ()
    while True:
        if max(abs(v) for v in r.vcmd) > 0.05:
            slow = r.t
        if r.sensing and r.robot in B.p and B.p[r.robot] is not seen:       # self-localisation error at low speed (the true position is ~1-2 ticks late, so measure only when slow)
            seen = B.p[r.robot]
            if math.hypot(*r.v[:2]) < 0.05:
                e = math.hypot(r.m * seen[0] - r.x, seen[1] - r.y)
                n, sx = n + 1, sx + e
                if e > mx:
                    mx, at = e, (round(r.t - r.tstart, 2), round(r.x, 2), round(r.y, 2))
            if r.t > ntf + 60:
                ntf = r.t
                print('[%6.2f] %s localisation error when still/slow: mean %.1f mm, max %.1f mm %s | largest correction %.0f mm, %d scans, IMU lost %d times, longest %.0f ms' % (r.t - r.tstart, r.robot[6:], 1000 * sx / max(n, 1), 1000 * mx, at, 1000 * r.fixmax, r.fixes, r.ins.lost, 1000 * r.ins.gap), flush=True)
        hold = r.loaded and r.robot in B.p
        still = abs(r.L.v) < 0.03 and abs(r.S.v) < 0.03 and abs(r.j('left_disc_joint') - r.spin) < 0.02
        if not hold or abs(r.j('left_disc_joint') - r.spin) > 0.1:
            ref, t0 = {}, None
        elif still and B.p[r.robot] is not last:
            last = B.p[r.robot]
            t0 = t0 or r.t
            hx, hz = 0.1 + r.j('slide_joint'), r.j('lift_joint')
            now = {}
            for k in list(B.p):
                if k.startswith('cube_'):
                    p, u, f = _rel(B, r.robot, k)
                    q = (p[0] - hx, p[1] - r.m * r.sh, p[2] - hz)
                    if abs(q[0]) < 0.14 and abs(q[1]) < 0.12 and -0.2 < q[2] < 0.5:
                        now[k] = (q, u, f)
            if r.t - t0 > 0.12:
                for k, (q, u, f) in now.items():
                    if k not in ref:
                        ref[k] = [q, u, f, 0]
                        continue
                    o = ref[k]; d = math.dist(q, o[0]); a = max(ang(u, o[1]), ang(f, o[2]))
                    o[3] = o[3] + 1 if a > 6 or (d > 0.012 and r.t - slow > 0.15) else 0
                    if o[3] >= 2:
                        print('[%6.2f] DRIFT %s %s: %.0f mm (%+.0f %+.0f %+.0f) rotated %.0f deg | robot (%.2f %.2f %.2f) p%.1f r%.1f v(%.1f %.1f %.1f) arm %.2f/%.2f' % (
                            r.t - r.tstart, r.robot[6:], k[5:], d*1000, *[1000*(i-j) for i, j in zip(q, o[0])], a, r.x, r.y, r.z, math.degrees(r.pitch), math.degrees(r.roll), *r.vcmd, hx, hz), flush=True)
                        ref[k] = [q, u, f, 0]
        yield


def foes(r):
    """Opponent BR position from the lidar against the truth, and the true distance between the two BRs."""
    B, t1, near = truth(r), 0.0, 9.0
    f = r.robot.replace('red', '#').replace('blue', 'red').replace('#', 'blue')
    while True:
        if r.t >= t1 and r.robot in B.p and f in B.p and r.t - r.tstart > 0:
            t1 = r.t + 0.25
            p, q, o = B.p[r.robot], B.p[f], r.see.rb.get('foeBR')
            d = math.dist(p[:2], q[:2])
            e = 1000 * math.hypot(o[0] - q[0], o[1] - q[1]) if o else -1
            print('  FOE %.2f %s robot (%.2f %.2f) true opponent (%.2f %.2f %.2f) distance %.2f error %.0f mm age %.2f | measured %s still %.0f s objects %s' % (r.t - r.tstart, r.robot[6:], r.m * p[0], p[1], r.m * q[0], q[1], q[2], d, e, r.t - o[3] if o else -1, (round(r.m * o[0], 2), round(o[1], 2)) if o else None, r.see.foe_idle(), [(round(a, 1), round(b, 1)) for a, b in r.see.junk()]), flush=True)
            if d < 0.85 and near >= 0.85:
                print('[%6.2f] %s the two BRs touch: distance %.2f, robot (%.2f %.2f) opponent (%.2f %.2f)' % (r.t - r.tstart, r.robot[6:], d, r.m * p[0], p[1], r.m * q[0], q[1]), flush=True)
            near = d
        yield


def held(r):
    """How far (mm) the held block REALLY is from the disc centre along the arm, and its tilt in degrees."""
    B, xc = truth(r), 0.10 + r.j('slide_joint')
    if r.robot not in B.p:
        return '?'
    zd, best = 0.21 + r.j('lift_joint'), None
    for k in [k for k in list(B.p) if k.startswith('cube_')]:
        p, up, _ = _rel(B, r.robot, k)
        if abs(p[0] - xc) < 0.13 and abs(p[1]) < 0.13 and abs(p[2] - zd) < 0.16 and (best is None or abs(p[2] - zd) < best[0]):
            best = (abs(p[2] - zd), k, p, up)
    return '?' if best is None else '%+.0f height %.3f tilt %.1f %s' % (1000 * (best[2][0] - xc), best[2][2], math.degrees(math.atan2(best[3][0], abs(best[3][2]))), best[1][5:])


def halted(r):
    """After time-out: how long and how far until the robot stops, and whether it drifts / tilts 5 s later (true positions)."""
    B = truth(r)
    while r.halt is None or r.robot not in B.p:
        yield
    p0, t0, v0 = B.p[r.robot][:3], r.halt[0], r.halt[1]
    while r.t < t0 + r.halt[3] + 0.5:
        yield
    p1, j1 = B.p[r.robot][:3], dict(r.joints)
    while r.t < t0 + r.halt[3] + 5.5:
        yield
    p2, up = B.p[r.robot][:3], B.axis(r.robot, (0, 0, 1))[2]
    arm = max(abs(r.joints[k] - j1[k]) for k in ('lift_joint', 'slide_joint', 'left_finger_joint', 'right_finger_joint'))
    leg = max([abs(r.joints[k] - j1[k]) for k in j1 if 'leg' in k or 'axle' in k and 'wheel' not in k] or [0.0])
    print('[%6.2f] STOP %s at (%.2f %.2f %.2f): was %.2f m/s, stopped in %.2f s / %.2f m | 5 s later: drift %.0f mm, arm %.0f mm, legs %.0f mm, tilt %.1f deg' % (
        r.t - r.tstart, r.robot[6:], r.m * p2[0], p2[1], p2[2], v0, r.halt[3], math.dist(p0, p1), 1000 * math.dist(p1, p2), 1000 * arm, 1000 * leg, math.degrees(math.acos(max(-1.0, min(1.0, up))))), flush=True)


def skyrel(r, x, y, what):
    """How far the Sky block nearest to (x, y) REALLY is from the centre of the two gripper discs: along the arm, sideways, up (mm), rotation (degrees)."""
    B, m = truth(r), r.m
    if r.robot not in B.p:
        return
    L = [(math.hypot(m * p[0] - x, p[1] - y), k) for k, p in B.p.items() if 'cube_sky' in k and p[2] > 1.0]
    if not L or min(L)[0] > 0.3:
        return
    k = min(L)[1]
    p, u, f = _rel(B, r.robot, k)
    g = min((B.axis(k, a) for a in ((1, 0, 0), (0, 1, 0), (0, 0, 1))), key=lambda v: abs(v[2]))
    q = B.p[r.robot]
    yr = math.atan2(2 * (q[6] * q[5] + q[3] * q[4]), 1 - 2 * (q[4] ** 2 + q[5] ** 2))
    a = (math.degrees(math.atan2(g[1], g[0]) - yr) + 45) % 90 - 45
    E = [(m * p[0] - x, p[1] - y) for n, p in B.p.items() if n.startswith('cube_') and 'sky' not in n and math.hypot(m * p[0] - x, p[1] - y) < 0.2 and p[2] < 1.25 and (p[2] < 0.9 or abs(x) > 0.6)]
    if E:
        what += ' [legs %+.0f %+.0f]' % (1000 * E[0][0], 1000 * E[0][1])
    print('[%6.2f] FLIP %s %s %s: Sky vs grip centre along %+.0f side %+.0f up %+.0f rotated %+.0f | robot vs stand %+.0f %+.0f yaw %+.1f | fingers %.3f %.3f %.3f' % (
        r.t - r.tstart, r.robot[6:], what, k[5:], 1000 * (p[0] - 0.1 - r.j('slide_joint')), 1000 * p[1], 1000 * (p[2] - r.j('lift_joint') - 0.21), a,
        1000 * (m * q[0] - r.x), 1000 * (q[1] - r.y), math.degrees(((yr if m > 0 else math.pi - yr) - r.yaw + math.pi) % (2 * math.pi) - math.pi), r.j('left_finger_joint') + 0.15, r.j('right_finger_joint') + 0.15, r.j('right_upper_joint') + 0.15), flush=True)


class Size:
    """True robot dimensions during the match (rules 11.6, 11.7: length 1400, height 1200 mm). Reports each time the old maximum is exceeded by 5 mm."""
    def __init__(self):
        self.L, self.H = 1.30, 1.15

    def __call__(self, r):
        j = r.joints
        if 'lift_joint' not in j:
            return
        L, _, H = measure(r.robot, j)
        t = r.t - r.tstart if getattr(r, 'tstart', None) else -1.0
        if L > self.L + 0.005:
            self.L = L; print('[%6.2f] %s DAI %.0f mm' % (t, r.robot[6:], 1000 * L), flush=True)
        if H > self.H + 0.005:
            self.H = H; print('[%6.2f] %s HEIGHT %.0f mm (arm %.2f, legs %.2f)' % (t, r.robot[6:], 1000 * H, j['lift_joint'] + 0.21, max(j[f'leg{i}_joint'] for i in (1, 2, 3, 4))), flush=True)
