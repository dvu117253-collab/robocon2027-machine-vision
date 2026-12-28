"""Referee: scores from the blocks' true positions, independent of the two robots. Writes a timeline, violations and the score."""
import os
import json
import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from .world import Blocks
from .size import measure, LMAX, WMAX, HMAX
from .field import SPOTS, PILLAR, sky_blocks, terrain, EB, SB

PTS = {'L1': (10, 20, 40), 'L2': (20, 40, 80)}

class Referee(Node):
    def __init__(self, teams=('red', 'blue'), quiet=False, board=True):
        super().__init__('referee')
        self.B, self.teams, self.quiet = Blocks(self), teams, quiet
        self.t, self.start, self.log, self.done = 0.0, None, [], False
        self.trans = {k: set() for k in teams}              # block already scored on the Transfer
        self.tower, self.since, self.home = {}, {}, {}        # tower: (cell, team or None) -> two layers of Earth blocks, Sky block, upper colour
        self.scored = {}                                      # events already reported once
        self.viol = []
        self.fell, self.lay = [], {}                          # blocks dropped / toppled: (t, block, what); last resting place: (place, layer)
        self.mandate = {k: None for k in teams}
        self.mustika = {k: None for k in teams}
        self.bearer = {}                        # which ball is being carried by which team's BR
        self.own = {f'cube_sky_{q["idx"]:02d}': q['own'] for q in sky_blocks().values()}
        self.own.update({f'cube_sky_{i}': (-1, 0) for i in range(21, 31)})      # blocks set up in advance by the colour flipping test (an older test script)
        self.clk = self.pc = False
        self.create_subscription(Clock, '/clock', self._clk, 5)
        self.pub = self.create_publisher(String, '/robocon/score', 5)
        self.size = {}                                        # largest dimensions of each robot (length, width, height)
        self.last = 0.0
        self.board, self.tb = self.create_publisher(String, '/competition/scoreboard', 5) if board else None, -9.0
    def say(self, s):
        self.log.append((self.t, s))
        if not self.quiet:
            print('[%6.2f] %s' % (self.t, s), flush=True)
    def _clk(self, m):
        self.clk = True
        self.tick(m.clock.sec + m.clock.nanosec * 1e-9)

    def joints(self, r, m):
        """Rules 11.6, 11.7: measures the robot's true dimensions from its joint angles."""
        q = measure(r, {n.split('/')[-1]: v for n, v in zip(m.name, m.position)})
        if q is None or self.start is None or self.done:
            return
        self.size[r] = tuple(max(a, b) for a, b in zip(q, self.size.get(r, (0.0, 0.0, 0.0))))
        for v, lim, what in zip(q, (LMAX, WMAX, HMAX), ('LENGTH', 'WIDTH', 'HEIGHT')):
            if v > lim + 0.001 and (r, what) not in self.scored:
                self.scored[(r, what)] = 0
                self.viol.append((self.t, r, f'OVER {what}'))
                self.say(f'VIOLATION {r}: OVER {what} {1000 * v:.0f} mm (limit {1000 * lim:.0f})')

    def spare_clock(self, m):
        """Backup clock from the robots' joint_states: sometimes the /clock bridge receives no time from Gazebo (2 out of 8 test matches)."""
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if not self.clk and t > 2.5:
            if not self.pc:
                self.pc = True; print('Referee: no /clock, using the joint_states time', flush=True)
            self.tick(t)

    def tick(self, t):
        if self.start is None:
            return
        self.t = t - self.start
        if t - self.last >= 0.05:
            self.last = t
            self.step()
    def begin(self, t):
        self.start = t
    def team_of(self, n):
        return 'red' if '_red_' in n else 'blue' if '_blue_' in n else None
    def step(self):
        P = self.B.p
        if not P:
            return
        pos = {k: v for k, v in P.items() if k.startswith('cube_') or k.startswith('mustika')}
        if os.environ.get('EVAL_DIR') and self.t - getattr(self, 't_ghi', -9.0) >= 0.2:      # true positions, for evaluating the camera after the match
            self.t_ghi = self.t
            with open(os.environ['EVAL_DIR'] + '/truth.jsonl', 'a') as f:
                f.write(json.dumps([round(self.t + self.start, 3), {k: [round(v, 4) for v in p[:3]] + ([round(v, 3) for v in self.B.axis(k, (*self.own[k], 0))] if k in self.own else []) for k, p in pos.items()}]) + '\n')
        # still for > 0.25 s
        st = {}
        for k, p in pos.items():
            q = self.since.get(k)
            if q is None or math.dist(q[1], p[:3]) > 0.003:
                self.since[k] = (self.t, p[:3])
            st[k] = self.t - self.since[k][0] > 0.25
        for k, p in pos.items():
            if not st[k] or not k.startswith('cube_'):
                continue
            h = SB if 'sky' in k else EB
            for tm in self.teams:
                s = 1 if tm == 'red' else -1
                x, y, z = s * p[0], p[1], p[2]
                if -4 < x < -3 and -1.8 < y < -0.8 and abs(z - 0.6 - h / 2) < 0.36 and k not in self.trans[tm]:
                    self.trans[tm].add(k)
                    self.say(f'{tm}: {k[5:]} len Transfer (%.3f %.3f)' % (abs(self.B.p[k][0]), self.B.p[k][1]) + (' colour face %+.2f' % ((1 if tm == 'red' else -1) * self.B.axis(k, (*self.own[k], 0))[2]) if k in self.own else ''))
        if os.environ.get('WATCH'):
            self.bumped(pos)
            self.shift(pos, st)
        for nm, (sx, sy, sz) in SPOTS.items():
            if nm in ('L1S', 'L1N'):                       # corner cells: one private cell per team
                for tm in self.teams:
                    self.spot((nm, tm), sx if tm == 'red' else -sx, sy, sz, (tm,), pos, st)
            else:
                self.spot((nm, None), sx, sy, sz, ('red', 'blue'), pos, st)
        self.check_mandate(pos, st)
        self.drops(P, pos, st)
        self.robots(P)
        self.pub.publish(String(data=self.summary()))
        if self.board and self.t - self.tb >= 0.2:            # same message format as the instructor's competition_manager + the Mustika mandate
            self.tb = self.t
            self.board.publish(String(data=json.dumps({'mandate': {k: v is not None for k, v in self.mandate.items()}, 'elapsed_sec': round(self.t, 1)})))
    def where(self, k, p):
        """Where block k is: (place, layer, flat?). place: storage / Sky area / Transfer / tower cell name / in the hand / floor."""
        h = SB if 'sky' in k else EB
        flat = max(abs(self.B.axis(k, a)[2]) for a in ((1, 0, 0), (0, 1, 0), (0, 0, 1))) > 0.985
        x, y, z = p[0], p[1], p[2] - h / 2                      # z: block bottom (when lying flat)
        lv = lambda z0: int(round((z - z0) / 0.35))
        if 'sky' not in k and 4.35 < y < 5.5 and abs(x) > 3.3 and z < 0.5:
            return 'storage', lv(0), flat
        if 'sky' in k and abs(x) < 0.62 and -4.88 < y < -3.62 and z < 0.12:
            return 'Sky area', 0, flat
        if 3.0 < abs(x) < 4.0 and -1.8 < y < -0.8 and min(abs(z - 0.6 - q) for q in (0, 0.35, 0.7, 1.05, 0.2, 0.4)) < 0.03:
            return 'Transfer', lv(0.6), flat
        for n, (sx, sy, sz) in SPOTS.items():
            for m in (1, -1):
                if abs(x - m * sx) < 0.27 and abs(y - sy) < 0.27 and min(abs(z - sz - q) for q in (0, 0.35, 0.7)) < 0.04:
                    return n if m > 0 else n + "'", lv(sz), flat
        if z - terrain(x, y) < 0.03 or not flat and z - terrain(x, y) < 0.12:
            return 'floor', 0, flat
        return 'hand', 0, flat

    def drops(self, P, pos, st):
        """A block at rest in an invalid place, tilted, or down a layer -> logs 'BLOCK DROPPED' with the nearest robot."""
        for k, p in pos.items():
            if not k.startswith('cube_') or not st[k]:
                continue
            w = self.where(k, p)
            o = self.lay.get(k)
            if w == o:
                continue
            self.lay[k] = w
            s = None
            if w[0] == 'floor':
                s = 'lies on the floor'
            elif not w[2] and w[0] != 'hand':
                s = 'tilted at ' + w[0]
            elif o and o[0] == w[0] and w[0] != 'storage' and w[1] < o[1]:
                s = f'fell from layer {o[1] + 1} to layer {w[1] + 1} at {w[0]}'
            elif o and o[0] == w[0] == 'storage' and w[1] < o[1]:
                s = 'toppled in storage'
            if s:
                d, n = min(((math.hypot(q[0] - p[0], q[1] - p[1]), n) for n, q in P.items() if n.startswith('robot_') and '/' not in n), default=(9, '?'))
                self.fell.append((round(self.t, 1), k[5:], s))
                self.say('BLOCK DROPPED %s: %s (%.2f %.2f %.2f) | near %s %.2f m, before %s' % (k[5:], s, *p[:3], n[6:], d, o))

    def left(self):
        """Where the remaining blocks are now (per team) -> shows which blocks were wasted."""
        out = []
        W = {k: self.where(k, p) for k, p in self.B.p.items() if k.startswith('cube_')}
        for tm in self.teams:
            c = {}
            for k, w in W.items():
                if self.team_of(k) == tm:
                    g = 'tower' if w[0] in SPOTS or w[0][:-1] in SPOTS else w[0]
                    c[g] = c.get(g, 0) + 1
            out.append(f'{tm}: ' + ', '.join(f'{v} {g}' for g, v in sorted(c.items())))
        c = {}
        for k, w in W.items():
            if 'sky' in k:
                g = 'tower' if w[0] in SPOTS or w[0][:-1] in SPOTS else w[0]
                c[g] = c.get(g, 0) + 1
        return ' | '.join(out + ['Sky: ' + ', '.join(f'{v} {g}' for g, v in sorted(c.items()))])

    def shift(self, pos, st):
        """Measurement: each time a tower block changes place and comes to rest -> its offset from the block below / the cell centre (mm, degrees)."""
        for nm, (sx, sy, sz) in SPOTS.items():
            for m in ((1, -1) if nm in ('L1S', 'L1N') else (1,)):
                T = sorted(((p[2], k, p) for k, p in pos.items() if abs(p[0] - m * sx) < 0.3 and abs(p[1] - sy) < 0.3 and p[2] > sz + 0.05), key=lambda q: q[0])[:3]
                if len(T) < 3 or not all(st[k] for _, k, _ in T):
                    continue
                key = (nm, m); v = []
                bx, by = m * sx, sy
                for _, k, p in T:
                    a = self.B.axis(k, (1, 0, 0) if abs(self.B.axis(k, (1, 0, 0))[2]) < 0.7 else (0, 1, 0))
                    v += [round(1000 * (p[0] - bx)), round(1000 * (p[1] - by)), round((math.degrees(math.atan2(a[1], a[0])) + 45) % 90 - 45)]
                    bx, by = p[0], p[1]
                o = self.home.get(key)
                if o is None or max(abs(i - j) for i, j in zip(v, o)) > 4:
                    self.home[key] = v
                    self.say('TOWER %s: bottom %+d %+d %+d deg | middle %+d %+d %+d deg | Sky %+d %+d %+d deg' % (nm if m > 0 else nm + "'", *v))

    def bumped(self, pos):
        """Measurement: Sky blocks still in storage that were moved by a robot (>12 mm or >5 degrees)."""
        for k, p in pos.items():
            if 'sky' not in k and p[1] > 4.95 and p[2] < 0.6 and abs(p[0]) > 3.3:      # back-row column in the storage was swept (not while TR is aiming at it)
                o = self.home.setdefault(k, p[:3])
                r = min(((abs(q[0] - p[0]), n, q) for n, q in self.B.p.items() if n.startswith('robot_TR') and '/' not in n and math.dist(q[:2], p[:2]) < 1.2), default=(9, '', (0, 0)))
                if math.dist(o, p[:3]) > 0.02 and r[0] > 0.05:
                    self.home[k] = p[:3]
                    self.say('STORAGE BRUSHED %s at (%.2f %.2f): (%+.0f %+.0f %+.0f) mm | %s (%.2f %.2f)' % (k[5:], *o[:2], *[1000 * (i - j) for i, j in zip(p, o)], r[1], *r[2][:2]))
            if 'sky' in k and p[2] < 0.11 and p[1] < -3.8:
                a = self.B.axis(k, (1, 0, 0)); g = math.degrees(math.atan2(a[1], a[0]))
                o = self.home.setdefault(k, (p[0], p[1], g)); dg = abs((g - o[2] + 45) % 90 - 45)
                if math.hypot(p[0] - o[0], p[1] - o[1]) > 0.012 or dg > 5:
                    self.home[k] = (p[0], p[1], g)
                    r = min(((math.hypot(q[0] - p[0], q[1] - p[1]), n) for n, q in self.B.p.items() if n.startswith('robot_TR')), default=(9, ''))
                    self.say('QUET %s: (%+.0f %+.0f) mm %.0f do | %s cach %.2f' % (k[5:], 1000 * (p[0] - o[0]), 1000 * (p[1] - o[1]), dg, r[1], r[0]))

    def spot(self, key, X, Y, Z, who, pos, st):
        """One tower cell, rules 8.2-8.4: the team owning the Earth blocks keeps their points; the Sky block counts for the colour facing up, even on an opponent's column.
        While a Sky is lifted for flipping but not finished, the points still belong to the last upper colour (FAQ 3r)."""
        nm = key[0]
        e1 = e2 = sk = up = None
        for k, p in pos.items():
            if not st[k] or abs(p[0] - X) > 0.25 or abs(p[1] - Y) > 0.25:
                continue
            tm, flat = self.team_of(k), max(abs(self.B.axis(k, v)[2]) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1))) > 0.95
            if tm in who and flat:
                a = math.atan2(self.B.axis(k, (1, 0, 0))[1], self.B.axis(k, (1, 0, 0))[0])
                half = EB / 2 * (abs(math.cos(a)) + abs(math.sin(a)))
                if abs(p[2] - Z - 0.175) < 0.03:
                    if abs(p[0] - X) + half <= 0.252 and abs(p[1] - Y) + half <= 0.252:
                        e1 = k
                    elif (nm, k, 'off') not in self.scored:
                        self.scored[(nm, k, 'off')] = 0
                        self.say(f'{tm}: {k[5:]} OFF CENTRE at {self.name(key, tm)}: dx {p[0]-X:+.3f} dy {p[1]-Y:+.3f} half width {half:.3f}')
                elif abs(p[2] - Z - 0.525) < 0.03:
                    e2 = k
            if 'sky' in k and abs(p[2] - Z - 0.80) < 0.03 and k in self.own:
                sk, q = k, self.B.axis(k, (*self.own[k], 0))[2]
                up = 'red' if q > 0.95 else 'blue' if q < -0.95 else None
        o = self.tower.setdefault(key, dict(e=[None, None], sky=None, col=None, lost=None))
        new = [e1, e2 if e1 else None]
        for i in (0, 1):
            if new[i] and new[i] != o['e'][i]:
                o['e'][i] = new[i]
                tm = self.team_of(new[i])
                self.say(f'{tm}: {self.name(key, tm)} tang {i + 1}')
        if new[0] and new[1] or not any(o['e']):
            o['lost'] = None
        elif o['e'][0] and not new[0] or o['e'][1] and not new[1]:    # light shaking: counts as a collapse only if it lasts > 0.8 s
            if o['lost'] is None:
                o['lost'] = self.t
            elif self.t - o['lost'] > 0.8:
                self.say(f'TOWER {self.name(key, "red")} COLLAPSED / pushed: {sum(v is not None for v in new)} Earth blocks still in place')
                o.update(e=new, lost=None)
                if not (new[0] and new[1]):
                    o.update(sky=None, col=None)
        if sk and o['e'][0] and o['e'][1]:
            o['sky'] = sk
            if up in self.teams and up != o['col'] and up in who:
                self.say(f'{up}: {self.name(key, up)} ' + ('= TOWER COMPLETE' if o['col'] is None else 'FLIP done, opponent Sky captured'))
                o['col'] = up
            elif up is None and (nm, sk, 'mau') not in self.scored:
                self.scored[(nm, sk, 'mau')] = 0
                self.say(f'{sk[5:]} at {self.name(key, "red")} has no colour facing up')
        elif o['sky'] and self.lay.get(o['sky'], ('',))[0] == 'floor':           # fell off the tower
            o.update(sky=None, col=None)

    def name(self, key, tm):
        """Cell name as seen by team tm (the blue team is mirrored)."""
        n = key[0]
        return n if tm != 'blue' or not n.startswith('L2') else n[:-1] if n.endswith('2') else n + '2'

    def lvl(self, nm):
        return 'L2' if nm.startswith('L2') else 'L1'
    def towers(self, tm):
        return [self.name(k, tm) for k, o in self.tower.items() if o['col'] == tm]
    def check_mandate(self, pos, st):
        for k, p in pos.items():                # who put the ball on the pole: the BR nearest to the ball while it was not yet on the pole
            if k.startswith('mustika') and p[2] > 0.8 and math.hypot(p[0], p[1]) > 0.15:
                d = sorted((math.dist(p[:2], q[:2]), r) for r, q in self.B.p.items() if r.startswith('robot_BR_') and '/' not in r)
                if d and d[0][0] < 1.1:
                    self.bearer[k] = d[0][1].rsplit('_', 1)[1]
        for tm in self.teams:
            T = self.towers(tm)
            if self.mandate[tm] is None and len(T) >= 2 and any(n.startswith('L2') or n.startswith('C_') for n in T):
                self.mandate[tm] = self.t
                self.say(f'{tm}: MANDATE Mustika')
            if os.environ.get('FORCE') and self.mandate[tm] is None:       # only when testing the ball handling alone
                self.mandate[tm] = self.t
            for k, p in pos.items():
                low = p[2] < 0.2 or st.get(k) and abs(p[2] - 0.705) < 0.015 and math.hypot(p[0], p[1] - 4.25) > 0.3       # touches the floor, or rolls on the Transfer / L1
                if k.startswith('mustika') and low and (k, 'dropped') not in self.scored:
                    self.scored[(k, 'dropped')] = 0
                    self.viol.append((self.t, k, 'BALL DROPPED')); self.say('VIOLATION %s: BALL DROPPED at (%.2f,%.2f)' % (k, *p[:2]))
                if k.startswith('mustika') and st[k] and not any(self.mustika.values()) and self.mandate[tm] is not None and self.bearer.get(k) == tm:       # only the first ball, for the team that placed it
                    if math.hypot(p[0], p[1]) < 0.09 and p[2] > 1.3:
                        self.mustika[tm] = self.t
                        self.say(f'{tm}: MUSTIKA on the centre pole')
    def robots(self, P):
        for r, p in P.items():
            if not r.startswith('robot_') or '/' in r:
                continue
            up = self.B.axis(r, (0, 0, 1))[2]
            s = 1 if r.endswith('red') else -1
            x, y, z = s * p[0], p[1], p[2]
            def once(tag, msg):
                if (r, tag) not in self.scored:
                    self.scored[(r, tag)] = 0
                    self.viol.append((self.t, r, msg)); self.say(f'VIOLATION {r}: {msg} at ({x:.2f},{y:.2f},{z:.2f})')
            if up < 0.9:
                once('lat', 'TIPPED OVER')
            if '_TR_' in r and x > -3.0 - 0.0 and abs(y) < 3.0:
                once('L1', 'TR len L1')
            if '_TR_' in r and self.mandate.get(r.rsplit('_', 1)[1]) is None and abs(x) < 0.90 and abs(y - 4.25) < 0.90:
                once('tru', 'TR entered the ball pole cell without mandate')
            if '_BR_' in r:
                on = abs(x) < 3.0 and abs(y) < 3.0
                if on and z > 0.5:
                    self.scored.setdefault((r, 'in'), 0)
                if (r, 'in') in self.scored and z < 0.45:
                    once('dropped', 'BR fell off L1/Transfer')
    def score(self, tm):
        s = 5 * len(self.trans[tm])
        for k, o in self.tower.items():
            p = PTS[self.lvl(k[0])]
            s += sum(p[i] for i in (0, 1) if o['e'][i] and self.team_of(o['e'][i]) == tm) + (p[2] if o['col'] == tm else 0)
        return s + (250 if self.mustika[tm] is not None else 0)
    def summary(self):
        return ' | '.join(f'{tm}: {self.score(tm)} points, {len(self.towers(tm))} towers, mandate {self.mandate[tm] is not None}, mustika {self.mustika[tm] is not None}' for tm in self.teams)


def main():
    """Independent referee running next to the instructor's competition_manager: starts counting when the match starts, prints the score at time-out."""
    rclpy.init()
    ref = Referee(board=False)
    clk = [0.0]
    ref.create_subscription(Clock, '/clock', lambda m: clk.__setitem__(0, m.clock.sec + m.clock.nanosec * 1e-9), 5)

    def board(m):
        d = json.loads(m.data)
        if d.get('running') and ref.start is None and clk[0] > 0:
            ref.begin(clk[0]); ref.say('referee: match started')
        if ref.start is not None and not d.get('running') and not ref.done:
            ref.done = True
            ref.say('TIME UP: %s | violations %s' % (ref.summary(), ref.viol))
            ref.say('MAX DIMENSIONS (mm): ' + ', '.join(f'{r[6:]} ' + ' x '.join('%.0f' % (1000 * v) for v in q) for r, q in sorted(ref.size.items())))
            ref.say(f'BLOCKS LEFT: {ref.left()} | dropped {len(ref.fell)}: {ref.fell}')
    from sensor_msgs.msg import JointState
    for r in ('robot_TR_red', 'robot_BR_red', 'robot_TR_blue', 'robot_BR_blue'):
        ref.create_subscription(JointState, f'/{r}/joint_states', lambda m, r=r: ref.joints(r, m), 5)
    ref.create_subscription(String, '/competition/scoreboard', board, 5)
    if os.environ.get('SCORE_FILE'):                  # record the score every second (simulation time, match second, red, blue) for the video overlay
        f = open(os.environ['SCORE_FILE'], 'w', buffering=1)
        ref.create_timer(0.5, lambda: ref.start is not None and f.write('%.2f %.2f %d %d\n' % (clk[0], clk[0] - ref.start, *[ref.score(q) for q in ('red', 'blue')])))
    try:
        rclpy.spin(ref)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
