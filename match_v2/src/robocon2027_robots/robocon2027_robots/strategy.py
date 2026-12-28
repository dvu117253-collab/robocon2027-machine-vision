"""TR and BR strategy. Coordinates in the red frame; the blue team is mirrored (RobotCore changes the signs itself)."""
import json
import math
import os
from std_msgs.msg import String
from .moves import Skills, FORK_X, FORK_UP, OPEN_E, ZE, MPC
from .core import clamp
from .field import wrap, sky_blocks, earth_col, SPOTS, EB, SB

P, U, D = math.pi, math.pi / 2, -math.pi / 2
TE = (-3.38, -1.02)          # where TR puts Earth columns on the Transfer (from the ramp)
TS = (-3.46, -1.475)         # where TR puts Sky pairs (from the stairs)
TL = 0.09                    # robot turned 5 degrees when placing near the L1 edge: the wheels do not touch the strip and the block still lands inside the cell
RF = 0.80                    # reach when flipping a Sky on top of a tower: leaves 6 cm to extend to a misplaced block
RS = 0.61                    # reach when placing a Sky on a tower (front wheels 6 cm from the tower)
XT = -3.46                   # straight lane through the Transfer
TX = (-3.46, -1.69)          # spare Sky pairs: along the south edge of the Transfer, behind the inner row of columns
# Four places for spare Earth columns on the Transfer (column centre, lateral finger shift): inner row first, outer row later
# Robot centre line = column centre - lateral shift: -3.34 (does not stick out over L1) and -3.64 (wheels 7 cm from the ramp edge)
# (the inner row must not go further back than -1.385: a spare Sky pair at TX would have only 30 mm of clearance, and 15 mm knocks the column over)
STORE = [(-3.275, -1.385, 0.065), (-3.705, -1.385, -0.065), (-3.275, -1.00, 0.065), (-3.705, -1.00, -0.065)]


HB = (-3.29, -1.61)          # Mustika handover point on the Transfer (must match vision.HB)
BZ = 0.558                   # ball dropped into the pole cup: the ball centre is at this height
HY, HT = D + 0.52, 0.48      # TR fully up on the Transfer floor (-3.53, -1.19), then turned 30 degrees, ball 0.48 ahead of the robot: TR's finger pads clear BR's north finger by 2 cm and the cradle nubs by 12 mm (standing straight they collide and the ball flies off)
HR = 0.75                    # how far from the ball BR stands when gripping: x = -2.54 (closer than -2.61 the wheels climb the L1 strip); clearly different from the waiting place HOME (0.49 m away) so TR does not confuse them
TB = (HB[0] - HT * math.cos(HY), HB[1] - HT * math.sin(HY))      # TR stands here for the handover
HZ = 0.36                    # height of the ball centre at handover (above the Transfer floor)
RB = 0.0990                  # half-width when gripping the ball: 3 nubs on each side wrap around a sphere of radius 0.105


class Base(Skills):
    tstart = 0.0
    score = None
    remain = staticmethod(lambda: 999.0)             # seconds left (set by robot_node)

    def listen(self):
        """The organisers' scoreboard: the only place where the robot learns that it may take the Mustika."""
        self.create_subscription(String, '/competition/scoreboard', self._score, 5)
        self.report = self.create_publisher(String, f'/competition/{self.robot}/placed_block', 10)

    def _score(self, m):
        try:
            self.score = json.loads(m.data)
            self.t_score = self.t
        except ValueError:
            pass

    def mandate(self):
        if os.environ.get('FORCE'):                 # only for testing the ball handling alone
            return True
        d, team = self.score or {}, self.robot.split('_')[-1]
        if 'mandate' in d:                          # the referee measures true positions (robocon2027_robots/referee.py)
            return bool(d['mandate'].get(team))
        ids = d.get(f'robot_BR_{team}', {}).get('blocks', [])      # the instructor's competition_manager: list of blocks reported by BR
        full = [k for k in {q.split(':')[0] for q in ids} if all(f'{k}:{i}' in ids for i in (1, 2, 3))]
        return len(full) >= 2 and any(k.startswith(('L2', 'C_')) for k in full)

    def say(self, s):
        print('[%6.2f] %s %s (lo %d)' % (self.t - self.tstart, self.robot[6:], s, self.miss), flush=True)


SKYN = os.environ.get('SKYN', '1') == '1'        # shorter Sky trip (see moves.py)
FAST_GRIP = os.environ.get('FAST_GRIP', '1') == '1'      # brake and grip the Earth column at the same time; FAST_GRIP=0: stop fully before gripping (for comparison)
VT, AT, AM_S = 3.0, 4.5, 4.0      # TR fetching: speed, acceleration, acceleration when arriving at the Sky area. Tried 3.6 / 5.2: 0.2 s faster per trip but it brushed the foot of the ramp and tilted > 25 degrees (mr, mb)
FLIP = os.environ.get('FLIP') == '1'      # flipping the opponent's Skies: OFF by default (user request: finish the towers, then put the ball on the centre pole). FLIP=1 only for testing the flip


class TR(Base):
    """Ground robot: Earth columns and Sky pairs -> Transfer. Loop Earth, Earth, Sky; each loop crosses the Transfer twice."""
    # Fetch all Earth first, then the Skies: TR does not wait for BR to clear the Transfer at every side change (schedule model: 152 s -> 132 s)
    PLAN = ['E40', 'E30', 'E20', 'E10', 'E00', 'E41', 'E31', 'E21', 'S3', 'S1', 'S2', 'S4']      # S3 first: clears the Sky row next to the robot, later trips have nothing left to brush

    # with an opponent: 5 safe towers first (2 L2 cells on our half, 1 shared L1 cell, 2 private L1 cells); take the Skies from our half first so as not to get in the way of the other TR.
    # The rest runs only while BR keeps clearing the Transfer, i.e. while there are free cells to build on
    DUEL = ['E40', 'E30', 'S3', 'E20', 'E10', 'S1', 'E00', 'S6', 'E41', 'E31', 'S2', 'E21', 'S7']

    def __init__(self, name, team, see, plan=None):
        super().__init__(name, team)
        self.see, self.K = see, sky_blocks()
        self.plan_ = plan or self.PLAN
        self.spare = ['E11', 'E01']              # two spare Earth columns: replacements if a column falls off the Transfer
        self.owe = False                         # the Mustika ball is still owed
        self.short = 0                           # number of Sky blocks missing from the delivered pairs
        self.side = None                         # None: start; 'N': on the ramp; 'S': on the stairs

    def run(self):
        yield from self.until(lambda: self.t0 is not None, 1e9)
        todo, done = list(self.plan_), []
        while todo:
            if self.plan_ is self.PLAN and self.see.duel():      # at the start BR blocks the view: drive out to the corridor to see the opponent (the first two jobs of both plans are the same)
                self.plan_ = self.DUEL
                todo = [q for q in self.DUEL if q not in done]
                self.say('opponent present: switching to the two-team plan')
            if self.see.duel() and len([k for k in done if k[0] == 'E']) >= 5:      # 5 columns delivered for 5 towers: check whether BR needs more
                if self.side == 'N' and self.see.at(*TE, r=0.21):                    # the old column is still there: do not fetch more yet, holding a column means waiting forever
                    self.stop()
                    yield from self.until(lambda: self.full() or self.see.clear(*TE), 10.0)
                if self.full():
                    yield from self.finish(done)
                    return
            q = todo.pop(0)
            done.append(q)
            self.say(f'start {q}')
            if q[0] == 'S':
                yield from self.sky(int(q[1]))
            elif q[0] == 'E':
                if (yield from self.earth(int(q[1]), int(q[2]))) is False:
                    if self.spare:
                        todo.insert(0, self.spare.pop(0))
                    self.say(f'skip column {q}' + (f', fetching {todo[0]} instead' if todo else ''))
                    continue
                yield from self.until(lambda: self.see.fresh(*TE, self.t_put + 0.08), 0.8)
                if self.see.height(*TE, r=0.12) < 1.2 and self.spare:       # BR cannot have taken the column this early: the column fell
                    todo.insert(0, self.spare.pop(0))
                    self.say(f'the column just placed fell, fetching {todo[0]} instead')
            elif q == 'M' or self.owe:
                yield from self.ball()
            if self.owe and self.mandate():            # at first we were not allowed to take the ball: do it as soon as the mandate arrives
                yield from self.ball()
        if self.short > 0 and not self.see.duel():  # a pair has only one block (the other slipped): fetch the spare block, otherwise one tower is missing (s7 red)
            self.say('one Sky block missing: fetching another')
            yield from self.sky(10)
        self.stop()
        self.say('PLAN DONE')
        yield from self.finish(done)

    def finish(self, done):
        """Enough blocks delivered for every tower: take the Mustika ball to BR, then clean up the spare blocks."""
        if 'M' not in done and self.remain() > 30.0 and not os.environ.get('SKIP_BALL'):
            done.append('M')
            yield from self.ball()
            if self.loaded:                         # ball still in the hand (BR could not take it): stand still and hold it, do nothing else
                self.stop()
                return
            self.fork = 0.0
        yield from self.extras(done)

    def full(self):
        """BR has no cell left to build on: all 8 cells (2 private + 6 shared) have a column. Cells not seen yet count as free."""
        return all(self.see.height(*p[:2]) > 0 for p in SPOTS.values())

    def extras(self, done):
        """Spare columns: BR no longer needs them, but every block brought onto the Transfer is still worth 5 points (rule 8.1). Put them in the four corners of the Transfer."""
        cols = [q for q in ('E41', 'E31', 'E21', 'E11', 'E01') if q not in done]
        slots = list(STORE)
        self.say('no free cell left: bringing spare columns to the Transfer ' + ' '.join(cols))
        if self.side == 'N' and self.see.at(*TE, r=0.21):         # the previous column is still at the main spot: move it inwards while waiting
            yield from self.tidy(slots.pop(0))
        if self.side == 'S' and self.see.at(*TE, r=0.21):
            self.stop()
            return
        while cols and slots and self.remain() > 11.0:
            q = cols.pop(0)
            done.append(q)
            self.say(f'start {q} (spare)')
            if (yield from self.earth(int(q[1]), int(q[2]), slots[0])) is not False:
                slots.pop(0)
        i, need = (9, 19.0) if self.see.duel() else (8, 24.0)      # two teams: two Sky blocks remain in the middle column, one per team (red bottom row, blue top row), so there is no conflict
        if self.remain() > need:
            self.say(f'start S{i} (spare)')
            yield from self.sky(i)
        self.stop()
        self.say('ALL DONE')

    def tidy(self, slot):
        self.say('moving the column at the main spot inwards')
        q = self.see.at(*TE, r=0.21, still=0.0)
        yield from self.reach_col(q[0], q[1], D, reach=0.60, vmax=1.5)
        if not self.held(EB / 2):
            yield from self.release(); yield from self.unhand()
            return
        self.see.took(*TE)
        yield from self.put(slot, [(self.x, self.y + 0.25, D)])

    def put(self, slot, path):
        x, y, sh = slot
        p = self.pose_for(x, y, D, 0.54, sh)
        yield from self.place_col(x, y, D, path=[*path, (p[0], max(0.25, p[1] + 0.5), D)], carry=0.15, vmax=2.0, back=0, reach=0.54, sh=sh)
        yield from self.par(self.go([(p[0], p[1] + 0.27, D)], tol=0.05, vend=0.8), self.seq(self.wait(0.12), self.arm(z=0.24, x=0.12, wait=False)))
        self.sh = 0.0
        self.say('placed spare column')

    def free(self):
        # just placed and the lidar has not seen it again yet: assume it is still there (MPC: the robot leaves at once so it is seen later; it once rammed the Sky pair just placed, m3 blue)
        if self.put_at and self.t - self.t_put < 3.0 and not self.see.fresh(*self.put_at, self.t_put + 0.08):
            return False
        return self.see.clear(*TE) and self.see.clear(*TS)

    def mate_far(self, d=2.6):
        """BR (seen, not communicated) is far from the Transfer: more than ~4 s until it has cleared it."""
        q = self.see.mate()
        return q is None or math.hypot(q[0] - TE[0], q[1] - TE[1]) > d

    def pass_gate(self):
        """Wait until BR has cleared the Transfer (and withdrawn its arm) before crossing."""
        if not self.free():
            self.stop()
            yield from self.until(self.free, 6.0)
            if not self.free():
                self.say('waiting for Transfer: ' + self.see.tell(*TE) + ' | ' + self.see.tell(*TS))
                yield from self.until(self.free, 999.0)
            yield from self.wait(0.08 if MPC else 0.22 if FAST_GRIP else 0.35)

    # ---- Earth columns ----
    def earth(self, ix, iy, slot=None):
        x, y = earth_col(ix, iy)
        q = self.see.at(x, y, r=0.2, still=0.0)             # the column may have been moved a few cm: aim at its real place
        if q:
            x, y = q[0], q[1]
        if self.side is None:                       # from the start cell north along the west corridor
            path = [(-4.70, -4.0, 0.5), (-4.70, 2.9, U)]
        elif self.side == 'S' and not self.free() and self.mate_far():      # BR needs a long time to clear the Transfer: go back down the stairs and around the west corridor
            self.say('passage busy, going around')
            self.arm_later(z=0.24, x=0.12)
            path = [(XT, -3.22, U), (-3.9, -3.85, U), (-4.70, -3.6, U), (-4.70, 2.9, U)]
        elif self.side == 'S':                      # straight from the stairs across the Transfer and down the ramp
            yield from self.pass_gate()
            path = [(XT, 1.6, U)]
        else:
            path = [(-3.36, 1.6, D)]
        n = self.side == 'N'
        lane = self.y > 3.2 and self.x > -3.0       # in the north corridor (just missed the ball): follow the corridor, cutting the corner hits the L1 edge (r2 blue stuck 5 s)
        # column in the storage corner: facing north the body touches the west fence (the robot can only reach x = -5.16), so approach from the east like the front row, 5 cm from the north fence, and shift both fingers to compensate
        west, sh = iy == 0 or ix == 0, -0.05 if iy and ix == 0 else 0.0
        if sh and any(self.see.at(*earth_col(k, j), r=0.2, still=0.0) for k in (0, 1, 2) for j in (0, 1) if (k, j) != (0, 1)):
            self.say(f'E{ix}{iy}: another column is in the way, skipping')
            return False
        if west:
            path = [(-2.9, 4.0, P), (x + 0.55, 4.2, P)] if lane else [*path, (-3.30, 3.3, -0.8 * P if n else 0.8 * P), (x + 0.55, 4.2, P)]
            yield from self.reach_col(x, y, P, path=path, reach=0.56, turn=0.5 * P, vmax=VT, amax=AT, sh=sh, fast=FAST_GRIP and not sh, way=-1.0)      # way: the robot approaches towards its right-hand side
            back = [(max(x + 0.56, -3.25), 4.2, P), (-3.36, 3.2, D)]
        else:
            path = [(-2.9, 3.97, P), (x, 3.97, U)] if lane else [*path, (-3.36, 3.0, 0.0 if n else U), (x, 4.0, U)]
            beside = lambda k: 0 <= k <= 4 and self.see.at(*earth_col(k, iy), r=0.2, still=0.0) is not None
            dodge = 0.006 * (beside(ix - 1) - beside(ix + 1))      # the finger clears the neighbouring column by only 5 mm: aim slightly inwards (sb blue: pushed the next column 8 cm)
            yield from self.reach_col(x, y, U, path=path, reach=0.60, half=0.194, dodge=dodge, turn=P, lat0=0.005, yaw0=0.010, vmax=VT, amax=AT)      # the gap between two columns is only 60 mm: the fingers must go in perfectly straight
            back = [(x, 4.1, U), (min(x, -3.62), 3.5, P), (-3.38, 2.7, D - 0.25), (-3.36, 2.1, D)]      # turn the last 0.25 rad separately: turning in one go overshoots by 0.2-0.4 rad and the column hits the L1 corner (-3, 3) (nr dropped blocks)
        for k in range(3):                          # finger blocked by the column (seen off-centre) or missed grip: back out and aim again at the place just seen
            if self.held(EB / 2) and self.firm():
                break
            if self.held(EB / 2):                   # gripped off-centre: lower it before opening the fingers, do not drop it
                self.say('loose grip (%.3f %.3f)' % (self.j('right_finger_joint'), self.j('right_upper_joint')))
                yield from self.arm(z=ZE, tol=0.006)
                yield from self.release(0.018)
            self.say(f'stuck while taking column E{ix}{iy}, backing out to aim again')
            yaw = P if west else U
            c, s = math.cos(yaw), math.sin(yaw)
            yield from self.arm(x=0.12, half=OPEN_E if west else 0.194, wait=False)
            yield from self.go([(self.x - 0.35 * c, self.y - 0.35 * s, yaw)], tol=0.03, ytol=0.03, vmax=0.8)
            t = self.t
            yield from self.until(lambda: self.see.fresh(x, y, t + 0.2), 0.8)
            q = self.see.at(x, y, r=0.25, still=0.0)
            if k == 2 or not q:                     # give up: skip this column, take a spare one
                yield from self.go([*back, (-3.36, 0.75 + 0.6, D)], tol=0.10, ytol=0.10, vmax=3.0, amax=4.5)
                self.side = 'N'
                return False
            x, y = q[0], q[1]
            yield from self.reach_col(x, y, yaw, reach=0.56 if west else 0.60, half=OPEN_E if west else 0.194, vmax=1.5, sh=sh)
        self.side = 'N'
        self.sh = 0.0                               # corner column: bring both fingers back to the middle of the robot right after lifting, not at placing time
        if slot is not None:                        # enter the right lane at the foot of the ramp, do not change lane on the slope
            xl = slot[0] - slot[2]
            back = [*back[:-1], (xl, 3.40, D), (xl, 2.95, D)]      # be in line and at the right angle before the wheels touch the ramp: otherwise one side's wheels drop off the ramp edge
        if west:                                    # pull the column straight out before moving sideways: the ball cradle nubs on the fingertips are close to the next column
            yield from self.arm(z=0.17 + 0.15, x=0.515, wait=False)
            if not FAST_GRIP or sh:                     # the ball cradle is folded down: the fingertips no longer stick out past the column, no waiting needed
                yield from self.wait(0.10)
        gate = lambda: self.see.clear(*TE) or slot is not None and slot is not STORE[0]
        if slot is STORE[0]:
            gate = self.free
        yield from self.par(self.go([*back, (-3.36 if slot is None else xl, 0.75, D)], tol=0.06, ytol=0.05, vend=1.2, vmax=3.0 if slot is None else 2.2, amax=4.5), self.arm(z=0.17 + 0.15, x=0.515, tol=0.03))
        if not gate():                              # wait on the ramp if BR has not taken the previous column
            self.stop(); yield from self.until(gate, 0.8)
            side, said = self.m, False              # the held column blocks the lidar (near the robot's right side for both teams): turn a little to the left to see the Transfer
            if not gate():
                yield from self.go([(-3.42, 0.80, D + 0.32 * side)], tol=0.04, ytol=0.05)
            t = self.t
            while not gate():                       # on the slope holding a column: once the Transfer is visible wait without moving, many small moves tip the robot over
                self.stop()
                yield from self.until(gate, 3.0)
                if gate():
                    break
                if not said:
                    said = True
                    self.say('waiting for Transfer: ' + self.see.tell(*TE))
                    if hasattr(self.see, 'fresh') and not self.see.fresh(*TE, t):      # the Transfer is not visible from this side: try the other side, once only
                        yield from self.go([(-3.42, 0.80, D - 0.32 * side)], tol=0.04, ytol=0.05)
            if abs(self.yaw - D) > 0.08:            # turned aside to look: straighten up BEFORE climbing the Transfer edge, climbing diagonally makes the wheels slide off the edge and the robot tips (loat7/07)
                yield from self.go([(-3.38 if slot is None else xl, 0.85, D)], tol=0.03, ytol=0.05)
        if slot is not None:
            yield from self.put(slot, [])
            return
        yield from self.put_turn(*TE, D, carry=0.15, vmax=3.0, reach=0.54) if MPC else self.place_col(*TE, D, carry=0.15, vmax=3.0, back=0, reach=0.54)      # the column slides back up to 45 mm when climbing the ramp: hold it a little further out so its foot does not touch the nose
        # back off and retract the arm at once: BR's fingers coming for the column will not touch TR's arm
        yield from self.par(self.go([(TE[0], TE[1] + 0.515 + 0.27, D)], tol=0.05, vend=0.8), self.seq(self.wait(0.12), self.arm(z=0.24, x=0.12, wait=False)))
        self.say('placed Earth column')

    # ---- Mustika ball ----
    def ball(self, patience=20.0):
        """Take the ball from the pole in the north corridor, bring it to the Transfer and hand it to BR. Returns True if handed over."""
        self.say('going for the Mustika ball')
        if self.y > 3.2:                            # already in the north corridor
            path = []
        elif self.side is None:                     # from the start cell (only in separate tests)
            path = [(-4.70, -4.0, 0.5), (-4.70, 2.7, U), (-4.2, 3.5, 0.6), (-1.9, 3.95, 0.0)]
        elif self.side == 'S' and not self.free() and self.mate_far():      # BR needs a long time to clear the Transfer: go around the west corridor
            self.arm_later(z=0.24, x=0.12)
            path = [(XT, -3.22, U), (-3.9, -3.85, U), (-4.70, -3.6, U), (-4.70, 2.7, U), (-4.2, 3.5, 0.6), (-1.9, 3.95, 0.0)]
        elif self.side == 'S':
            yield from self.pass_gate()
            path = [(XT, 1.6, U), (-3.48, 2.9, U), (-3.55, 3.62, 0.8), (-1.9, 3.95, 0.0)]      # turn more than 0.5 m away from the L1 corner (-3, 3)
        else:
            path = [(-3.36, 1.6, D), (-3.42, 2.9, D), (-3.55, 3.62, -0.8), (-1.9, 3.95, 0.0)]
        self.side = 'N'
        bx, by = 0.0, 4.25
        out = (-1.12, by, 0.0)                      # wait outside the 1x1 m cell around the pole (FAQ 6h: no entry before the mandate)
        yield from self.par(self.go([*path, out], tol=0.03, ytol=0.03, vmax=3.0, amax=4.5), self.arm(z=0.36, x=0.12, half=0.13, tol=0.02))
        self.fork = -math.pi / 2                    # mo nia
        self.stop()
        if not self.mandate():
            self.say('waiting for the Mustika mandate')
            yield from self.until(self.mandate, patience)
            if not self.mandate():
                self.say('no mandate for the ball yet, skipping')
                return False
        for k in range(3):
            yield from self.until(lambda: self.see.ball(still=0.15) or self.see.no_ball(), 2.5)
            b = self.see.ball(still=0.0)
            if b is None or b[2] > BZ + 0.05:
                self.say('no ball left on the pole')
                return False
            t = self.t
            while self.rival():                     # the opponent TR went in first: stay outside, do not compete
                self.stop(); yield
                if self.t - t > 8.0 or self.see.no_ball():
                    self.say('the opponent takes the ball first')
                    return False
            bx, by = b[0], b[1]
            if (yield from self.watch(self.ball_scoop(bx, by, 0.0, b[2], 0.10, amax=4.0), lambda: self.x < -0.88 and self.rival())):
                self.say('opponent close to the ball, backing off')
                yield from self.par(self.go([out], tol=0.05, vmax=1.0), self.arm(x=0.12, half=0.13, wait=False))
                continue
            t = self.t
            got = lambda: self.see.b and self.see.b[4] > t and (self.see.ball(still=0.0) or (0, 0, 0))[2] > BZ + 0.05
            yield from self.until(got, 0.8)
            if got():
                break
            self.say('missed ball, trying again')
            self.loaded, self.soft = False, None
            yield from self.arm(half=0.14, timeout=0.5)
            yield from self.par(self.go([out], tol=0.04, vmax=1.0), self.arm(z=0.36, x=0.12, half=0.13, wait=False))
        else:
            return False
        self.say('took the Mustika')
        yield from self.par(self.go([(-1.7, 3.95, 0.0), (-2.9, 3.95, 0.0), (-3.72, 3.66, -0.9), (-3.50, 3.0, D, 1.5), (-3.50, 0.9, D)], tol=0.06, ytol=0.05, vend=0.8, vmax=1.9, amax=1.6, alpha=3.5, wmax=2.0),
                            self.seq(self.until(lambda: self.x < -1.1, 4.0), self.arm(z=0.30, x=0.20, tol=0.03, vx=0.35, vz=0.35, timeout=4.0)))      # an arm moving at 0.6 m/s is enough to throw the ball off the 4 nubs
        if self.see.ball(still=0.0) is None:
            yield from self.until(lambda: self.see.ball(still=0.0), 0.5)
            if self.see.ball(still=0.0) is None:
                self.say('lost the ball on the way')
                self.loaded, self.soft = False, None
                return False
        if not self.free():                         # BR still has blocks to take from the Transfer: wait on the ramp
            self.stop(); yield from self.until(self.free, 25.0)
        me = self.pose_for(*HB, HY, HT)
        yield from self.go([(-3.52, -0.05, D, 1.1), (me[0], me[1], D)], tol=0.02, ytol=0.03, vmax=1.3, amax=1.8)
        yield from self.par(self.go([me], tol=0.008, ytol=0.012, vmax=0.8, amax=1.5, alpha=5.0, wmax=1.5),
                            self.seq(self.arm(z=HZ - FORK_UP, x=HT - FORK_X, tol=0.006, vx=0.35, vz=0.35, timeout=4.0)))
        self.say('waiting for BR to take the ball')
        yield from self.until(lambda: self.see.ball(still=0.15), 0.5)
        a = self.see.ball(still=0.0)                # ball height while it is in the cradle and not yet hidden by BR's arm
        # vision only (no communication): BR has stood still in front long enough -> its fingers have gripped the ball
        seen, last, said, left, near = [None], [None], [self.t], [self.t], [None]
        # TR's arm and the ball hide BR almost completely: only its south side is visible and the centre of the point cluster moves to y = -2.00 (gd: waited forever without letting go). When standing at HOME it is y = -1.12, so no confusion
        here = lambda q: -0.45 < q[1] - HB[1] < 0.17
        che = os.environ.get('HIDE_BR') == '1'       # for testing only: reproduce the measurement error of match gd (only the south side of BR visible)
        def taken():
            q = self.see.mate()
            if che and q and abs(q[1] - HB[1]) < 0.17:
                q = (q[0] - 0.4, q[1] - 0.39)
            if self.t - said[0] > 2.0:
                said[0] = self.t
                self.say('waiting for BR: BR seen at %s, robot off %.0f mm, ball %s' % (q and '(%.2f %.2f)' % tuple(q[:2]), 1000 * math.hypot(self.x - me[0], self.y - me[1]), 'visible' if self.see.ball(still=0.0) else 'hidden (seen through %d)' % self.see.emp))
            if q and here(q):
                near[0] = near[0] or self.t
            elif near[0] and self.t - near[0] < 1.5:
                near[0] = None                          # BR only passed by, it did not grip in time
            # BR left with the ball by itself: it must have stood at the handover place, be far away now, and the lidar must SEE THROUGH the ball's place (not seeing the ball is not enough: our own fingers often hide it)
            # or BR is already next to the centre pole (it only goes there with the ball)
            pil = q and -1.9 < q[0] < -0.4 and abs(q[1]) < 0.5
            if not near[0] or self.see.ball(still=0.0) or q is None or here(q) or abs(q[1] - HB[1]) < 0.30 or self.see.emp < 3 and not pil:
                left[0] = self.t
            # BR grips the ball standing at y = -1.61 (with the arm out the lidar cluster is pulled west: x from -2.2 to -3.2), so distinguish by y only and let the cradle-lowering test decide; at the waiting place (HOME, y = -1.12) it has NOT gripped
            if q is None or not -3.40 < q[0] < -2.05 or not here(q) or last[0] and math.dist(q[:2], last[0]) > 0.14:
                seen[0], last[0] = None, q and tuple(q[:2])
            elif seen[0] is None:
                seen[0] = self.t
            # BR's arm often hides the ball completely: then wait longer (after a missed grip BR backs off at once, so standing still for 2.6 s means it holds the ball)
            return seen[0] is not None and self.t - seen[0] > (0.8 if self.see.ball(still=0.0) else 2.6) and math.hypot(self.x - me[0], self.y - me[1]) < 0.05
        ok, t0 = False, self.t
        while not ok and (self.remain() > 12.0 or self.t - t0 < 8.0):
            yield from self.until(lambda: taken() or self.t - left[0] > 1.0, max(1.0, min(20.0, self.remain() - 12.0)))
            if self.t - left[0] > 1.0:              # cradle empty and BR gone: it pulled the ball out itself
                self.say('BR left with the ball')
                ok = True
                break
            if not taken():
                continue
            # real test: lower the cradle 3 cm. The ball does not follow -> BR is holding it; it follows -> not held, raise it and keep waiting
            a = a or self.see.ball(still=0.0)
            yield from self.arm(z=HZ - FORK_UP - 0.03, tol=0.005, vz=0.3, timeout=0.8)
            t = self.t
            yield from self.until(lambda: self.see.b and self.see.b[4] > t + 0.12, 0.6)
            b = self.see.ball(still=0.0)
            ok = a[2] - b[2] < 0.013 if a and b else seen[0] is not None and self.t - seen[0] > 2.6
            self.say('BR seen at (%.2f %.2f), cradle lowered 30 mm, ball dropped %s mm: %s' % (*(self.see.mate() or (0, 0))[:2], '%.0f' % (1000 * (a[2] - b[2])) if a and b else '?', 'BR holds it' if ok else 'not held'))
            if not ok:
                yield from self.arm(z=HZ - FORK_UP, tol=0.006, vz=0.3, timeout=0.8)
                if a and b:
                    seen[0] = None
        if not ok:
            self.say('BR did not come for the ball')
            return False                            # do not let go: a dropped ball costs the turn (rule 6.2)
        self.loaded, self.soft = False, None
        yield from self.arm(half=0.125, timeout=0.5)
        yield from self.arm(x=0.12, tol=0.05, timeout=1.0)          # retract the arm so the cradle clears the ball before driving: turning while the cradle still surrounds it knocks the ball away
        yield from self.go([(-3.52, me[1] + 0.05, D), (-3.50, -0.28, D)], tol=0.05, ytol=0.05, vend=0.5, vmax=2.0)
        self.fork = 0.0
        self.arm_later(z=0.24, x=0.12)
        self.say('handed over the Mustika')
        return True

    def rival(self):
        """The opponent TR is at the ball pole, closer to the ball than we are (on a tie red goes first)."""
        q = self.see.foe('TR') if hasattr(self.see, 'foe') else None
        if q is None:
            return False
        a, b = math.hypot(q[0], q[1] - 4.25), math.hypot(self.x, self.y - 4.25)
        return a < 1.6 and (a < b - 0.12 or self.m < 0 and a < b + 0.12)

    # ---- cap Sky ----
    def sky(self, i):
        K = self.K
        want = {1: ((1, 1), (1, 3)), 2: ((2, 0), (2, 4)), 3: ((0, 4), (0, 2)), 4: ((0, 0), (3, 3)), 6: ((0, 0),), 7: ((3, 3),), 8: ((4, 2), (4, 4)), 9: ((2, 0) if self.m > 0 else (2, 4),), 10: ((3, 1),)}[i]          # 10: the only spare block whose colours are split along the arm (can be flipped)
        gone = [q for q in want if self.see.at(K[q]['x'], K[q]['y'], r=0.14, still=0.0) is None]
        if gone:
            self.say(f'S{i}: Sky block already taken, skipping the trip: ' + ' '.join(f'{q}->{self.see.sky_near(K[q]["x"], K[q]["y"])}' for q in gone))
            return
        if self.side is None:                       # let BR come out first, then drive along the south wall
            yield from self.wait(0.35)
            via = [(-3.4, -5.12, 0.0)]
        elif self.side == 'N' and (i in (8, 9) or not self.free() and self.mate_far()):      # BR needs a long time to clear the Transfer: go back down the ramp and around the west corridor
            via = [(-3.42, 2.75, D), (-4.70, 2.55, D), (-4.70, -4.0, -0.5)]
            self.say('going around the west corridor')
        elif self.side == 'N':
            yield from self.pass_gate()
            via = [(XT, -1.6, D), (XT, -3.35, D)]
        else:                                       # going back down the stairs: the arm must be tucked in, extending early makes the fingers touch the step above
            self.arm_later(z=0.24, x=0.12)
            yield from self.go([(XT, -3.22, U)], tol=0.08, ytol=0.08, vend=1.2, vmax=3.0)
            via = [(-3.30, -3.70, 0.8)]
        if i == 1 and os.environ.get('LOSE_BLOCK'):     # for testing only: pretend this pair lost one block
            A = self.look(K[want[0]])
            yield from self.sky_grab(A['x'], A['y'], 0.0, 0.80, via=[*via, (-2.0, -4.3, 0.0)], vmax=VT, amax=AM_S)
            self.sh = 0.0
            yield from self.sky_flip(self._own(self.turned(A), 0.0), 0.40)
            yield from self.grip(SB / 2)
            out = [(-1.5, -4.05, 0.0)]
        elif i == 1:
            yield from self.sky_pair(K[1, 1], K[1, 3], 0.0, 0.78, nudge=(0.0, 0.008), pull=-0.010, via=[*via, (-2.0, -4.3, 0.0)], vmax=VT, amax=AM_S)
            out = [(-1.5, -4.05, 0.0)]
        elif i == 9:                               # spare single block: only bring it onto the Transfer, no need to flip
            A = self.look(K[want[0]])
            yield from self.sky_grab(A['x'], A['y'], 0.0, 0.80, via=[*via, (-2.0, -4.3, 0.0)], vmax=VT, amax=AM_S)
            self.sh = 0.0
            yield from self.arm(z=0.40, tol=0.03)
            out = [(-1.5, -4.05, 0.0)]
        elif i == 8:                               # spare pair, after the work is done
            yield from self.sky_pair(K[4, 2], K[4, 4], 0.0, 0.78, nudge=(0.0, 0.008), via=[*via, (-2.0, -4.3, 0.0)], vmax=VT, amax=AM_S)
            out = [(-1.5, -4.05, 0.0)]
        elif i == 2:
            yield from self.sky_pair(K[2, 0], K[2, 4], 0.0, 0.86, nudge=(-0.012, -0.008), via=[*via, (-2.0, -4.3, 0.0)], vmax=VT, amax=AM_S)
            out = [(-1.5, -4.05, 0.0)]
        elif i == 3:                               # stand still in the gap between the blocks and the L1 strip (0.75 m wide), only the arm slides
            via = [*via, (-2.7, -3.72, -1.0), (-1.9, -3.62, D), (-1.15, -3.42, D), (-0.8, -3.375, D)]      # finish turning outside the gap, then slide in sideways: only 3 cm of clearance on each side
            yield from self.sky_pair(K[0, 4], K[0, 2], D, 0.475, rb=0.86, nudge=(-0.012, -0.008), via=via, turn=P, square=False, vmax=VT, amax=AM_S)
            out = [(-0.9, -3.375, D), (-1.6, -3.6, -1.0)]
        elif i in (6, 7, 10):                  # a single block
            A = self.look(K[want[0]])
            ya, vi = (D, (-2.0, -3.7, -0.8)) if i == 6 else (0.0, (-2.0, -4.3, 0.0))      # the robot must face along the block's colour axis to be able to flip it
            yield from self.sky_grab(A['x'], A['y'], ya, 0.80, via=[*via, vi], dmin=-0.01 if i == 6 else -0.17, vmax=VT, amax=AM_S)
            self.sh = 0.0
            yield from self.sky_flip(self._own(self.turned(A), ya), 0.40)
            out = [(-1.6, -4.05, 0.0)]
        else:
            yield from self.sky_pair(K[0, 0], K[3, 3], D, 0.80, yb=0.0, rb=0.86, rs=0.70, via=[*via, (-2.0, -3.7, -0.8)], viab=[(-0.9, -3.8, -0.8)], vias=[(-1.1, -4.3, 0.0)], vmax=VT, amax=AM_S)
            out = [(-1.5, -4.05, 0.0)]
        self.side = 'S'
        # waypoint (XT, -3.30): return to the centre line BEFORE the first step, otherwise the wheels scrape the L1 wall (x = -3) and the robot tips
        # stay away from the L1 corner (-3,-3): the Sky pair sticking out in front would brush the L1 edge in a sharp turn
        yield from self.par(self.go([*out, (-2.75, -3.98, 0.75), (XT - 0.05, -3.62, U)], tol=0.05, ytol=0.05, vend=1.0, vmax=3.0), self.seq(self.arm(x=0.47, tol=0.1), self.arm(z=0.34, x=0.47, tol=0.03)))
        if i in (8, 9):
            # the robot stops on the 0.45 step (front wheels not yet on the Transfer), so every height gets an extra 0.15
            yield from self.place_sky(*TX, U, 0.25, path=[(XT, -3.30, U), (XT, -2.75, U)], reach=0.56, high=0.49, late=0.32, wide=0.05, vmax=1.5)
            self.say('placed spare Sky')
            yield from self.arm(z=0.45, tol=0.05)
            yield from self.arm(x=0.12, tol=0.05)
            return
        if not self.free():
            self.stop(); yield from self.until(self.free, 6.0)
            if not self.free():
                self.say('waiting for Transfer: ' + self.see.tell(*TE) + ' | ' + self.see.tell(*TS))
                # a dropped Sky block lies between the two spots: nobody can clear it, so as long as the inner Sky spot is free, place there
                yield from self.until(lambda: self.free() or self.see.clear(*TS) and self.see.at(*TE, r=0.21, still=0.0) is None and self.see.height(*TE, r=0.12) < 0.85, 999.0)
        if i <= 4 and self.held(SB / 2) and self.j('right_upper_joint') < SB / 2 - 0.021:      # the upper fingers closed completely: the upper block is not in the hand
            self.short += 1
            self.say('Sky pair has only one block (upper finger %.3f)' % self.j('right_upper_joint'))
        self.soft = (6.5, 5.5, 5.0)                 # lower gently: braking the arm at 9 m/s2 made a single Sky block slip 9 mm, twist 12 degrees and fall (p2 blue)
        if MPC:
            yield from self.put_turn(*TS, U, carry=0.24, hold=0.10, path=[(XT, -3.30, U), (XT, -2.6, U)], reach=0.47, late=0.32, sky=True)
        else:
            yield from self.place_sky(*TS, U, 0.10, path=[(XT, -3.30, U), (XT, -2.6, U)], reach=0.47, high=0.34, late=0.32, wide=0.05, quick=SKYN, clear=0.035 if SKYN else 0.05)       # lower the arm only after the last step: when the robot pitches the block hits the chassis
        self.soft = None
        self.say('placed Sky pair')
        yield from self.par(self.go([(XT, -2.13, U)], tol=0.04, ytol=0.05), self.arm(z=0.24, x=0.12, wait=False))      # back off and retract the arm so BR can take it


class BR(Base):
    """Upper level, fully autonomous: builds the towers."""
    ORDER = ['L2S', 'L2N', 'C_S', 'C_N', 'L1S', 'L1N', 'L2S2', 'L2N2']
    # order of Sky placements (schedule model): the last pair may be far away, since there is no need to return
    SKY = ['L1S', 'L1N', 'L2S', 'L2N', 'C_S', 'C_N', 'L2S2', 'L2N2']
    # each site: (place centre, robot heading, path from HUB / HOME to just before the placing point)
    SITE = {
        'L2S':  ((-1.250, -1.235), -P + TL, [(-2.25, -0.16, P), (-0.80, -0.16, P), (-0.64, -0.70, P)]),
        'L2N':  ((-1.250, 1.235), P - TL, [(-2.25, -0.16, P), (-0.80, -0.14, P), (-0.62, 0.60, P)]),
        'L2S2': ((1.250, -1.235), -TL, [(-2.25, -0.16, P), (-0.80, -0.16, P), (-0.42, -0.62, P), (0.05, -0.74, D), (0.52, -0.74, 0.0)]),
        'L2N2': ((1.250, 1.235), TL, [(-2.25, -0.16, P), (-0.80, -0.10, P), (-0.42, 0.62, P), (0.05, 0.74, U), (0.52, 0.74, 0.0)]),
        'PIL':  ((0.0, 0.0), 0.0, [(-2.25, -0.12, 0.0), (-0.90, 0.0, 0.0)]),      # centre pole (Mustika)
        'L1S':  ((-2.71, -2.695), -P + TL, [(-2.28, -1.8, P)]),
        'L1N':  ((-2.71, 2.695), P - TL, [(-2.28, -0.6, P), (-2.17, 0.2, P), (-2.17, 1.9, P)]),
        'C_S':  ((0.0, -2.695), -TL, [(-2.15, -1.8, P), (-1.95, -2.28, U), (-1.35, -2.6, 0.0)]),
        'C_N':  ((0.0, 2.695), TL, [(-2.28, -0.6, P), (-2.15, 1.8, P), (-1.95, 2.28, D), (-1.35, 2.6, 0.0)]),
    }
    # shift both fingers sideways so the robot stays clear of the L1 strip / L2 edge while the block still lands on the cell centre
    SH = {'L1S': 0.07, 'L1N': -0.07, 'C_S': -0.07, 'C_N': 0.07, 'L2S': 0.05, 'L2N': -0.05, 'L2S2': -0.05, 'L2N2': 0.05}
    TURN = {k: (P if k in ('L2S2', 'L2N2', 'C_S', 'C_N') else 0.0) for k in SH}        # angle to turn while carrying a block
    AM = 2.7                                    # legs extended when climbing: moderate acceleration to avoid slipping / tipping
    SLOW = dict(alpha=8.0, wmax=4.0)            # turn gently while carrying a block: the total grip must not exceed friction
    HOME = (-2.42, -1.12, P)

    def __init__(self, name, team, see, order=None):
        super().__init__(name, team)
        self.see = see
        self.order = order or self.ORDER
        self.skyo = order or self.SKY
        self.stage = {k: 0 for k in self.order}
        self.calm = 0.0                             # do not go flipping Skies before this time (just had to give way)
        self.at = None                              # which position it is standing at (to compute the way back)
        self.wait0, self.waitl = None, -9.0         # start / last time it had to give way
        self.skip = {}                              # towers whose colour could not be read: do not return before this time
        if hasattr(see, 'foe_vel'):
            self.brake = self.avoid

    DEAD = 10.0                                     # the opponent stood still longer than this (flipping, dead): treat it as an obstacle, stop waiting for it

    def dead(self):
        return hasattr(self.see, 'foe_idle') and self.see.foe_idle() > self.DEAD

    def lost(self):
        """The opponent BR has not been seen for long: its last known place is no longer worth avoiding (if we meet it up close, avoid() / danger() handle it)."""
        return hasattr(self.see, 'foe_age') and self.see.foe_age() > 5.0

    def avoid(self, ux, uy):
        """Maximum speed when driving in direction (ux, uy) so as not to hit the opponent BR seen ahead. After being blocked for 4 s it creeps slowly."""
        if self.see.foe_age() > 0.6:
            return 9.0
        q = self.see.foe('BR')
        dx, dy = q[0] - self.x, q[1] - self.y
        d = math.hypot(dx, dy) + 1e-6
        if d > 3.0 or (dx * ux + dy * uy) / d < 0.35 or abs(dx * uy - dy * ux) > 0.85:
            return 9.0
        vx, vy = self.see.foe_vel()
        near = clamp(-(vx * dx + vy * dy) / d, 0.0, 2.0)          # it is rushing towards us
        gap = d - 1.05 - 0.4 * near
        v = math.sqrt(4.0 * gap) if gap > 0 else 0.0
        if v < 0.15:
            if self.wait0 is None or self.t - self.waitl > 1.0:
                self.wait0 = self.t
                self.log('giving way: opponent %.2f m away' % d)
            self.waitl = self.t
            w = self.t - self.wait0
            return 0.3 if w > 4.0 and d > 0.85 or w > 8.0 else 0.0
        return v

    def way_ok(self, k):
        """Does the way to cell k stay clear of a dead opponent and dropped blocks."""
        ob = [(x, y, 0.62) for x, y in self.see.junk()] if hasattr(self.see, 'junk') else []
        if self.dead():
            ob.append((*self.see.foe('BR')[:2], 0.85))
        if not ob:
            return True
        px, py, _ = self.stand(k)
        w = [(self.x, self.y), *[p[:2] for p in (self.between(self.at, k) if self.at and self.at != k else self.SITE[k][2])], (px, py)]
        for (ax, ay), (bx, by) in zip(w, w[1:]):
            for x, y, r in ob:
                u = clamp(((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / ((bx - ax) ** 2 + (by - ay) ** 2 + 1e-9), 0.0, 1.0)
                if math.hypot(ax + u * (bx - ax) - x, ay + u * (by - ay) - y) < r:
                    return False
        return True

    def log(self, s):
        self.say(s)

    def tell(self, k, *lv):
        for i in lv:
            self.report.publish(String(data=f'{k}:{i}'))

    def back(self):
        """Path from the current place back to HOME."""
        if self.at is None:
            return []
        w = list(reversed(self.SITE[self.at][2]))
        self.at = None
        return w

    def sweep(self, q, reach, inb):
        """Path to fetch goods on the Transfer. From far away, enter along the west edge of L1 (across the arm) and grip while the robot reverses (MPC): way = the side the robot is moving to (+1: its left)."""
        path = self.back()
        y = path[-1][1] if path else self.y
        if not MPC or not FAST_GRIP or abs(y - q[1]) < 0.42 or math.hypot(q[0] - TE[0], q[1] - (TE[1] + TS[1]) / 2) > 0.45:
            return path, {}
        s = 1.0 if y > q[1] else -1.0
        away = (inb[0][1] - q[1]) * s > 0.2                     # after gripping go back the way it came: the robot reverses at once
        return [*path, (q[0] + reach, q[1] + 0.40 * s, P)], dict(way=s, vout=2.0 if away else 0.0)

    def homing(self):
        """Return to the waiting place HOME; if new goods appear on the Transfer, stop returning and go straight to fetch them."""
        go = self.go([*self.back(), self.HOME], tol=0.08, ytol=0.05, vmax=3.0, amax=self.AM)
        hang = lambda: MPC and self.x < -2.10 and abs(self.y - TE[1]) > 0.50 and abs(wrap(self.yaw - P)) < 0.15 and (self.see.at(*TE, r=0.21, still=0.30) or self.see.at(*TS, still=0.25))
        yield from self.watch(go, hang)

    # ---------- choosing work ----------
    def level(self, k):
        return 0.9 if k.startswith('L2') else 0.6

    def stand(self, k, reach=0.61):
        (x, y), yaw, _ = self.SITE[k]
        return self.pose_for(x, y, yaw, reach)

    def foe_near(self, k, d=1.15):
        """The opponent BR is right next to where we would stand (or next to the cell) -> do not go in."""
        q = self.see.foe('BR')
        if q is None or q[2] < 0.45 or self.dead() or self.lost():         # dead: handled by way_ok()
            return False
        px, py, _ = self.stand(k)
        (x, y), _, _ = self.SITE[k]
        return math.hypot(q[0] - px, q[1] - py) < d or math.hypot(q[0] - x, q[1] - y) < 0.95

    def free_site(self, but=None):
        """Next cell to build on: in order of priority, not occupied by anyone, opponent not standing there."""
        for k in self.order:
            if self.stage[k] == 0 and k != but and self.see.height(*self.SITE[k][0]) == 0.0 and not self.foe_near(k) and self.way_ok(k):
                return k
        return None

    def foe_on_l2(self, x0=-1.9):
        q = self.see.foe('BR')
        return q is not None and q[2] > 0.68 and abs(q[1]) < 1.9 and x0 < q[0] < 1.9 and not self.dead() and not self.lost()

    def yield_l2(self, k):
        """The opponent is on our half of L2 (came to flip a Sky): wait until it leaves, then climb."""
        mine = lambda: k.startswith('L2') and self.foe_on_l2() and self.see.foe('BR')[0] < 0.45
        if mine():
            self.stop(); self.log('giving way on L2')
            yield from self.until(lambda: not mine(), 8.0)

    def flip_target(self):
        """Opponent towers (or our towers just flipped) that can be flipped back for points: L2 first. Go only when the opponent is not on L2."""
        if not FLIP or self.see.foe('BR') is None or self.t < self.calm or self.foe_on_l2():
            return None
        near = {'L2S': ('L2N', 'L2S2', 'L2N2'), 'L2N': ('L2S', 'L2N2', 'L2S2'), 'L2S2': ('L2N2', 'L2S', 'L2N'), 'L2N2': ('L2S2', 'L2N', 'L2S')}.get(self.at, ('L2S', 'L2N', 'L2S2', 'L2N2'))
        for c in (-1, 0):                            # 0: finished tower with unclear colour (never seen clearly, or the opponent just stood next to it): go there, read it again, then flip
            for k in (*near, 'C_S', 'C_N'):          # 80 points before 40; when already on L2 do the neighbouring tower first
                (x, y), _, _ = self.SITE[k]
                if self.stage[k] != 1 and self.see.height(x, y) > self.level(k) + 0.85 and self.see.color_up(x, y) == c and self.t > self.skip.get(k, 0.0) and not self.foe_near(k, 1.3) and self.way_ok(k) and self.remain() > self.cost(k):
                    return k
        return None

    def cost(self, k):
        """How many seconds it takes to flip the Sky at k (drive + flip). Still holding a block at time-out scores nothing (rule 4.6.3): do not start if there is not enough time."""
        w = [(self.x, self.y), *[p[:2] for p in (self.between(self.at, k, flip=True) if self.at and self.at != k else self.SITE[k][2])], self.stand(k, RF)[:2]]
        return sum(math.dist(a, b) for a, b in zip(w, w[1:])) / 1.6 + 3.8

    def patrol(self, work):
        """No work left: patrol along the west edge of L1 with the camera facing the field to read the tower colours and see the opponent; return HOME at once when there is work."""
        self.log('no work left: patrolling, reading tower colours')
        lap = [(-2.30, -1.75, 0.0), (-2.30, -0.16, 0.0), (-2.30, 1.75, 0.0), (-2.30, -0.16, 0.0), (-2.30, -1.12, 0.0)]
        def tour():
            for p in lap:
                yield from self.go([p], tol=0.05, ytol=0.06, vmax=1.2, amax=1.5)
                yield from self.settle(0.5, 0.5)
        yield from self.watch(tour(), work)
        yield from self.go([self.HOME], tol=0.05, ytol=0.05, vmax=2.0, amax=2.5)

    def run(self):
        yield from self.until(lambda: self.t0 is not None, 1e9)
        # entering the field: climb the stairs, through the Transfer opening, back onto L1
        yield from self.par(self.go([(-4.05, -4.65, 0.5), (-3.5, -3.85, U), (-3.5, -1.33, U), self.HOME], tol=0.05, ytol=0.04, vmax=3.0, amax=self.AM),
                            self.arm(z=0.24, x=0.12, half=0.245, wait=False))
        self.log('ready on L1')
        duel, mess, idle = False, self.t, self.t
        while True:
            if not duel and self.see.duel():        # there is an opponent (not visible from the BR start cell, only from the field): take the shared cells first and leave the private L1 cells for later; the teams start from opposite sides
                duel = True
                c = ['C_S', 'C_N'] if self.m > 0 else ['C_N', 'C_S']
                self.order = self.skyo = ['L2S', 'L2N', 'L2S2', 'L2N2', c[0], 'L1S', 'L1N', c[1]]      # shared cell meant for the opponent goes last: two BRs carrying columns there would push each other
                self.log('opponent present: new cell order')
            self.recheck()
            nxt = None if os.environ.get('FORCE') else self.free_site()
            need = sorted((k for k in self.skyo if self.stage[k] == 1), key=lambda k: not self.way_ok(k))      # leave it for later if a dead opponent robot blocks the way
            e = self.see.at(*TE, r=0.21, still=0.30)              # wait until TR has fully withdrawn its arm
            if not e and nxt and self.t - idle > 3.0 and (self.see.mate() is None or math.hypot(self.see.mate()[0] - TE[0], self.see.mate()[1] - TE[1]) > 1.2):
                e = self.see.at(*TE, r=0.21, still=0.0)          # idle 3 s, TR far away, but perception still says the column is not settled: take it anyway (it once stood still for the whole match)
                if e:
                    self.log('column on Transfer reported unsettled, taking it anyway')
            if not e and nxt and self.t - idle > 5.0 and (self.see.mate() is None or math.hypot(self.see.mate()[0] - TE[0], self.see.mate()[1] - TE[1]) > 0.70):
                e = self.see.at(*TE, r=0.21, still=0.0)          # TR stands right next to it (0.8 m, arm retracted) but the column was nudged and never 'settles': the two robots wait for each other until the end (loat9/10)
                if e:
                    self.log('long wait, column on Transfer unsettled (nudged), taking it anyway')
            s = self.see.at(*TS, still=0.25)                    # Sky pair; a top < 0.9 means only one block is left
            m = self.see.ball(still=0.45) if self.mandate() else None       # no ball can be there before the mandate: what TR holds is an Earth column
            f = None
            q = self.see.at(*TS, r=0.15, still=0.0)
            if s or not q or not need:
                mess = self.t
            elif self.t - mess > 3.0:   # blocks on the Transfer for 3 s that never measure as settled: the Sky pair toppled and the two blocks lie side by side; take the one still standing
                self.log('Transfer messy (stray Sky block next to it), taking the standing stack, top %.2f' % q[2])
                s = q
            mt = self.see.mate()
            if m and abs(m[0] - HB[0]) < 0.035 and abs(m[1] - HB[1]) < 0.035 and m[2] > 0.75 and mt and math.hypot(mt[0] - TB[0], mt[1] - TB[1]) < 0.30 and self.remain() > 10.0:
                yield from self.do_ball(m)
            elif s and (len(need) >= 2 or (need and (s[2] < 0.9 or nxt is None))):
                yield from self.do_sky(s, need[0])
            elif e and nxt:
                yield from self.do_earth(nxt)
            elif need and not s and self.see.at(*TX, still=0.40) and self.remain() > 11.0:      # TR's spare Sky pair
                yield from self.do_sky(self.see.at(*TX, still=0.0), need[0])
            elif need and self.see.loose():                     # a stray Sky block fallen from a pair
                yield from self.do_sky(self.see.loose(), need[0])
            elif self.flip_target():                            # idle (nothing on the Transfer that we can use)
                yield from self.do_flip(self.flip_target())
            elif self.at is not None:
                yield from self.homing()
            elif FLIP and self.see.foe('BR') is not None and self.t - idle > (1.5 if nxt is None and not need else 8.0):
                yield from self.patrol(lambda: self.flip_target() or (self.see.at(*TE, r=0.21, still=0.30) and nxt) or (need and self.see.at(*TS, still=0.25)))
                idle = self.t
                continue
            else:
                if nxt and self.t - idle > 6.0 and self.see.at(*TE, r=0.21, still=0.0):      # a column on the Transfer but still idle: log what is seen
                    self.log('IDLE but column on Transfer: e %s s %s nxt %s need %s stage %s objects %s' % (e, s, nxt, need, self.stage, self.see.junk() if hasattr(self.see, 'junk') else '-'))
                    idle = self.t
                w = TS[1] if FAST_GRIP and (len(need) >= 2 or need and nxt is None) else self.HOME[1]      # about to start the Sky phase: wait right in front of the Sky spot
                if abs(self.y - w) > 0.15 and abs(self.x - self.HOME[0]) < (0.45 if MPC else 0.25):
                    yield from self.go([(self.HOME[0], w, P)], tol=0.04, ytol=0.04, vmax=2.0, amax=2.5)
                yield
                continue
            mess = idle = self.t

    def do_flip(self, k):
        """Go to an opponent tower and flip its Sky. If the opponent comes close, give up and back away (no fighting, no ramming)."""
        self.log(f'flipping opponent Sky at {k}')
        x, y, yaw, inb = self.tower(k)
        px, py, _ = self.stand(k)
        old, start = self.at, (self.x, self.y, self.yaw)
        path = self.between(old, k, flip=True) if old else inb
        def danger():
            q = self.see.foe('BR')
            if q is None or self.dead():
                return False
            return math.hypot(q[0] - self.x, q[1] - self.y) < 1.35 or (self.foe_on_l2(-1.0) and math.hypot(q[0] - px, q[1] - py) < 1.6)
        if danger():                                # right next to the opponent: do not go yet, stay (or return HOME if run() says so)
            self.calm = self.t + 1.0
            return
        self.at = None
        go = self.par(self.go([*path, self.pose_for(x, y, yaw, RF)], tol=0.02, ytol=0.015, vmax=2.6, amax=self.AM), self.arm(z=0.80, x=0.12, half=0.145, wait=False))
        if (yield from self.watch(go, danger)):
            self.log('opponent close, backing off')
            self.calm = self.t + (4.0 if self.m > 0 else 7.0)
            w = [q for q in reversed(inb) if q[0] < self.x - 0.15]        # waypoints already passed
            if old and not old.startswith('L2'):            # leaving an L1 cell, still on the return path of the old cell: finish that path (cutting straight to HOME hits the L2 tower)
                pts, n = [start, *path], len(self.SITE[old][2])
                def off(i):                                  # distance to segment i -> i+1
                    (ax, ay), (bx, by) = pts[i][:2], pts[i + 1][:2]
                    u = max(0.0, min(1.0, ((self.x - ax) * (bx - ax) + (self.y - ay) * (by - ay)) / ((bx - ax) ** 2 + (by - ay) ** 2 + 1e-9)))
                    return math.hypot(self.x - ax - u * (bx - ax), self.y - ay - u * (by - ay))
                j = min(range(len(pts) - 1), key=off)
                w = path[j:n] if j < n else w
            yield from self.go([*w, self.HOME], tol=0.08, ytol=0.05, vmax=3.0, amax=self.AM)
            return
        self.at = k
        if hasattr(self.see, 'color_seen'):
            t = self.t - 0.8
            yield from self.until(lambda: self.see.color_seen(x, y)[1] > t, 0.8)
            c, tc, mine = self.see.color_seen(x, y)
            if tc > t and c == 1 or tc <= t and mine:
                self.log(f'{k} ' + ('already our colour, not flipping' if tc > t else 'colour unreadable, skipping'))
                if tc > t:
                    self.see.placed(x, y)
                self.skip[k] = self.t + (3.0 if tc > t else 12.0)
                yield from self.leave(x, y, yaw, RF, 0.05)
                return
        ok = yield from self.sky_turn(x, y, yaw, 0.80, reach=RF)
        yield from self.leave(x, y, yaw, RF, 0.05)
        if ok:
            self.see.placed(x, y)
        self.log(f'flipped {k}' if ok else f'missed while flipping {k}')

    def recheck(self):
        """A cell marked 'failed' whose column still stands with both blocks: use it again. A column leaning in the hand sways for more than 1 s after release, and the lidar had not recognised it yet (top 0.00);
        giving it up costs one tower and leaves a spare Sky block in the way of the ball handover (loat10/04)."""
        for k, v in self.stage.items():
            if v == 9:
                (x, y), _, _ = self.SITE[k]
                q = self.see.at(x, y, r=0.10, still=0.6)
                if q and abs(q[2] - self.level(k) - 0.70) < 0.04:
                    self.stage[k] = 1                       # already reported to the referee when placed
                    self.log(f'column {k} still stands at ({q[0]:.3f} {q[1]:.3f}), using it again')

    def slow_turn(self, k, inb):
        """Carrying goods up L2: the turn before the step is at x = -2.25 when the legs start extending. Measured 163 times: median lateral speed 1.0 m/s; one run at 1.6 m/s slid 20 cm past, the robot dived, a wheel caught the L2 edge and it tipped (loat9/02)."""
        return [(*inb[0][:3], 1.1), *inb[1:]] if k.startswith('L2') else inb

    def do_earth(self, k):
        self.log(f'taking Earth column for {k}')
        (sx, sy), yaw, inb = self.SITE[k]
        q = self.see.at(*TE, r=0.21) or TE
        path, w = self.sweep(q, 0.825, inb)
        yield from self.reach_col(q[0], q[1], P, path=path, reach=0.825, turn=self.TURN[k], lat0=0.022, vmax=3.0, amax=self.AM, fast=FAST_GRIP, abrake=3.6, **w)
        if not self.held(EB / 2):
            self.log('missed Earth column, retrying')
            yield from self.release(); yield from self.unhand()
            return
        self.see.took(*TE)
        self.at = k
        inb = self.slow_turn(k, inb)
        yield from self.yield_l2(k)
        place = lambda path: self.place_col(sx, sy, yaw, path=path, back=0, carry=0.10, sh=self.SH[k], glide=MPC, vmax=3.0, amax=self.AM, **self.SLOW)
        if k.startswith('C_') and self.see.duel():       # the opponent may take a shared cell while we wait for the column: from the L1 corner cell we can still switch
            here = (sx, sy)
            if (yield from self.watch(place(inb), lambda: self.x < -1.75 and (self.see.height(*here) > 0 or self.foe_near(k, 1.5)))):
                n = self.free_site(but=k)
                self.log(f'{k} already taken, switching to {n}')
                self.sh = 0.0
                if n:
                    k = n; self.at = k
                    (sx, sy), yaw, inb = self.SITE[k]
                    s = math.copysign(1.0, self.y)          # at the L1 corner cell: follow the west edge, avoid the L2 side step (x > -1.8, |y| < 0.5)
                    inb = [inb[-1]] if sy * s > 2.0 else [(-2.20, 1.7 * s, P), (-2.30, 0.6 * s, P), *inb]
                yield from place(inb)
        else:
            yield from place(inb)
        self.stage[k] = 1
        self.tell(k, 1, 2)
        yield from self.leave(sx, sy, yaw, 0.515)
        yield from self.until(lambda: self.see.fresh(sx, sy, self.t_put + 0.08), 0.8)
        top = self.see.height(sx, sy, r=0.12)
        if abs(top - self.level(k) - 0.70) > 0.04:          # column fallen: do not bring a Sky here any more
            self.stage[k] = 9
            self.log(f'column {k} failed (top {top:.2f}), giving up this cell')
            return
        self.log(f'placed Earth {k}')

    def do_sky(self, s, a):
        """One Sky block per trip: regripping the second block at 1.0 m makes the robot taller than 1200 mm (rule 11.7)."""
        self.log(f'taking Sky for {a}')
        path, w = self.sweep(s, 0.86, self.SITE[a][2])
        yield from self.reach_sky(s[0], s[1], P, n=1, path=path, reach=0.86, turn=self.TURN[a], lat0=0.022, vmax=3.0, amax=self.AM, fast=False, z=0.30 if len(s) > 2 and s[2] > 0.9 else 0.10, **w)
        if not self.held(SB / 2):
            self.log('missed Sky, retrying')
            yield from self.release(); yield from self.unhand()
            return
        self.see.took(s[0], s[1])
        yield from self.yield_l2(a)
        ax, ay, ya, ia = self.tower(a)
        if math.hypot(s[0] - TS[0], s[1] - TS[1]) < 0.25 and ia[0][1] > self.y + 0.20:
            # going north passes right in front of a column TR may have just put at TE: back straight out first, otherwise the Sky block / fingers knock off the column's upper block (loat8/08)
            ia = [(self.x + 0.20, self.y, P), *self.slow_turn(a, ia)]
        yield from self.place_sky(ax, ay, ya, 0.80, path=ia, reach=RS, sh=0.8 * self.SH[a], high=0.89, clear=0.075, over=0.03, late=9.0, wide=0.045, vmax=3.0, amax=self.AM, **self.SLOW)
        self.at = a; self.stage[a] = 2; self.see.placed(ax, ay)
        self.tell(a, 3)
        self.log(f'placed Sky {a}')
        yield from self.leave(ax, ay, ya, RS, 0.05)
        self.arm_later(z=0.24, x=0.12)              # lower the arm before going down a step (rule 11.7); low enough not to block the lidar's view of the ball on the Transfer

    def ease(self, k, a, b, v):
        """Move the target of finger k from a to b at speed v (m/s)."""
        t = self.t
        while self.t - t < abs(b - a) / v:
            setattr(self, k, a + math.copysign(v * (self.t - t), b - a))
            yield
        setattr(self, k, b)

    def do_ball(self, m):
        self.log('nhan Mustika')
        z, half = m[2] - 0.6 + 0.004, (0.16, 0.114) if self.m > 0 else (0.114, 0.16)      # the finger on TR's side opens narrowly: it is right next to TR's finger
        # the hand must already be open and at the right height before extending: standing at HOME is close enough that extending early makes a finger hit the ball
        ready = self.arm(z=z, x=0.12, half=half, tol=0.012)
        yield from self.par(self.go([*self.back(), self.pose_for(m[0], m[1], P, HR)], tol=0.007, ytol=0.012, vmax=3.0, amax=self.AM),
                            self.seq(ready, self.slide_in(m[0], m[1], P, z, half, lat0=0.010)))
        # LEFT finger (stiff, 3 nubs) in place first, then the right finger (force controlled): if the right finger touches first it pushes the loose ball 5 cm in the cradle and TR 1 cm,
        # the ball is then held only at the edge and flies out when BR turns (match or, red: right finger 0.081 instead of 0.105)
        # close SLOWLY: at 0.6 m/s the nubs kick the ball 28 mm back and 45 mm up, it does not settle between the 3 nubs (measured with ball_trace.py) and slips out on the way
        self.loaded = True
        yield from self.ease('gl', half[0], RB + 0.012, 0.30)
        yield from self.ease('gl', RB + 0.012, RB - 0.001, 0.06)
        yield from self.until(lambda: self.j('left_finger_joint') < RB + 0.004, 0.4)
        yield from self.ease('gr', half[1], RB + 0.012, 0.30)
        yield from self.ease('gr', RB + 0.012, RB - 0.004, 0.06)
        yield from self.wait(0.12)
        ok = self.held(RB) and self.j('right_finger_joint') > RB + 0.0005       # stopped by the ball before the 0.095 target
        # only then press with full force: the bench tools/grip_bench.py (16 rounds each) shows a shallow press of 0-10 mm loses the ball 16/16, a full press keeps it 16/16
        self.gr = RB - 0.03
        yield from self.wait(0.10)
        if not ok:
            self.log('missed ball, retrying: fingers %.3f %.3f' % (self.j('left_finger_joint'), self.j('right_finger_joint')))
            yield from self.release(); yield from self.unhand()
            yield from self.go([self.HOME], tol=0.08, ytol=0.05, vmax=2.0, amax=self.AM)      # back off completely so TR can see that the ball is not held
            return
        # hold still until TR has opened its fingers and backed away
        yield from self.until(lambda: (self.see.mate() or (0, 9))[1] > TB[1] + 0.20, 8.0)
        self.log('received the Mustika, taking it to the centre pole')
        self.soft = (3.0, 2.5, 3.0, 3.0)            # carrying the ball: gentle body lift, arm lift and extension, any jerk makes the ball slip off the 4 nubs
        self.arm_later(z=0.42, x=0.16)
        yield from self.until(lambda: self.j('slide_joint') < 0.35, 0.8)
        (px, py), yaw, inb = self.SITE['PIL']
        p1 = self.pose_for(px, py, yaw, 0.61)
        # raise the arm only after the climb and extend only after raising: all three at once has dropped the ball
        yield from self.par(self.go([*inb, p1], tol=0.008, ytol=0.012, vmax=1.7, amax=1.6, alpha=4.0, wmax=2.4),
                            self.seq(self.until(lambda: self.x > -1.10, 9.0), self.arm(z=0.928, x=0.16, tol=0.010, vz=1.0)))
        yield from self.arm(z=0.928, x=0.61, tol=0.006, vx=0.8)
        self.at = 'PIL'
        # the ball drifts up to 4 cm in the hand while the robot turns and brakes: the lidar measures where it is in the hand and we compensate, releasing off-centre makes it roll off the cup
        t = self.t
        yield from self.until(lambda: self.see.in_hand(t + 0.15), 1.2)
        o = self.see.in_hand(t + 0.15)
        self.log('ball in hand off by %s' % ('(%+.0f %+.0f %+.0f) mm, fingers %.3f %.3f' % (*(1000 * q for q in o), self.j('left_finger_joint'), self.j('right_finger_joint')) if o else 'not seen'))
        dx, dy, dz = o or (0.0, 0.0, 0.0)
        self.sh = clamp(-dy, -0.02, 0.02) if abs(dy) > 0.006 else 0.0
        yield from self.arm(x=0.618 - clamp(dx, -0.06, 0.06), tol=0.004, vx=0.4)      # +8 mm: in 8 measurements the ball always sat 8-15 mm behind the pole centre
        yield from self.arm(z=0.862 - clamp(dz, -0.02, 0.03), tol=0.004, vz=0.5)
        yield from self.release(0.03, dwell=0.05)
        self.soft = None
        yield from self.arm(z=0.928, tol=0.03)
        yield from self.unhand()
        self.arm_later(z=0.42, x=0.12)              # lower the arm before going down a step: with the arm up the robot is up to 1.5 m tall (rule 11.7: 1.2 m)
        self.sh = 0.0
        self.log('released the Mustika on the pole')

    def tower(self, k):
        """Sky placing spot: aim at the real centre of the existing tower (at most 7 cm from the design position)."""
        (x, y), yaw, inb = self.SITE[k]
        q = self.see.at(x, y, r=0.2, still=0.0)
        if q and math.hypot(q[0] - x, q[1] - y) < 0.10:
            x, y = q[0], q[1]
        return x, y, yaw, inb

    def between(self, a, b, flip=False):
        T = {('L2S', 'L2N'): [(-0.60, -0.95, P), (-0.60, 0.95, P)],
             ('L2S2', 'L2N2'): [(0.60, -0.95, 0.0), (0.60, 0.95, 0.0)],
             ('L2S', 'L2S2'): [(-0.32, -0.92, P), (0.32, -0.92, 0.0)],          # reverse in the open space between the two towers
             ('L2N', 'L2N2'): [(-0.32, 0.92, P), (0.32, 0.92, 0.0)],
             ('L1S', 'L1N'): [(-2.20, -2.2, P), (-2.20, 2.2, P)],
             ('L1S', 'C_S'): [(-2.15, -1.8, P), (-1.95, -2.28, U), (-1.35, -2.6, 0.0)],
             ('L1N', 'C_N'): [(-2.15, 1.8, P), (-1.95, 2.28, D), (-1.35, 2.6, 0.0)],
             ('C_S', 'C_N'): [(-0.75, -2.55, 0.0), (-1.9, -2.2, 0.0), (-2.30, -1.7, 0.0), (-2.30, 1.7, 0.0), (-1.9, 2.2, 0.0), (-0.75, 2.55, 0.0)]}
        if flip:                                            # going to flip a Sky: stand 0.86 m from the tower, no need to pass close to it sideways
            T['L2S', 'L2N'] = [(-0.60, -0.50, P), (-0.60, 0.50, P)]
            T['L2S2', 'L2N2'] = [(0.60, -0.50, 0.0), (0.60, 0.50, 0.0)]
        T.update({(q, p): list(reversed(v)) for (p, q), v in T.items()})
        if (a, b) in T:
            return T[a, b]
        if a and b and a[:2] == b[:2] == 'L2':              # diagonal corner: passes the neighbouring tower
            m = {'L2S': 'L2N', 'L2N': 'L2S', 'L2S2': 'L2N2', 'L2N2': 'L2S2'}[a]
            return [*T[a, m], *T[m, b]]
        return [*reversed(self.SITE[a][2]), *self.SITE[b][2]]
