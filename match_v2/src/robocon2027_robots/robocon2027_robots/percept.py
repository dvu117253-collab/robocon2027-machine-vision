"""Looks at the blocks around the robot. Common API: at(x, y, r) -> (cx, cy, z_top) if a block stands still there, None if empty.
Truth: true positions from Gazebo (percept:=gazebo, for comparison only). By default the robots use eyes.Eyes (lidar + camera) with the same functions."""
import math
from .field import sky_blocks

OWN = {f'cube_sky_{q["idx"]:02d}': q['own'] for q in sky_blocks().values()}

class Truth:
    def __init__(self, node, blocks):
        self.n, self.b, self.h = node, blocks, {}
    def ready(self):
        return bool(self.b.p)
    def fresh(self, x, y, t):
        return True
    def took(self, x, y):
        pass
    def placed(self, x, y):
        pass
    def red(self, x, y):
        return None
    def _still(self, name, p):
        t = self.n.t
        q = self.h.get(name)
        if q is None or math.dist(q[1], p[:3]) > 0.004:
            self.h[name] = (t, p[:3])
            return 0.0
        return t - q[0]
    def at(self, x, y, r=0.12, still=0.12, zmin=0.0):
        L = []
        for k, p in list(self.b.p.items()):
            if not k.startswith('cube_'):
                continue
            px = self.n.m * p[0]
            if abs(px - x) < r and abs(p[1] - y) < r and p[2] > zmin:
                if self._still(k, p) < still:
                    return None
                h = 0.10 if 'sky' in k or '_s' in k else 0.175
                L.append((px, p[1], p[2] + h))
        if not L:
            return None
        lo = min(L, key=lambda q: q[2])             # a wide search area may include a stray block: take only the stack standing on the lowest block
        L = [q for q in L if math.hypot(q[0] - lo[0], q[1] - lo[1]) < 0.13]
        n = len(L)                                  # stacked blocks may be misaligned: aim at the middle
        return sum(q[0] for q in L) / n, sum(q[1] for q in L) / n, max(q[2] for q in L)
    def near(self, x, y, z, r=0.12):
        """Centre of the block nearest to (x, y, z) within radius r (including the block in the hand), None if there is none."""
        L = [(math.dist((self.n.m * p[0], p[1], p[2]), (x, y, z)), self.n.m * p[0], p[1], p[2]) for k, p in list(self.b.p.items()) if k.startswith('cube_')]
        q = min(L, default=None)
        return q[1:] if q and q[0] < r else None

    def tell(self, x, y):
        return f'({x:.2f} {y:.2f}) blocks left: {not self.clear(x, y)}'

    def sky_near(self, x, y):
        """Where the Sky block nearest to (x, y) is (for logging)."""
        L = [(math.hypot(self.n.m * p[0] - x, p[1] - y), k[5:], round(self.n.m * p[0], 2), round(p[1], 2), round(p[2], 2)) for k, p in list(self.b.p.items()) if 'sky' in k]
        return min(L, default=None)

    def clear(self, x, y, r=0.22):
        """No block left (including moving ones) in the square with half side r."""
        return not any(k.startswith('cube_') and abs(self.n.m * p[0] - x) < r and abs(p[1] - y) < r and p[2] > 0.5 for k, p in list(self.b.p.items()))

    def height(self, x, y, r=0.28):
        """Highest top of the blocks in the square with half side r (0 = empty). Used to know whether someone has built on a cell."""
        L = [p[2] + (0.10 if 'sky' in k else 0.175) for k, p in list(self.b.p.items())
             if k.startswith('cube_') and p[2] > 0.5 and abs(self.n.m * p[0] - x) < r and abs(p[1] - y) < r]
        return max(L, default=0.0)

    def color_up(self, x, y, r=0.2):
        """Upper colour of the Sky block on top of the tower: +1 ours, -1 the opponent's, 0 unclear, None no Sky."""
        for k, p in list(self.b.p.items()):
            if 'sky' in k and p[2] > 1.2 and abs(self.n.m * p[0] - x) < r and abs(p[1] - y) < r:
                v = self.n.m * self.b.axis(k, (*OWN[k], 0))[2]
                return 1 if v > 0.9 else -1 if v < -0.9 else 0
        return None

    def duel(self):
        return self.foe('TR') is not None or self.foe('BR') is not None

    def foe(self, role):
        """Opponent robot position (role 'TR' / 'BR') in our own frame, None if not visible."""
        me = 'blue' if self.n.robot.endswith('blue') else 'red'
        p = self.b.p.get(f'robot_{role}_' + ('red' if me == 'blue' else 'blue'))
        return (self.n.m * p[0], p[1], p[2]) if p else None

    def loose(self, still=0.6):
        """A stray Sky block on the Transfer (fallen from a pair), not a pair waiting at TS."""
        for k, p in list(self.b.p.items()):
            if 'sky' in k and -3.95 < self.n.m * p[0] < -3.05 and -1.75 < p[1] < -0.85 and 0.66 < p[2] < 0.74 and self._still(k, p) >= still:
                if not any(j != k and 'sky' in j and math.hypot(q[0] - p[0], q[1] - p[1]) < 0.17 and q[2] > p[2] + 0.1 for j, q in list(self.b.p.items())):
                    return self.n.m * p[0], p[1], p[2] + 0.1      # no block lying (or being held) above it
        return None

    def ball(self, still=0.25):
        """Mustika ball (x, y, z) if it stands still, None if moving / not visible."""
        for k, p in list(self.b.p.items()):
            if k.startswith('mustika'):
                return (self.n.m * p[0], p[1], p[2]) if self._still(k, p) >= still else None
        return None

    b, emp = None, 9
    def in_hand(self, since):
        return 0.0, 0.0, 0.0

    def no_ball(self):
        return False

    def mate(self):
        """Teammate robot position (seen, not communicated)."""
        me = self.n.robot
        p = self.b.p.get(me.replace('_TR_', '_BR_') if '_TR_' in me else me.replace('_BR_', '_TR_'))
        return (self.n.m * p[0], p[1], p[2]) if p else None
