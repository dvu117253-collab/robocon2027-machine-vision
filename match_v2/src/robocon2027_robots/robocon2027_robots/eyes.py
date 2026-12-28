"""Eyes: answers the strategy's question 'what is here' with the results of perceive_node (lidar + camera). Same interface as percept.Truth."""
import json
import math
from std_msgs.msg import String


class Eyes:
    def __init__(self, node):
        self.n, self.c, self.rb, self.hand, self.t = node, {}, {}, None, -1.0
        self.two = False
        self.jk = []
        self.hb, self.emp = None, 0
        self.b, self.nb = None, 0       # Mustika ball; number of times the lidar clearly saw the ball pole without the ball
        self.sus, self.nr = {}, {}      # towers the opponent BR just stood next to (it may have flipped the Sky): last time; time it started standing there
        self.fh, self.fa = [], None     # opponent BR track: [(t, x, y)] of the last 0.4 s; (x, y, t) where it started standing still
        self.gone = {}                  # cells we just took a block from: time of pick-up
        self.own = {}                   # towers where we placed the Sky ourselves (we know our colour is up)
        node.create_subscription(String, f'/{node.robot}/percept', self.cb, 5)

    def cb(self, m):
        d = json.loads(m.data)
        self.t, self.c, self.hand, self.hd = d['t'], d['cells'], d['hand'], d.get('hd', '')
        self.rb, self.two = d['robots'], d['duel']
        self.jk = d.get('junk', [])
        self.b, self.nb, self.hb = d.get('ball'), d.get('noball', 0), d.get('hb')
        self.emp = d.get('emp', 0)
        q = self.rb.get('foeBR')
        if q and (not self.fh or q[3] > self.fh[-1][0]):
            self.fh = [h for h in self.fh if h[0] > q[3] - 0.45] + [(q[3], q[0], q[1])]
            if self.fa is None or math.hypot(q[0] - self.fa[0], q[1] - self.fa[1]) > 0.30:
                self.fa = (q[0], q[1], q[3])
            for k, c in self.c.items():
                if k[0] in 'LC':
                    if math.hypot(q[0] - c[1], q[1] - c[2]) > 0.95:
                        self.nr.pop(k, None)
                    elif q[3] - self.nr.setdefault(k, q[3]) > 2.5:      # flipping a block takes 4-5 s
                        self.sus[k] = q[3]
        for k, t in list(self.gone.items()):                # block just lifted, lidar still occluded: treat as empty until clearly seen again
            if self.c[k][7] > t + 0.5:
                del self.gone[k]
            else:
                self.c[k][0], self.c[k][5] = 0, 0.0
        self.n.lidar_fix(d['t'], d['x'], d['C'])

    def ready(self):
        return self.t > 0

    # ---- placing blocks: remember the centre until it is seen again ----
    def cell(self, x, y, r=0.3):
        """Name of the cell nearest to (x, y) (own team frame)."""
        L = [(math.hypot(self.n.m * q[1] - x, q[2] - y), k) for k, q in self.c.items()]
        q = min(L, default=None)
        return q[1] if q and q[0] < r else None

    def fresh(self, x, y, t):
        """The lidar has clearly seen this cell since time t."""
        k = self.cell(x, y)
        return k is None or self.c[k][7] > t

    def skew(self, x, y):
        """How far the Sky block in the storage is rotated (rad, -45..45 degrees, own frame) from the field axes."""
        for k, q in self._full(x, y, 0.10):
            if k[0] == 'K':
                a = self.n.m * q[3]
                return (a + math.pi / 4) % (math.pi / 2) - math.pi / 4
        return 0.0

    def held(self, t):
        """How far (m, + = outward) the held block is from the disc centre, measured by lidar since time t; None if not measured yet."""
        return self.hand[0] - self.n.trim if self.hand and self.hand[1] >= 8 and self.t >= t else None       # the lidar measures from the HAND centre; n.trim: the offset at gripping, already handled by the controller

    def lean(self):
        """How far the held column leans forward (rad)."""
        return self.hand[2] if self.hand and len(self.hand) > 2 and self.hand[1] >= 25 else 0.0

    def tell(self, x, y):
        k = self.cell(x, y); q = self.c.get(k)
        return f'{k} full {q[0]} ({q[1]:.3f} {q[2]:.3f}) top {q[4]:.2f} unknown {q[5]:.2f}, last clearly seen {self.n.t - q[7]:.1f} s ago' if q else '?'

    # ---- giao dien chung ----
    def _full(self, x, y, r):
        return [(k, q) for k, q in self.c.items() if q[0] and abs(self.n.m * q[1] - x) < r and abs(q[2] - y) < r]

    def at(self, x, y, r=0.12, still=0.12, zmin=0.0):
        L = [(math.hypot(self.n.m * q[1] - x, q[2] - y), q) for k, q in self._full(x, y, r) if q[4] > zmin]
        if not L:
            return None
        q = min(L, key=lambda a: a[0])[1]
        if still > 0.05 and self.n.t - q[6] < still:
            return None
        return self.n.m * q[1], q[2], q[4]

    def near(self, x, y, z, r=0.12):
        L = [(math.hypot(self.n.m * q[1] - x, q[2] - y), q) for k, q in self._full(x, y, r) if q[4] - 0.45 < z < q[4] + 0.03]
        if L:
            d, q = min(L, key=lambda a: a[0])
            if d < r:
                return self.n.m * q[1], q[2], z
        if self.hand:                                       # block being held in the hand
            a = 0.10 + self.n.j('slide_joint') - self.n.trim + self.hand[0]
            p = (self.n.x + a * math.cos(self.n.yaw), self.n.y + a * math.sin(self.n.yaw), z)
            if math.hypot(p[0] - x, p[1] - y) < r:
                return p
        return None

    def sky_near(self, x, y):
        L = [(math.hypot(self.n.m * q[1] - x, q[2] - y), k, round(self.n.m * q[1], 2), round(q[2], 2), q[4]) for k, q in self.c.items() if q[0] and k[0] == 'K']
        return min(L, default=None)

    def clear(self, x, y, r=0.22):
        return not any((q[0] or q[5] > 0.0) and abs(self.n.m * q[1] - x) < r and abs(q[2] - y) < r for k, q in self.c.items() if k[0] in 'TLC')

    def height(self, x, y, r=0.28):
        return max([(q[4] if q[0] else q[5]) for k, q in self.c.items() if k[0] in 'TLC' and abs(self.n.m * q[1] - x) < r and abs(q[2] - y) < r], default=0.0)

    def sky(self, x, y, t):
        """True centre of the Sky block on top of the tower at (x, y), measured by lidar since time t; None if not measured yet."""
        q = self.c.get(self.cell(x, y))
        return (self.n.m * q[11][0], q[11][1]) if q and len(q) > 11 and q[11] and q[11][4] >= t else None

    def color_up(self, x, y, r=0.2):
        for k, q in self._full(x, y, r):
            if k[0] in 'LC' and q[4] > (1.7 if k[1] == '2' else 1.4):
                o, s = self.own.get(k, -1.0), self.sus.get(k, -1.0)
                if q[8] and q[9] > max(o, s):
                    return int(q[8] * self.n.m)
                return 1 if o > s else 0
        return None

    def color_seen(self, x, y, r=0.2):
        """(colour, time the camera read it) of this tower; whether we ever placed a Sky here."""
        for k, q in self._full(x, y, r):
            if k[0] in 'LC' and q[8]:
                return int(q[8] * self.n.m), q[9], k in self.own
        return 0, -1.0, self.cell(x, y) in self.own

    def took(self, x, y):
        k = self.cell(x, y)
        if k:
            self.gone[k] = self.n.t
            self.c[k][0], self.c[k][5] = 0, 0.0

    def placed(self, x, y):
        """We just placed a Sky (our colour up) on this tower."""
        k = self.cell(x, y)
        if k:
            self.own[k] = self.n.t + 0.5

    def red(self, x, y):
        """Direction of OUR colour half of the Sky block in the storage (read by the camera), None if not read yet."""
        for k, q in self._full(x, y, 0.10):
            if k[0] == 'K' and q[10]:
                return q[10][0], q[10][1] * self.n.m         # blue: mirror x and swap the colours
        return None

    def duel(self):
        """The match has two teams (the opponent was seen in the start area on the other side)."""
        return self.two or bool(self.rb.get('foeTR') or self.rb.get('foeBR'))

    def foe(self, role):
        q = self.rb.get('foe' + role)
        return (self.n.m * q[0], q[1], q[2]) if q else None

    def junk(self):
        """Object lying still on L1/L2 that belongs to no cell: dropped block, fallen tower."""
        q = self.rb.get('foeBR')
        return [(self.n.m * a, b) for a, b in self.jk if not q or math.hypot(a - q[0], b - q[1]) > 0.4]

    def foe_idle(self):
        """How long (s) the opponent BR has stood in one place, counting only while visible."""
        q = self.rb.get('foeBR')
        return q[3] - self.fa[2] if q and self.fa else 0.0

    def foe_age(self):
        q = self.rb.get('foeBR')
        return self.n.t - q[3] if q else 99.0

    def foe_vel(self):
        if len(self.fh) < 3 or self.fh[-1][0] - self.fh[0][0] < 0.15:
            return 0.0, 0.0
        a, b = self.fh[0], self.fh[-1]
        return self.n.m * (b[1] - a[1]) / (b[0] - a[0]), (b[2] - a[2]) / (b[0] - a[0])

    def mate(self):
        q = self.rb.get('mate')
        return (self.n.m * q[0], q[1], q[2]) if q else None

    def loose(self, still=0.6):
        q = self.c.get('TS')
        if q and q[0] and abs(q[4] - 0.8) < 0.02 and self.n.t - q[6] >= still:
            return self.n.m * q[1], q[2], q[4]
        return None

    def ball(self, still=0.25):
        """Mustika ball (x, y, z) if visible (and still for longer than still)."""
        q = self.b
        if not q or self.n.t - q[4] > 0.45 or still > 0.05 and self.n.t - q[5] < still:
            return None
        return self.n.m * q[0], q[1], q[2]

    def in_hand(self, since):
        """BR: offset of the held ball from the hand centre (forward, left, up) from a scan after since, or None."""
        h = self.hb
        return (h[0], self.n.m * h[1], h[2]) if h and h[3] > since else None

    def no_ball(self):
        """The lidar clearly saw the ball pole several times without the ball: the other team has taken it."""
        return self.nb >= 5
