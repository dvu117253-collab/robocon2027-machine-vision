"""Eyes: tra loi cau hoi 'cho nay co gi' cua chien thuat bang ket qua cua perceive_node (lidar + camera). Cung giao dien voi percept.Truth."""
import json
import math
from std_msgs.msg import String


class Eyes:
    def __init__(self, node):
        self.n, self.c, self.rb, self.hand, self.t = node, {}, {}, None, -1.0
        self.two = False
        self.jk = []
        self.hb, self.emp = None, 0
        self.b, self.nb = None, 0       # bong Mustika; so lan lidar nhin ro tru bong ma khong thay bong
        self.sus, self.nr = {}, {}      # thap ma BR doi thu vua dung canh (co the da lat Sky): luc cuoi; luc no bat dau dung canh
        self.fh, self.fa = [], None     # vet cua BR doi thu: [(t, x, y)] 0.4 s gan nhat; (x, y, t) cho no bat dau dung yen
        self.gone = {}                  # o minh vua lay khoi di: luc lay
        self.own = {}                   # thap ma chinh minh dat Sky (biet chac mau minh dang ngua)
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
                    elif q[3] - self.nr.setdefault(k, q[3]) > 2.5:      # lat mot khoi mat 4-5 s
                        self.sus[k] = q[3]
        for k, t in list(self.gone.items()):                # vua nhac khoi di, lidar con bi che: coi la trong cho toi khi nhin lai ro
            if self.c[k][7] > t + 0.5:
                del self.gone[k]
            else:
                self.c[k][0], self.c[k][5] = 0, 0.0
        self.n.lidar_fix(d['t'], d['x'], d['C'])

    def ready(self):
        return self.t > 0

    # ---- dat khoi: nho tam cho toi khi nhin thay lai ----
    def cell(self, x, y, r=0.3):
        """Ten o gan (x, y) (he doi minh) nhat."""
        L = [(math.hypot(self.n.m * q[1] - x, q[2] - y), k) for k, q in self.c.items()]
        q = min(L, default=None)
        return q[1] if q and q[0] < r else None

    def fresh(self, x, y, t):
        """Lidar da nhin ro o nay ke tu luc t."""
        k = self.cell(x, y)
        return k is None or self.c[k][7] > t

    def skew(self, x, y):
        """Khoi Sky o kho dang xoay lech bao nhieu (rad, -45..45 do, he doi minh) so voi truc san."""
        for k, q in self._full(x, y, 0.10):
            if k[0] == 'K':
                a = self.n.m * q[3]
                return (a + math.pi / 4) % (math.pi / 2) - math.pi / 4
        return 0.0

    def held(self, t):
        """Khoi dang kep lech bao nhieu (m, + la ra xa) so voi tam dia, do bang lidar ke tu luc t; None neu chua do duoc."""
        return self.hand[0] - self.n.trim if self.hand and self.hand[1] >= 8 and self.t >= t else None       # lidar do tu tam TAY; n.trim: do lech luc kep, bo dieu khien da tinh roi

    def lean(self):
        """Cot dang kep nghieng ra truoc bao nhieu (rad)."""
        return self.hand[2] if self.hand and len(self.hand) > 2 and self.hand[1] >= 25 else 0.0

    def tell(self, x, y):
        k = self.cell(x, y); q = self.c.get(k)
        return f'{k} day {q[0]} ({q[1]:.3f} {q[2]:.3f}) noc {q[4]:.2f} vat la {q[5]:.2f}, nhin ro cach day {self.n.t - q[7]:.1f} s' if q else '?'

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
        if self.hand:                                       # khoi dang kep trong tay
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
        """Tam that cua khoi Sky tren dinh thap o (x, y), do bang lidar ke tu luc t; None neu chua do duoc."""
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
        """(mau, luc camera doc duoc) cua thap nay; minh da tung dat Sky o day chua."""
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
        """Minh vua dat Sky (mau minh ngua len) o thap nay."""
        k = self.cell(x, y)
        if k:
            self.own[k] = self.n.t + 0.5

    def red(self, x, y):
        """Huong nua mau DOI MINH cua khoi Sky trong kho (camera doc), None neu chua doc duoc."""
        for k, q in self._full(x, y, 0.10):
            if k[0] == 'K' and q[10]:
                return q[10][0], q[10][1] * self.n.m         # xanh: guong x va doi mau
        return None

    def duel(self):
        """Tran co hai doi (da thay doi thu o vung xuat phat ben kia)."""
        return self.two or bool(self.rb.get('foeTR') or self.rb.get('foeBR'))

    def foe(self, role):
        q = self.rb.get('foe' + role)
        return (self.n.m * q[0], q[1], q[2]) if q else None

    def junk(self):
        """Vat nam yen tren L1/L2 khong thuoc o nao: khoi roi, thap do."""
        q = self.rb.get('foeBR')
        return [(self.n.m * a, b) for a, b in self.jk if not q or math.hypot(a - q[0], b - q[1]) > 0.4]

    def foe_idle(self):
        """BR doi thu da dung yen mot cho bao lau (s), chi tinh luc nhin thay."""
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
        """Bong Mustika (x, y, z) neu dang nhin thay (va da dung yen lau hon still)."""
        q = self.b
        if not q or self.n.t - q[4] > 0.45 or still > 0.05 and self.n.t - q[5] < still:
            return None
        return self.n.m * q[0], q[1], q[2]

    def in_hand(self, since):
        """BR: bong dang kep lech tam tay bao nhieu (truoc, trai, len) theo lan quet sau luc since, hoac None."""
        h = self.hb
        return (h[0], self.n.m * h[1], h[2]) if h and h[3] > since else None

    def no_ball(self):
        """Lidar nhin ro tru bong nhieu lan ma khong thay bong: doi kia da lay mat."""
        return self.nb >= 5
