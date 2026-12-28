"""Nhin khoi quanh robot. API chung: at(x, y, r) -> (cx, cy, z_dinh) neu co khoi dung yen, None neu trong.
Truth: lay toa do that tu Gazebo (percept:=gazebo, chi de so sanh). Mac dinh robot dung eyes.Eyes (lidar + camera), cung cac ham nay."""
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
        lo = min(L, key=lambda q: q[2])             # vung tim rong co the lan khoi le: chi lay chong tren khoi thap nhat
        L = [q for q in L if math.hypot(q[0] - lo[0], q[1] - lo[1]) < 0.13]
        n = len(L)                                  # chong khoi co the lech nhau: ngam vao giua
        return sum(q[0] for q in L) / n, sum(q[1] for q in L) / n, max(q[2] for q in L)
    def near(self, x, y, z, r=0.12):
        """Tam khoi gan diem (x, y, z) nhat trong ban kinh r (ke ca khoi dang nam trong tay), None neu khong co."""
        L = [(math.dist((self.n.m * p[0], p[1], p[2]), (x, y, z)), self.n.m * p[0], p[1], p[2]) for k, p in list(self.b.p.items()) if k.startswith('cube_')]
        q = min(L, default=None)
        return q[1:] if q and q[0] < r else None

    def tell(self, x, y):
        return f'({x:.2f} {y:.2f}) con khoi: {not self.clear(x, y)}'

    def sky_near(self, x, y):
        """Khoi Sky gan (x, y) nhat dang o dau (de ghi nhat ky)."""
        L = [(math.hypot(self.n.m * p[0] - x, p[1] - y), k[5:], round(self.n.m * p[0], 2), round(p[1], 2), round(p[2], 2)) for k, p in list(self.b.p.items()) if 'sky' in k]
        return min(L, default=None)

    def clear(self, x, y, r=0.22):
        """Khong con khoi nao (ke ca dang di chuyen) trong o vuong nua canh r."""
        return not any(k.startswith('cube_') and abs(self.n.m * p[0] - x) < r and abs(p[1] - y) < r and p[2] > 0.5 for k, p in list(self.b.p.items()))

    def height(self, x, y, r=0.28):
        """Noc cao nhat cua dong khoi trong o vuong nua canh r (0 = trong). Dung de biet o xay da co ai dat chua."""
        L = [p[2] + (0.10 if 'sky' in k else 0.175) for k, p in list(self.b.p.items())
             if k.startswith('cube_') and p[2] > 0.5 and abs(self.n.m * p[0] - x) < r and abs(p[1] - y) < r]
        return max(L, default=0.0)

    def color_up(self, x, y, r=0.2):
        """Mau ngua len cua khoi Sky tren dinh thap: +1 mau minh, -1 mau doi thu, 0 khong ro, None khong co Sky."""
        for k, p in list(self.b.p.items()):
            if 'sky' in k and p[2] > 1.2 and abs(self.n.m * p[0] - x) < r and abs(p[1] - y) < r:
                v = self.n.m * self.b.axis(k, (*OWN[k], 0))[2]
                return 1 if v > 0.9 else -1 if v < -0.9 else 0
        return None

    def duel(self):
        return self.foe('TR') is not None or self.foe('BR') is not None

    def foe(self, role):
        """Vi tri robot doi thu (role 'TR' / 'BR') trong he doi minh, None neu khong thay."""
        me = 'blue' if self.n.robot.endswith('blue') else 'red'
        p = self.b.p.get(f'robot_{role}_' + ('red' if me == 'blue' else 'blue'))
        return (self.n.m * p[0], p[1], p[2]) if p else None

    def loose(self, still=0.6):
        """Khoi Sky le nam tren Transfer (roi khoi cap), khong phai cap dang cho o TS."""
        for k, p in list(self.b.p.items()):
            if 'sky' in k and -3.95 < self.n.m * p[0] < -3.05 and -1.75 < p[1] < -0.85 and 0.66 < p[2] < 0.74 and self._still(k, p) >= still:
                if not any(j != k and 'sky' in j and math.hypot(q[0] - p[0], q[1] - p[1]) < 0.17 and q[2] > p[2] + 0.1 for j, q in list(self.b.p.items())):
                    return self.n.m * p[0], p[1], p[2] + 0.1      # khong co khoi nao nam (hay dang duoc giu) phia tren
        return None

    def ball(self, still=0.25):
        """Bong Mustika (x, y, z) neu dang dung yen, None neu dang chuyen dong / khong thay."""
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
        """Vi tri robot dong doi (nhin thay, khong phai lien lac)."""
        me = self.n.robot
        p = self.b.p.get(me.replace('_TR_', '_BR_') if '_TR_' in me else me.replace('_BR_', '_TR_'))
        return (self.n.m * p[0], p[1], p[2]) if p else None
