"""Chien thuat TR va BR. Toa do trong he do; doi xanh dung phep guong (RobotCore tu doi dau)."""
import json
import math
import os
from std_msgs.msg import String
from .moves import Skills, FORK_X, FORK_UP, OPEN_E, ZE, MPC
from .core import clamp
from .field import wrap, sky_blocks, earth_col, SPOTS, EB, SB

P, U, D = math.pi, math.pi / 2, -math.pi / 2
TE = (-3.38, -1.02)          # noi TR dat cot Earth tren Transfer (tu ramp)
TS = (-3.46, -1.475)         # noi TR dat cap Sky (tu cau thang)
TL = 0.09                    # nghieng xe 5 do khi dat sat mep L1: banh khong cham go ma khoi van vao trong o
RF = 0.80                    # tam voi khi lat Sky tren dinh thap: con du 6 cm de vuon toi khoi nam lech
RS = 0.61                    # tam voi khi dat Sky len thap (banh truoc cach thap 6 cm)
XT = -3.46                   # lan chay thang xuyen Transfer
TX = (-3.46, -1.69)          # cap Sky thua: sat mep nam Transfer, sau hang cot trong
# Bon cho xep cot Earth thua tren Transfer (tam cot, dich ngang ngon): hang trong truoc, hang ngoai sau
# Tim xe = tam cot - dich ngang: -3.34 (khong tho sang L1) va -3.64 (banh cach mep ramp 7 cm)
# (hang trong khong duoc lui qua -1.385: cap Sky thua dat o TX chi con ho 30 mm, ho 15 mm la xo do cot)
STORE = [(-3.275, -1.385, 0.065), (-3.705, -1.385, -0.065), (-3.275, -1.00, 0.065), (-3.705, -1.00, -0.065)]


HB = (-3.29, -1.61)          # diem trao bong Mustika tren Transfer (vision.HB phai giong)
BZ = 0.558                   # bong lot xuong mieng tru: tam bong o do cao nay
HY, HT = D + 0.52, 0.48      # TR len han mat phang Transfer (-3.53, -1.19) roi xoay cheo 30 do, bong truoc xe 0.48: tam ngon TR ho ngon phia bac cua BR 2 cm, num nia ho 12 mm (dung thang thi cham nhau, bong vang)
HR = 0.75                    # BR dung cach bong bao xa khi kep: x = -2.54 (gan hon -2.61 la banh leo len go L1); khac han cho cho HOME (lech 0.49 m) de TR khong nham
TB = (HB[0] - HT * math.cos(HY), HB[1] - HT * math.sin(HY))      # TR dung o day khi trao
HZ = 0.36                    # do cao tam bong khi trao (so voi san Transfer)
RB = 0.0990                  # nua be rong kep bong: 3 num moi ben om vao mat cau ban kinh 0.105


class Base(Skills):
    tstart = 0.0
    score = None
    remain = staticmethod(lambda: 999.0)             # con bao nhieu giay (robot_node dat)

    def listen(self):
        """Bang diem cua ban to chuc: noi duy nhat robot biet minh da duoc phep lay Mustika."""
        self.create_subscription(String, '/competition/scoreboard', self._score, 5)
        self.report = self.create_publisher(String, f'/competition/{self.robot}/placed_block', 10)

    def _score(self, m):
        try:
            self.score = json.loads(m.data)
            self.t_score = self.t
        except ValueError:
            pass

    def mandate(self):
        if os.environ.get('FORCE'):                 # chi de do rieng khau bong
            return True
        d, team = self.score or {}, self.robot.split('_')[-1]
        if 'mandate' in d:                          # trong tai do toa do that (robocon2027_robots/referee.py)
            return bool(d['mandate'].get(team))
        ids = d.get(f'robot_BR_{team}', {}).get('blocks', [])      # competition_manager cua thay: danh sach khoi BR bao cao
        full = [k for k in {q.split(':')[0] for q in ids} if all(f'{k}:{i}' in ids for i in (1, 2, 3))]
        return len(full) >= 2 and any(k.startswith(('L2', 'C_')) for k in full)

    def say(self, s):
        print('[%6.2f] %s %s (lo %d)' % (self.t - self.tstart, self.robot[6:], s, self.miss), flush=True)


SKYN = os.environ.get('SKYN', '1') == '1'        # chuyen Sky rut ngan (xem moves.py)
NHANH = os.environ.get('NHANH', '1') == '1'      # vua phanh vua kep cot Earth; NHANH=0: dung han roi moi kep (de so sanh)
VT, AT, AM_S = 3.0, 4.5, 4.0      # TR di lay hang: van toc, gia toc, gia toc luc toi san Sky. Da thu 3.6 / 5.2: nhanh them 0.2 s moi chuyen nhung quet chan ramp, xe nghieng > 25 do (mr, mb)
FLIP = os.environ.get('LAT') == '1'      # lat Sky cua doi thu: mac dinh KHONG (nguoi dung yeu cau: xep thap xong thi lay bong dat vao tru giua). LAT=1 chi de do lai khau lat


class TR(Base):
    """Mat dat: cot Earth va cap Sky -> Transfer. Vong lap Earth, Earth, Sky; moi vong di thang xuyen Transfer 2 lan."""
    # Lay het Earth truoc roi moi lay Sky: TR khong phai cho BR don Transfer moi lan doi ben (mo hinh lich: 152 s -> 132 s)
    PLAN = ['E40', 'E30', 'E20', 'E10', 'E00', 'E41', 'E31', 'E21', 'S3', 'S1', 'S2', 'S4']      # S3 truoc: don hang Sky sat xe, cac chuyen sau khong con gi de quet

    # co doi thu: 5 thap chac an truoc (2 o L2 nua minh, 1 o chung L1, 2 o L1 rieng), Sky lay o nua san minh truoc de khoi vuong TR ben kia.
    # Phan sau chi chay duoc khi BR con don Transfer, tuc la con o trong de xay
    DUEL = ['E40', 'E30', 'S3', 'E20', 'E10', 'S1', 'E00', 'S6', 'E41', 'E31', 'S2', 'E21', 'S7']

    def __init__(self, name, team, see, plan=None):
        super().__init__(name, team)
        self.see, self.K = see, sky_blocks()
        self.plan_ = plan or self.PLAN
        self.spare = ['E11', 'E01']              # hai cot Earth du: bu khi mot cot bi do khoi Transfer
        self.owe = False                         # con no qua bong Mustika
        self.short = 0                           # so khoi Sky bi thieu trong cac cap da giao
        self.side = None                         # None: xuat phat; 'N': tren ramp; 'S': tren cau thang

    def run(self):
        yield from self.until(lambda: self.t0 is not None, 1e9)
        todo, done = list(self.plan_), []
        while todo:
            if self.plan_ is self.PLAN and self.see.duel():      # luc xuat phat BR dung chan mat: chay ra hanh lang moi thay doi thu (hai viec dau cua hai ke hoach giong nhau)
                self.plan_ = self.DUEL
                todo = [q for q in self.DUEL if q not in done]
                self.say('co doi thu: doi sang ke hoach hai doi')
            if self.see.duel() and len([k for k in done if k[0] == 'E']) >= 5:      # da giao du 5 cot cho 5 thap: xem BR con can nua khong
                if self.side == 'N' and self.see.at(*TE, r=0.21):                    # cot cu con do: khoan di lay them, keo cam cot dung cho mai
                    self.stop()
                    yield from self.until(lambda: self.full() or self.see.clear(*TE), 10.0)
                if self.full():
                    yield from self.finish(done)
                    return
            q = todo.pop(0)
            done.append(q)
            self.say(f'bat dau {q}')
            if q[0] == 'S':
                yield from self.sky(int(q[1]))
            elif q[0] == 'E':
                if (yield from self.earth(int(q[1]), int(q[2]))) is False:
                    if self.spare:
                        todo.insert(0, self.spare.pop(0))
                    self.say(f'bo cot {q}' + (f', lay bu {todo[0]}' if todo else ''))
                    continue
                yield from self.until(lambda: self.see.fresh(*TE, self.t_put + 0.08), 0.8)
                if self.see.height(*TE, r=0.12) < 1.2 and self.spare:       # BR chua the lay cot di som the nay: cot da do
                    todo.insert(0, self.spare.pop(0))
                    self.say(f'cot vua dat bi do, lay bu {todo[0]}')
            elif q == 'M' or self.owe:
                yield from self.ball()
            if self.owe and self.mandate():            # luc dau chua duoc phep lay bong: lay bu ngay khi co lenh
                yield from self.ball()
        if self.short > 0 and not self.see.duel():  # mot cap chi co mot khoi (khoi kia truot): lay bu khoi du, neu khong thi thieu mot thap (s7 do)
            self.say('thieu mot khoi Sky: lay bu')
            yield from self.sky(10)
        self.stop()
        self.say('XONG KE HOACH')
        yield from self.finish(done)

    def finish(self, done):
        """Da giao du khoi cho moi thap: lay bong Mustika trao cho BR, xong moi don hop thua."""
        if 'M' not in done and self.remain() > 30.0 and not os.environ.get('BO_BONG'):
            done.append('M')
            yield from self.ball()
            if self.loaded:                         # bong con tren tay (BR khong nhan duoc): dung yen giu, khong lam viec khac
                self.stop()
                return
            self.fork = 0.0
        yield from self.extras(done)

    def full(self):
        """BR khong con o nao de xay: ca 8 o (2 o rieng + 6 o chung) deu da co cot. O chua nhin thay thi coi la con trong."""
        return all(self.see.height(*p[:2]) > 0 for p in SPOTS.values())

    def extras(self, done):
        """Cot thua: BR khong dung nua, nhung moi khoi dua len Transfer van duoc 5 diem (luat 8.1). Xep vao bon goc Transfer."""
        cols = [q for q in ('E41', 'E31', 'E21', 'E11', 'E01') if q not in done]
        slots = list(STORE)
        self.say('khong con o trong: dua cot thua len Transfer ' + ' '.join(cols))
        if self.side == 'N' and self.see.at(*TE, r=0.21):         # cot truoc con nam o cho dat chinh: dep vao trong lay cho
            yield from self.tidy(slots.pop(0))
        if self.side == 'S' and self.see.at(*TE, r=0.21):
            self.stop()
            return
        while cols and slots and self.remain() > 11.0:
            q = cols.pop(0)
            done.append(q)
            self.say(f'bat dau {q} (thua)')
            if (yield from self.earth(int(q[1]), int(q[2]), slots[0])) is not False:
                slots.pop(0)
        i, need = (9, 19.0) if self.see.duel() else (8, 24.0)      # hai doi: con hai khoi Sky o cot giua, moi doi mot khoi (do hang duoi, xanh hang tren) nen khong tranh nhau
        if self.remain() > need:
            self.say(f'bat dau S{i} (thua)')
            yield from self.sky(i)
        self.stop()
        self.say('XONG VIEC')

    def tidy(self, slot):
        self.say('dep cot o cho dat chinh vao trong')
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
        self.say('da xep cot thua')

    def free(self):
        # vua dat xong ma lidar chua kip nhin lai cho do: coi nhu con do (MPC: xe lui ngay nen nhin tre hon; da tong vao cap Sky vua dat, m3 xanh)
        if self.put_at and self.t - self.t_put < 3.0 and not self.see.fresh(*self.put_at, self.t_put + 0.08):
            return False
        return self.see.clear(*TE) and self.see.clear(*TS)

    def mate_far(self, d=2.6):
        """BR (nhin thay, khong lien lac) dang o xa Transfer: con hon ~4 s nua moi don xong."""
        q = self.see.mate()
        return q is None or math.hypot(q[0] - TE[0], q[1] - TE[1]) > d

    def pass_gate(self):
        """Cho BR don sach Transfer (va rut tay ve) roi moi di xuyen qua."""
        if not self.free():
            self.stop()
            yield from self.until(self.free, 6.0)
            if not self.free():
                self.say('cho Transfer: ' + self.see.tell(*TE) + ' | ' + self.see.tell(*TS))
                yield from self.until(self.free, 999.0)
            yield from self.wait(0.08 if MPC else 0.22 if NHANH else 0.35)

    # ---- cot Earth ----
    def earth(self, ix, iy, slot=None):
        x, y = earth_col(ix, iy)
        q = self.see.at(x, y, r=0.2, still=0.0)             # cot co the da bi quet lech vai cm: ngam theo cho that
        if q:
            x, y = q[0], q[1]
        if self.side is None:                       # tu o xuat phat len phia bac theo hanh lang tay
            path = [(-4.70, -4.0, 0.5), (-4.70, 2.9, U)]
        elif self.side == 'S' and not self.free() and self.mate_far():      # BR con lau moi don Transfer: lui xuong cau thang, vong hanh lang tay
            self.say('cong con ban, di vong')
            self.arm_later(z=0.24, x=0.12)
            path = [(XT, -3.22, U), (-3.9, -3.85, U), (-4.70, -3.6, U), (-4.70, 2.9, U)]
        elif self.side == 'S':                      # di thang tu cau thang qua Transfer xuong ramp
            yield from self.pass_gate()
            path = [(XT, 1.6, U)]
        else:
            path = [(-3.36, 1.6, D)]
        n = self.side == 'N'
        lane = self.y > 3.2 and self.x > -3.0       # dang o hanh lang bac (vua hut bong): di doc hanh lang, cat goc la dam vao mep L1 (r2 xanh ket 5 s)
        # cot trong goc kho: quay mat len bac thi than xe cham rao tay (xe chi toi duoc x = -5.16), nen vao tu phia dong nhu hang truoc, dung cach rao bac 5 cm va dich hai ngon bu lai
        west, sh = iy == 0 or ix == 0, -0.05 if iy and ix == 0 else 0.0
        if sh and any(self.see.at(*earth_col(k, j), r=0.2, still=0.0) for k in (0, 1, 2) for j in (0, 1) if (k, j) != (0, 1)):
            self.say(f'E{ix}{iy}: duong vao con cot khac, bo')
            return False
        if west:
            path = [(-2.9, 4.0, P), (x + 0.55, 4.2, P)] if lane else [*path, (-3.30, 3.3, -0.8 * P if n else 0.8 * P), (x + 0.55, 4.2, P)]
            yield from self.reach_col(x, y, P, path=path, reach=0.56, turn=0.5 * P, vmax=VT, amax=AT, sh=sh, fast=NHANH and not sh, way=-1.0)      # way: xe toi ve phia ben phai cua no
            back = [(max(x + 0.56, -3.25), 4.2, P), (-3.36, 3.2, D)]
        else:
            path = [(-2.9, 3.97, P), (x, 3.97, U)] if lane else [*path, (-3.36, 3.0, 0.0 if n else U), (x, 4.0, U)]
            beside = lambda k: 0 <= k <= 4 and self.see.at(*earth_col(k, iy), r=0.2, still=0.0) is not None
            dodge = 0.006 * (beside(ix - 1) - beside(ix + 1))      # ngon chi ho cot ben canh 5 mm: ngam lech ve phia trong (sb xanh: day cot ke ben di 8 cm)
            yield from self.reach_col(x, y, U, path=path, reach=0.60, half=0.194, dodge=dodge, turn=P, lat0=0.005, yaw0=0.010, vmax=VT, amax=AT)      # khe giua hai cot chi 60 mm: ngon phai vao that thang
            back = [(x, 4.1, U), (min(x, -3.62), 3.5, P), (-3.38, 2.7, D - 0.25), (-3.36, 2.1, D)]      # con thieu 0.25 rad roi moi xoay not: xoay mot mach la qua da 0.2-0.4 rad, cot dap goc L1 (-3, 3) (nr roi hop)
        for k in range(3):                          # ngon vuong cot (nhin lech ngang) hoac kep hut: lui ra, ngam lai theo cho vua nhin thay
            if self.held(EB / 2) and self.firm():
                break
            if self.held(EB / 2):                   # dang cam lech: ha xuong lai roi moi mo ngon, khong tha roi
                self.say('kep khong chac (%.3f %.3f)' % (self.j('right_finger_joint'), self.j('right_upper_joint')))
                yield from self.arm(z=ZE, tol=0.006)
                yield from self.release(0.018)
            self.say(f'ket luc lay cot E{ix}{iy}, lui ra ngam lai')
            yaw = P if west else U
            c, s = math.cos(yaw), math.sin(yaw)
            yield from self.arm(x=0.12, half=OPEN_E if west else 0.194, wait=False)
            yield from self.go([(self.x - 0.35 * c, self.y - 0.35 * s, yaw)], tol=0.03, ytol=0.03, vmax=0.8)
            t = self.t
            yield from self.until(lambda: self.see.fresh(x, y, t + 0.2), 0.8)
            q = self.see.at(x, y, r=0.25, still=0.0)
            if k == 2 or not q:                     # chiu: bo cot nay, lay cot du
                yield from self.go([*back, (-3.36, 0.75 + 0.6, D)], tol=0.10, ytol=0.10, vmax=3.0, amax=4.5)
                self.side = 'N'
                return False
            x, y = q[0], q[1]
            yield from self.reach_col(x, y, yaw, reach=0.56 if west else 0.60, half=OPEN_E if west else 0.194, vmax=1.5, sh=sh)
        self.side = 'N'
        self.sh = 0.0                               # cot goc: dua hai ngon ve giua xe ngay khi da nhac, khong doi toi luc dat
        if slot is not None:                        # vao dung lan ngay tu chan ramp, khong doi lan tren doc
            xl = slot[0] - slot[2]
            back = [*back[:-1], (xl, 3.40, D), (xl, 2.95, D)]      # thang lan va dung huong truoc khi banh cham ramp: lech la mot ben banh roi khoi mep ramp
        if west:                                    # rut cot thang ra truoc roi moi di ngang: num nia do bong o dau ngon dang sat cot ke tiep
            yield from self.arm(z=0.17 + 0.15, x=0.515, wait=False)
            if not NHANH or sh:                     # nia bong da gap xuong: dau ngon khong con tho qua cot, khoi cho
                yield from self.wait(0.10)
        gate = lambda: self.see.clear(*TE) or slot is not None and slot is not STORE[0]
        if slot is STORE[0]:
            gate = self.free
        yield from self.par(self.go([*back, (-3.36 if slot is None else xl, 0.75, D)], tol=0.06, ytol=0.05, vend=1.2, vmax=3.0 if slot is None else 2.2, amax=4.5), self.arm(z=0.17 + 0.15, x=0.515, tol=0.03))
        if not gate():                              # cho tren ramp neu BR chua lay cot truoc
            self.stop(); yield from self.until(gate, 0.8)
            side, said = self.m, False              # cot dang om che mat lidar (gan ben phai xe o ca hai doi): xoay sang trai mot chut de nhin thay Transfer
            if not gate():
                yield from self.go([(-3.42, 0.80, D + 0.32 * side)], tol=0.04, ytol=0.05)
            t = self.t
            while not gate():                       # dang tren doc, tay cam cot: da nhin thay Transfer thi dung im ma cho, di chuyen lat vat lien tuc la lat xe
                self.stop()
                yield from self.until(gate, 3.0)
                if gate():
                    break
                if not said:
                    said = True
                    self.say('cho Transfer: ' + self.see.tell(*TE))
                    if hasattr(self.see, 'fresh') and not self.see.fresh(*TE, t):      # quay ben nay khong nhin thay Transfer: thu ben kia, mot lan thoi
                        yield from self.go([(-3.42, 0.80, D - 0.32 * side)], tol=0.04, ytol=0.05)
            if abs(self.yaw - D) > 0.08:            # dang xoay cheo de nhin: xoay thang lai TRUOC khi leo mep Transfer, leo cheo la banh truot khoi mep, lat xe (loat7/07)
                yield from self.go([(-3.38 if slot is None else xl, 0.85, D)], tol=0.03, ytol=0.05)
        if slot is not None:
            yield from self.put(slot, [])
            return
        yield from self.put_turn(*TE, D, carry=0.15, vmax=3.0, reach=0.54) if MPC else self.place_col(*TE, D, carry=0.15, vmax=3.0, back=0, reach=0.54)      # cot truot lui toi 45 mm luc leo ramp: dat xa hon chut de chan cot khong cham mui xe
        # lui xe va rut tay ngay: ngon BR vao lay cot se khong cham tay TR
        yield from self.par(self.go([(TE[0], TE[1] + 0.515 + 0.27, D)], tol=0.05, vend=0.8), self.seq(self.wait(0.12), self.arm(z=0.24, x=0.12, wait=False)))
        self.say('da dat cot Earth')

    # ---- bong Mustika ----
    def ball(self, patience=20.0):
        """Lay bong tren tru o hanh lang bac, mang ve Transfer trao tan tay BR. Tra True neu da trao."""
        self.say('di lay bong Mustika')
        if self.y > 3.2:                            # dang o hanh lang bac san roi
            path = []
        elif self.side is None:                     # tu o xuat phat (chi khi thu rieng)
            path = [(-4.70, -4.0, 0.5), (-4.70, 2.7, U), (-4.2, 3.5, 0.6), (-1.9, 3.95, 0.0)]
        elif self.side == 'S' and not self.free() and self.mate_far():      # BR con lau moi don Transfer: vong hanh lang tay
            self.arm_later(z=0.24, x=0.12)
            path = [(XT, -3.22, U), (-3.9, -3.85, U), (-4.70, -3.6, U), (-4.70, 2.7, U), (-4.2, 3.5, 0.6), (-1.9, 3.95, 0.0)]
        elif self.side == 'S':
            yield from self.pass_gate()
            path = [(XT, 1.6, U), (-3.48, 2.9, U), (-3.55, 3.62, 0.8), (-1.9, 3.95, 0.0)]      # xoay cach goc L1 (-3, 3) hon 0.5 m
        else:
            path = [(-3.36, 1.6, D), (-3.42, 2.9, D), (-3.55, 3.62, -0.8), (-1.9, 3.95, 0.0)]
        self.side = 'N'
        bx, by = 0.0, 4.25
        out = (-1.12, by, 0.0)                      # cho ngoai o 1x1 m quanh tru (FAQ 6h: chua co lenh thi khong duoc vao)
        yield from self.par(self.go([*path, out], tol=0.03, ytol=0.03, vmax=3.0, amax=4.5), self.arm(z=0.36, x=0.12, half=0.13, tol=0.02))
        self.fork = -math.pi / 2                    # mo nia
        self.stop()
        if not self.mandate():
            self.say('cho lenh lay Mustika')
            yield from self.until(self.mandate, patience)
            if not self.mandate():
                self.say('chua co lenh lay bong, bo')
                return False
        for k in range(3):
            yield from self.until(lambda: self.see.ball(still=0.15) or self.see.no_ball(), 2.5)
            b = self.see.ball(still=0.0)
            if b is None or b[2] > BZ + 0.05:
                self.say('khong con bong tren tru')
                return False
            t = self.t
            while self.rival():                     # TR doi thu da vao truoc: dung ngoai, khong tranh
                self.stop(); yield
                if self.t - t > 8.0 or self.see.no_ball():
                    self.say('doi thu lay bong truoc')
                    return False
            bx, by = b[0], b[1]
            if (yield from self.watch(self.ball_scoop(bx, by, 0.0, b[2], 0.10, amax=4.0), lambda: self.x < -0.88 and self.rival())):
                self.say('doi thu toi gan bong, lui ra')
                yield from self.par(self.go([out], tol=0.05, vmax=1.0), self.arm(x=0.12, half=0.13, wait=False))
                continue
            t = self.t
            got = lambda: self.see.b and self.see.b[4] > t and (self.see.ball(still=0.0) or (0, 0, 0))[2] > BZ + 0.05
            yield from self.until(got, 0.8)
            if got():
                break
            self.say('do bong hut, lam lai')
            self.loaded, self.soft = False, None
            yield from self.arm(half=0.14, timeout=0.5)
            yield from self.par(self.go([out], tol=0.04, vmax=1.0), self.arm(z=0.36, x=0.12, half=0.13, wait=False))
        else:
            return False
        self.say('da lay Mustika')
        yield from self.par(self.go([(-1.7, 3.95, 0.0), (-2.9, 3.95, 0.0), (-3.72, 3.66, -0.9), (-3.50, 3.0, D, 1.5), (-3.50, 0.9, D)], tol=0.06, ytol=0.05, vend=0.8, vmax=1.9, amax=1.6, alpha=3.5, wmax=2.0),
                            self.seq(self.until(lambda: self.x < -1.1, 4.0), self.arm(z=0.30, x=0.20, tol=0.03, vx=0.35, vz=0.35, timeout=4.0)))      # tay khung 0.6 m/s la du hat bong ra khoi 4 num
        if self.see.ball(still=0.0) is None:
            yield from self.until(lambda: self.see.ball(still=0.0), 0.5)
            if self.see.ball(still=0.0) is None:
                self.say('roi mat bong doc duong')
                self.loaded, self.soft = False, None
                return False
        if not self.free():                         # BR con khoi chua lay o Transfer: dung yen tren ramp cho
            self.stop(); yield from self.until(self.free, 25.0)
        me = self.pose_for(*HB, HY, HT)
        yield from self.go([(-3.52, -0.05, D, 1.1), (me[0], me[1], D)], tol=0.02, ytol=0.03, vmax=1.3, amax=1.8)
        yield from self.par(self.go([me], tol=0.008, ytol=0.012, vmax=0.8, amax=1.5, alpha=5.0, wmax=1.5),
                            self.seq(self.arm(z=HZ - FORK_UP, x=HT - FORK_X, tol=0.006, vx=0.35, vz=0.35, timeout=4.0)))
        self.say('cho BR nhan bong')
        yield from self.until(lambda: self.see.ball(still=0.15), 0.5)
        a = self.see.ball(still=0.0)                # do cao bong luc con nam tren nia, chua bi tay BR che
        # chi nhin (khong lien lac): BR da dung yen truoc mat du lau -> ngon BR da kep bong
        seen, last, said, left, near = [None], [None], [self.t], [self.t], [None]
        # tay TR va qua bong che gan het BR: chi con thay suon phia nam, tam cum diem lui ve y = -2.00 (gd: cho mai khong buong). Dung o HOME thi y = -1.12, khong lan duoc
        here = lambda q: -0.45 < q[1] - HB[1] < 0.17
        che = os.environ.get('CHE_BR') == '1'       # chi de thu: gia lam loi do cua tran gd (chi thay suon phia nam cua BR)
        def taken():
            q = self.see.mate()
            if che and q and abs(q[1] - HB[1]) < 0.17:
                q = (q[0] - 0.4, q[1] - 0.39)
            if self.t - said[0] > 2.0:
                said[0] = self.t
                self.say('cho BR: thay BR o %s, xe lech %.0f mm, bong %s' % (q and '(%.2f %.2f)' % tuple(q[:2]), 1000 * math.hypot(self.x - me[0], self.y - me[1]), 'con' if self.see.ball(still=0.0) else 'khuat (nhin xuyen %d)' % self.see.emp))
            if q and here(q):
                near[0] = near[0] or self.t
            elif near[0] and self.t - near[0] < 1.5:
                near[0] = None                          # BR chi luot qua, chua kip kep
            # BR tu mang bong di: phai tung dung o cho nhan, da di xa, va lidar NHIN XUYEN qua cho bong (khong thay bong thoi thi chua du: ngon minh hay che bong)
            # hoac BR da len toi canh tru giua (chi mang bong moi toi do)
            pil = q and -1.9 < q[0] < -0.4 and abs(q[1]) < 0.5
            if not near[0] or self.see.ball(still=0.0) or q is None or here(q) or abs(q[1] - HB[1]) < 0.30 or self.see.emp < 3 and not pil:
                left[0] = self.t
            # BR kep bong dung o y = -1.61 (vuon tay ra thi cum diem lidar keo ve phia tay: x tu -2.2 toi -3.2), nen chi phan biet theo y, con lai de buoc thu ha nia quyet dinh; o cho cho (HOME, y = -1.12) la CHUA kep
            if q is None or not -3.40 < q[0] < -2.05 or not here(q) or last[0] and math.dist(q[:2], last[0]) > 0.14:
                seen[0], last[0] = None, q and tuple(q[:2])
            elif seen[0] is None:
                seen[0] = self.t
            # tay BR hay che kin bong: khi do doi lau hon (BR kep hut thi lui ra ngay, dung yen 2.6 s la da giu duoc)
            return seen[0] is not None and self.t - seen[0] > (0.8 if self.see.ball(still=0.0) else 2.6) and math.hypot(self.x - me[0], self.y - me[1]) < 0.05
        ok, t0 = False, self.t
        while not ok and (self.remain() > 12.0 or self.t - t0 < 8.0):
            yield from self.until(lambda: taken() or self.t - left[0] > 1.0, max(1.0, min(20.0, self.remain() - 12.0)))
            if self.t - left[0] > 1.0:              # nia trong, BR da di: no tu rut bong ra roi
                self.say('BR da mang bong di')
                ok = True
                break
            if not taken():
                continue
            # thu that: ha nia 3 cm. Bong khong tut theo -> BR dang giu; tut theo -> chua giu, nang len cho tiep
            a = a or self.see.ball(still=0.0)
            yield from self.arm(z=HZ - FORK_UP - 0.03, tol=0.005, vz=0.3, timeout=0.8)
            t = self.t
            yield from self.until(lambda: self.see.b and self.see.b[4] > t + 0.12, 0.6)
            b = self.see.ball(still=0.0)
            ok = a[2] - b[2] < 0.013 if a and b else seen[0] is not None and self.t - seen[0] > 2.6
            self.say('BR nhin thay o (%.2f %.2f), ha nia 30 mm bong tut %s mm: %s' % (*(self.see.mate() or (0, 0))[:2], '%.0f' % (1000 * (a[2] - b[2])) if a and b else '?', 'BR da giu' if ok else 'chua giu'))
            if not ok:
                yield from self.arm(z=HZ - FORK_UP, tol=0.006, vz=0.3, timeout=0.8)
                if a and b:
                    seen[0] = None
        if not ok:
            self.say('BR khong toi nhan bong')
            return False                            # khong tha: bong roi la mat luot (luat 6.2)
        self.loaded, self.soft = False, None
        yield from self.arm(half=0.125, timeout=0.5)
        yield from self.arm(x=0.12, tol=0.05, timeout=1.0)          # rut tay cho nia ra khoi bong roi moi di: xoay luc nia con om la hat bong
        yield from self.go([(-3.52, me[1] + 0.05, D), (-3.50, -0.28, D)], tol=0.05, ytol=0.05, vend=0.5, vmax=2.0)
        self.fork = 0.0
        self.arm_later(z=0.24, x=0.12)
        self.say('da trao Mustika')
        return True

    def rival(self):
        """TR doi thu dang o tru bong, gan bong hon minh (bang nhau thi do truoc)."""
        q = self.see.foe('TR') if hasattr(self.see, 'foe') else None
        if q is None:
            return False
        a, b = math.hypot(q[0], q[1] - 4.25), math.hypot(self.x, self.y - 4.25)
        return a < 1.6 and (a < b - 0.12 or self.m < 0 and a < b + 0.12)

    # ---- cap Sky ----
    def sky(self, i):
        K = self.K
        want = {1: ((1, 1), (1, 3)), 2: ((2, 0), (2, 4)), 3: ((0, 4), (0, 2)), 4: ((0, 0), (3, 3)), 6: ((0, 0),), 7: ((3, 3),), 8: ((4, 2), (4, 4)), 9: ((2, 0) if self.m > 0 else (2, 4),), 10: ((3, 1),)}[i]          # 10: khoi du duy nhat co mau quay doc theo tay (lat duoc)
        gone = [q for q in want if self.see.at(K[q]['x'], K[q]['y'], r=0.14, still=0.0) is None]
        if gone:
            self.say(f'S{i}: khoi Sky da bi lay mat, bo chuyen: ' + ' '.join(f'{q}->{self.see.sky_near(K[q]["x"], K[q]["y"])}' for q in gone))
            return
        if self.side is None:                       # nhuong BR ra truoc roi moi chay sat tuong nam
            yield from self.wait(0.35)
            via = [(-3.4, -5.12, 0.0)]
        elif self.side == 'N' and (i in (8, 9) or not self.free() and self.mate_far()):      # BR con lau moi don Transfer: lui xuong ramp, vong hanh lang tay
            via = [(-3.42, 2.75, D), (-4.70, 2.55, D), (-4.70, -4.0, -0.5)]
            self.say('di vong hanh lang tay')
        elif self.side == 'N':
            yield from self.pass_gate()
            via = [(XT, -1.6, D), (XT, -3.35, D)]
        else:                                       # lui xuong cau thang: tay phai thu gon, vuon ra som thi ngon cham bac phia tren
            self.arm_later(z=0.24, x=0.12)
            yield from self.go([(XT, -3.22, U)], tol=0.08, ytol=0.08, vend=1.2, vmax=3.0)
            via = [(-3.30, -3.70, 0.8)]
        if i == 1 and os.environ.get('THIEU'):     # chi de thu: gia nhu cap nay truot mat mot khoi
            A = self.look(K[want[0]])
            yield from self.sky_grab(A['x'], A['y'], 0.0, 0.80, via=[*via, (-2.0, -4.3, 0.0)], vmax=VT, amax=AM_S)
            self.sh = 0.0
            yield from self.sky_flip(self._own(self.turned(A), 0.0), 0.40)
            yield from self.grip(SB / 2)
            out = [(-1.5, -4.05, 0.0)]
        elif i == 1:
            yield from self.sky_pair(K[1, 1], K[1, 3], 0.0, 0.78, nudge=(0.0, 0.008), pull=-0.010, via=[*via, (-2.0, -4.3, 0.0)], vmax=VT, amax=AM_S)
            out = [(-1.5, -4.05, 0.0)]
        elif i == 9:                               # khoi le thua: chi can dua len Transfer, khong can lat
            A = self.look(K[want[0]])
            yield from self.sky_grab(A['x'], A['y'], 0.0, 0.80, via=[*via, (-2.0, -4.3, 0.0)], vmax=VT, amax=AM_S)
            self.sh = 0.0
            yield from self.arm(z=0.40, tol=0.03)
            out = [(-1.5, -4.05, 0.0)]
        elif i == 8:                               # cap thua, sau khi het viec
            yield from self.sky_pair(K[4, 2], K[4, 4], 0.0, 0.78, nudge=(0.0, 0.008), via=[*via, (-2.0, -4.3, 0.0)], vmax=VT, amax=AM_S)
            out = [(-1.5, -4.05, 0.0)]
        elif i == 2:
            yield from self.sky_pair(K[2, 0], K[2, 4], 0.0, 0.86, nudge=(-0.012, -0.008), via=[*via, (-2.0, -4.3, 0.0)], vmax=VT, amax=AM_S)
            out = [(-1.5, -4.05, 0.0)]
        elif i == 3:                               # dung yen o khe giua khoi va go L1 (rong 0.75 m), chi truot tay
            via = [*via, (-2.7, -3.72, -1.0), (-1.9, -3.62, D), (-1.15, -3.42, D), (-0.8, -3.375, D)]      # xoay xong o ngoai khe roi moi truot ngang vao: hai ben chi ho 3 cm
            yield from self.sky_pair(K[0, 4], K[0, 2], D, 0.475, rb=0.86, nudge=(-0.012, -0.008), via=via, turn=P, square=False, vmax=VT, amax=AM_S)
            out = [(-0.9, -3.375, D), (-1.6, -3.6, -1.0)]
        elif i in (6, 7, 10):                  # mot khoi le
            A = self.look(K[want[0]])
            ya, vi = (D, (-2.0, -3.7, -0.8)) if i == 6 else (0.0, (-2.0, -4.3, 0.0))      # huong xe phai doc theo truc mau cua khoi moi lat duoc
            yield from self.sky_grab(A['x'], A['y'], ya, 0.80, via=[*via, vi], dmin=-0.01 if i == 6 else -0.17, vmax=VT, amax=AM_S)
            self.sh = 0.0
            yield from self.sky_flip(self._own(self.turned(A), ya), 0.40)
            out = [(-1.6, -4.05, 0.0)]
        else:
            yield from self.sky_pair(K[0, 0], K[3, 3], D, 0.80, yb=0.0, rb=0.86, rs=0.70, via=[*via, (-2.0, -3.7, -0.8)], viab=[(-0.9, -3.8, -0.8)], vias=[(-1.1, -4.3, 0.0)], vmax=VT, amax=AM_S)
            out = [(-1.5, -4.05, 0.0)]
        self.side = 'S'
        # moc (XT, -3.30): ve dung tim duong TRUOC bac dau tien, neu khong banh quet vach L1 (x = -3) va xe bi lat
        # vong xa goc L1 (-3,-3): cap Sky tho ra truoc se quet vao mep L1 neu re gap
        yield from self.par(self.go([*out, (-2.75, -3.98, 0.75), (XT - 0.05, -3.62, U)], tol=0.05, ytol=0.05, vend=1.0, vmax=3.0), self.seq(self.arm(x=0.47, tol=0.1), self.arm(z=0.34, x=0.47, tol=0.03)))
        if i in (8, 9):
            # xe dung han tren bac 0.45 (banh truoc chua len Transfer) nen moi do cao cong them 0.15
            yield from self.place_sky(*TX, U, 0.25, path=[(XT, -3.30, U), (XT, -2.75, U)], reach=0.56, high=0.49, late=0.32, wide=0.05, vmax=1.5)
            self.say('da xep Sky thua')
            yield from self.arm(z=0.45, tol=0.05)
            yield from self.arm(x=0.12, tol=0.05)
            return
        if not self.free():
            self.stop(); yield from self.until(self.free, 6.0)
            if not self.free():
                self.say('cho Transfer: ' + self.see.tell(*TE) + ' | ' + self.see.tell(*TS))
                # khoi Sky roi nam lac giua hai cho dat: khong ai don duoc, mien cho dat cap Sky trong la dat
                yield from self.until(lambda: self.free() or self.see.clear(*TS) and self.see.at(*TE, r=0.21, still=0.0) is None and self.see.height(*TE, r=0.12) < 0.85, 999.0)
        if i <= 4 and self.held(SB / 2) and self.j('right_upper_joint') < SB / 2 - 0.021:      # ngon tren khep het co: khoi tren khong co trong tay
            self.short += 1
            self.say('cap Sky chi co mot khoi (ngon tren %.3f)' % self.j('right_upper_joint'))
        self.soft = (6.5, 5.5, 5.0)                 # ha em: phanh tay 9 m/s2 lam khoi Sky le tut 9 mm va xoay 12 do roi roi (p2 xanh)
        if MPC:
            yield from self.put_turn(*TS, U, carry=0.24, hold=0.10, path=[(XT, -3.30, U), (XT, -2.6, U)], reach=0.47, late=0.32, sky=True)
        else:
            yield from self.place_sky(*TS, U, 0.10, path=[(XT, -3.30, U), (XT, -2.6, U)], reach=0.47, high=0.34, late=0.32, wide=0.05, quick=SKYN, clear=0.035 if SKYN else 0.05)       # chi ha tay khi da het bac thang: xe nguc/ngua lam khoi cham dau khung
        self.soft = None
        self.say('da dat cap Sky')
        yield from self.par(self.go([(XT, -2.13, U)], tol=0.04, ytol=0.05), self.arm(z=0.24, x=0.12, wait=False))      # lui xe, rut tay ra cho BR lay


class BR(Base):
    """Tren cao, hoan toan tu dong: xep thap."""
    ORDER = ['L2S', 'L2N', 'C_S', 'C_N', 'L1S', 'L1N', 'L2S2', 'L2N2']
    # thu tu len Sky (mo hinh lich): cap cuoi cung co the xa vi khi do khong con phai quay ve
    SKY = ['L1S', 'L1N', 'L2S', 'L2N', 'C_S', 'C_N', 'L2S2', 'L2N2']
    # moi vi tri: (tam dat, huong xe, duong tu HUB / HOME toi truoc diem dat)
    SITE = {
        'L2S':  ((-1.250, -1.235), -P + TL, [(-2.25, -0.16, P), (-0.80, -0.16, P), (-0.64, -0.70, P)]),
        'L2N':  ((-1.250, 1.235), P - TL, [(-2.25, -0.16, P), (-0.80, -0.14, P), (-0.62, 0.60, P)]),
        'L2S2': ((1.250, -1.235), -TL, [(-2.25, -0.16, P), (-0.80, -0.16, P), (-0.42, -0.62, P), (0.05, -0.74, D), (0.52, -0.74, 0.0)]),
        'L2N2': ((1.250, 1.235), TL, [(-2.25, -0.16, P), (-0.80, -0.10, P), (-0.42, 0.62, P), (0.05, 0.74, U), (0.52, 0.74, 0.0)]),
        'PIL':  ((0.0, 0.0), 0.0, [(-2.25, -0.12, 0.0), (-0.90, 0.0, 0.0)]),      # tru trung tam (Mustika)
        'L1S':  ((-2.71, -2.695), -P + TL, [(-2.28, -1.8, P)]),
        'L1N':  ((-2.71, 2.695), P - TL, [(-2.28, -0.6, P), (-2.17, 0.2, P), (-2.17, 1.9, P)]),
        'C_S':  ((0.0, -2.695), -TL, [(-2.15, -1.8, P), (-1.95, -2.28, U), (-1.35, -2.6, 0.0)]),
        'C_N':  ((0.0, 2.695), TL, [(-2.28, -0.6, P), (-2.15, 1.8, P), (-1.95, 2.28, D), (-1.35, 2.6, 0.0)]),
    }
    # dich ngang hai ngon de xe dung xa go chan L1 / mep L2 ma khoi van vao dung tam o
    SH = {'L1S': 0.07, 'L1N': -0.07, 'C_S': -0.07, 'C_N': 0.07, 'L2S': 0.05, 'L2N': -0.05, 'L2S2': -0.05, 'L2N2': 0.05}
    TURN = {k: (P if k in ('L2S2', 'L2N2', 'C_S', 'C_N') else 0.0) for k in SH}        # goc phai quay khi dang mang khoi
    AM = 2.7                                    # chan duoi cao khi len bac: gia toc vua phai de khong truot / lat
    SLOW = dict(alpha=8.0, wmax=4.0)            # quay em khi dang mang khoi: tong luc bam khong vuot ma sat
    HOME = (-2.42, -1.12, P)

    def __init__(self, name, team, see, order=None):
        super().__init__(name, team)
        self.see = see
        self.order = order or self.ORDER
        self.skyo = order or self.SKY
        self.stage = {k: 0 for k in self.order}
        self.calm = 0.0                             # chua di lat Sky truoc luc nay (vua phai nhuong duong)
        self.at = None                              # dang dung o vi tri nao (de tinh duong ve)
        self.wait0, self.waitl = None, -9.0         # bat dau / lan cuoi phai dung nhuong duong
        self.skip = {}                              # thap khong doc duoc mau: khong toi lai truoc luc nay
        if hasattr(see, 'foe_vel'):
            self.brake = self.avoid

    DEAD = 10.0                                     # doi thu dung yen lau hon the nay (lat, chet may): coi la vat can, khong cho no nua

    def dead(self):
        return hasattr(self.see, 'foe_idle') and self.see.foe_idle() > self.DEAD

    def lost(self):
        """Khong thay BR doi thu da lau: cho thay lan cuoi khong con dung de kieng nua (toi gan ma gap thi avoid() / danger() lo)."""
        return hasattr(self.see, 'foe_age') and self.see.foe_age() > 5.0

    def avoid(self, ux, uy):
        """Toc do toi da khi di theo huong (ux, uy) de khong dam BR doi thu dang thay truoc mat. Bi chan qua 4 s thi bo cham."""
        if self.see.foe_age() > 0.6:
            return 9.0
        q = self.see.foe('BR')
        dx, dy = q[0] - self.x, q[1] - self.y
        d = math.hypot(dx, dy) + 1e-6
        if d > 3.0 or (dx * ux + dy * uy) / d < 0.35 or abs(dx * uy - dy * ux) > 0.85:
            return 9.0
        vx, vy = self.see.foe_vel()
        near = clamp(-(vx * dx + vy * dy) / d, 0.0, 2.0)          # no dang lao lai gan
        gap = d - 1.05 - 0.4 * near
        v = math.sqrt(4.0 * gap) if gap > 0 else 0.0
        if v < 0.15:
            if self.wait0 is None or self.t - self.waitl > 1.0:
                self.wait0 = self.t
                self.log('dung nhuong duong: doi thu cach %.2f m' % d)
            self.waitl = self.t
            w = self.t - self.wait0
            return 0.3 if w > 4.0 and d > 0.85 or w > 8.0 else 0.0
        return v

    def way_ok(self, k):
        """Duong toi o k co cach xa doi thu nam chet va khoi roi vai khong."""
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
        """Duong tu cho dang dung ve HOME."""
        if self.at is None:
            return []
        w = list(reversed(self.SITE[self.at][2]))
        self.at = None
        return w

    def sweep(self, q, reach, inb):
        """Duong toi lay hang tren Transfer. Dang o xa thi vao doc mep tay L1 (ngang tay), kep luc xe quay dau (MPC): way = ben ma xe dang toi (+1: ben trai xe)."""
        path = self.back()
        y = path[-1][1] if path else self.y
        if not MPC or not NHANH or abs(y - q[1]) < 0.42 or math.hypot(q[0] - TE[0], q[1] - (TE[1] + TS[1]) / 2) > 0.45:
            return path, {}
        s = 1.0 if y > q[1] else -1.0
        away = (inb[0][1] - q[1]) * s > 0.2                     # lay xong quay lai phia vua toi: xe quay dau luon
        return [*path, (q[0] + reach, q[1] + 0.40 * s, P)], dict(way=s, vout=2.0 if away else 0.0)

    def homing(self):
        """Ve cho cho HOME; thay co hang moi tren Transfer thi thoi ve, di thang toi lay luon."""
        go = self.go([*self.back(), self.HOME], tol=0.08, ytol=0.05, vmax=3.0, amax=self.AM)
        hang = lambda: MPC and self.x < -2.10 and abs(self.y - TE[1]) > 0.50 and abs(wrap(self.yaw - P)) < 0.15 and (self.see.at(*TE, r=0.21, still=0.30) or self.see.at(*TS, still=0.25))
        yield from self.watch(go, hang)

    # ---------- chon viec ----------
    def level(self, k):
        return 0.9 if k.startswith('L2') else 0.6

    def stand(self, k, reach=0.61):
        (x, y), yaw, _ = self.SITE[k]
        return self.pose_for(x, y, yaw, reach)

    def foe_near(self, k, d=1.15):
        """BR doi thu dang o sat cho minh se dung (hoac sat o do) -> dung vao."""
        q = self.see.foe('BR')
        if q is None or q[2] < 0.45 or self.dead() or self.lost():         # nam chet: way_ok() lo
            return False
        px, py, _ = self.stand(k)
        (x, y), _, _ = self.SITE[k]
        return math.hypot(q[0] - px, q[1] - py) < d or math.hypot(q[0] - x, q[1] - y) < 0.95

    def free_site(self, but=None):
        """O xay tiep theo: theo thu tu uu tien, chua ai dat, doi thu khong dung do."""
        for k in self.order:
            if self.stage[k] == 0 and k != but and self.see.height(*self.SITE[k][0]) == 0.0 and not self.foe_near(k) and self.way_ok(k):
                return k
        return None

    def foe_on_l2(self, x0=-1.9):
        q = self.see.foe('BR')
        return q is not None and q[2] > 0.68 and abs(q[1]) < 1.9 and x0 < q[0] < 1.9 and not self.dead() and not self.lost()

    def yield_l2(self, k):
        """Doi thu dang o nua L2 cua minh (sang lat Sky): dung cho no di ra roi moi leo len."""
        mine = lambda: k.startswith('L2') and self.foe_on_l2() and self.see.foe('BR')[0] < 0.45
        if mine():
            self.stop(); self.log('nhuong duong tren L2')
            yield from self.until(lambda: not mine(), 8.0)

    def flip_target(self):
        """Thap doi thu (hoac thap minh vua bi lat) co the lat lai de lay diem: L2 truoc. Chi di khi doi thu khong o tren L2."""
        if not FLIP or self.see.foe('BR') is None or self.t < self.calm or self.foe_on_l2():
            return None
        near = {'L2S': ('L2N', 'L2S2', 'L2N2'), 'L2N': ('L2S', 'L2N2', 'L2S2'), 'L2S2': ('L2N2', 'L2S', 'L2N'), 'L2N2': ('L2S2', 'L2N', 'L2S')}.get(self.at, ('L2S', 'L2N', 'L2S2', 'L2N2'))
        for c in (-1, 0):                            # 0: thap da xong ma chua ro mau (chua tung nhin ro, hoac doi thu vua dung canh): toi noi doc lai roi moi lat
            for k in (*near, 'C_S', 'C_N'):          # 80 diem truoc 40 diem; dang o tren L2 thi lam thap ke ben truoc
                (x, y), _, _ = self.SITE[k]
                if self.stage[k] != 1 and self.see.height(x, y) > self.level(k) + 0.85 and self.see.color_up(x, y) == c and self.t > self.skip.get(k, 0.0) and not self.foe_near(k, 1.3) and self.way_ok(k) and self.remain() > self.cost(k):
                    return k
        return None

    def cost(self, k):
        """Lat Sky o k mat khoang bao nhieu giay (di + lat). Het gio ma con cam khoi thi khong duoc diem (luat 4.6.3): khong kip thi dung bat dau."""
        w = [(self.x, self.y), *[p[:2] for p in (self.between(self.at, k, flip=True) if self.at and self.at != k else self.SITE[k][2])], self.stand(k, RF)[:2]]
        return sum(math.dist(a, b) for a, b in zip(w, w[1:])) / 1.6 + 3.8

    def patrol(self, work):
        """Het viec: chay doc mep tay L1, mat (camera) quay ra san de doc mau cac thap va thay doi thu; co viec thi ve HOME ngay."""
        self.log('het viec: di tuan, nhin mau cac thap')
        lap = [(-2.30, -1.75, 0.0), (-2.30, -0.16, 0.0), (-2.30, 1.75, 0.0), (-2.30, -0.16, 0.0), (-2.30, -1.12, 0.0)]
        def tour():
            for p in lap:
                yield from self.go([p], tol=0.05, ytol=0.06, vmax=1.2, amax=1.5)
                yield from self.settle(0.5, 0.5)
        yield from self.watch(tour(), work)
        yield from self.go([self.HOME], tol=0.05, ytol=0.05, vmax=2.0, amax=2.5)

    def run(self):
        yield from self.until(lambda: self.t0 is not None, 1e9)
        # vao san: leo thang, qua cua Transfer, lui len L1
        yield from self.par(self.go([(-4.05, -4.65, 0.5), (-3.5, -3.85, U), (-3.5, -1.33, U), self.HOME], tol=0.05, ytol=0.04, vmax=3.0, amax=self.AM),
                            self.arm(z=0.24, x=0.12, half=0.245, wait=False))
        self.log('san sang tren L1')
        duel, mess, idle = False, self.t, self.t
        while True:
            if not duel and self.see.duel():        # co doi thu (dung o xuat phat BR chua thay, len san moi thay): gianh cac o chung truoc, o L1 rieng de sau; hai doi bat dau tu hai phia khac nhau
                duel = True
                c = ['C_S', 'C_N'] if self.m > 0 else ['C_N', 'C_S']
                self.order = self.skyo = ['L2S', 'L2N', 'L2S2', 'L2N2', c[0], 'L1S', 'L1N', c[1]]      # o chung danh cho doi thu de cuoi: hai BR cung mang cot toi do la day nhau
                self.log('co doi thu: doi thu tu xay')
            self.recheck()
            nxt = None if os.environ.get('FORCE') else self.free_site()
            need = sorted((k for k in self.skyo if self.stage[k] == 1), key=lambda k: not self.way_ok(k))      # xe doi thu nam chan thi de sau
            e = self.see.at(*TE, r=0.21, still=0.30)              # cho TR rut tay ra han
            if not e and nxt and self.t - idle > 3.0 and (self.see.mate() is None or math.hypot(self.see.mate()[0] - TE[0], self.see.mate()[1] - TE[1]) > 1.2):
                e = self.see.at(*TE, r=0.21, still=0.0)          # ranh 3 s, TR da di xa ma mat nhin van bao cot chua yen: cu lay (tung dung im het tran)
                if e:
                    self.log('cot tren Transfer bao chua yen, van lay')
            if not e and nxt and self.t - idle > 5.0 and (self.see.mate() is None or math.hypot(self.see.mate()[0] - TE[0], self.see.mate()[1] - TE[1]) > 0.70):
                e = self.see.at(*TE, r=0.21, still=0.0)          # TR dung cho ngay canh (0.8 m, tay da thu) ma cot bi xo nen khong bao gio 'yen': hai xe cho nhau toi het tran (loat9/10)
                if e:
                    self.log('cho lau, cot tren Transfer khong yen (bi xo), van lay')
            s = self.see.at(*TS, still=0.25)                    # cap Sky; dinh < 0.9 nghia la chi con mot khoi
            m = self.see.ball(still=0.45) if self.mandate() else None       # chua co lenh thi khong the co bong: thu trong tay TR la cot Earth
            f = None
            q = self.see.at(*TS, r=0.15, still=0.0)
            if s or not q or not need:
                mess = self.t
            elif self.t - mess > 3.0:   # Transfer co khoi suot 3 s ma do mai khong yen: cap Sky bi do, hai khoi nam sat nhau; lay khoi con dung
                self.log('Transfer lon xon (co khoi Sky roi canh ben), lay chong dang dung noc %.2f' % q[2])
                s = q
            mt = self.see.mate()
            if m and abs(m[0] - HB[0]) < 0.035 and abs(m[1] - HB[1]) < 0.035 and m[2] > 0.75 and mt and math.hypot(mt[0] - TB[0], mt[1] - TB[1]) < 0.30 and self.remain() > 10.0:
                yield from self.do_ball(m)
            elif s and (len(need) >= 2 or (need and (s[2] < 0.9 or nxt is None))):
                yield from self.do_sky(s, need[0])
            elif e and nxt:
                yield from self.do_earth(nxt)
            elif need and not s and self.see.at(*TX, still=0.40) and self.remain() > 11.0:      # cap Sky du phong cua TR
                yield from self.do_sky(self.see.at(*TX, still=0.0), need[0])
            elif need and self.see.loose():                     # khoi Sky le roi ra khoi cap
                yield from self.do_sky(self.see.loose(), need[0])
            elif self.flip_target():                            # dang ranh (Transfer khong co gi minh dung duoc)
                yield from self.do_flip(self.flip_target())
            elif self.at is not None:
                yield from self.homing()
            elif FLIP and self.see.foe('BR') is not None and self.t - idle > (1.5 if nxt is None and not need else 8.0):
                yield from self.patrol(lambda: self.flip_target() or (self.see.at(*TE, r=0.21, still=0.30) and nxt) or (need and self.see.at(*TS, still=0.25)))
                idle = self.t
                continue
            else:
                if nxt and self.t - idle > 6.0 and self.see.at(*TE, r=0.21, still=0.0):      # co cot tren Transfer ma van dung yen: ghi lai thay gi
                    self.log('RANH ma Transfer co cot: e %s s %s nxt %s can %s tang %s vat la %s' % (e, s, nxt, need, self.stage, self.see.junk() if hasattr(self.see, 'junk') else '-'))
                    idle = self.t
                w = TS[1] if NHANH and (len(need) >= 2 or need and nxt is None) else self.HOME[1]      # sap toi luot Sky: dung cho ngay truoc cho dat Sky
                if abs(self.y - w) > 0.15 and abs(self.x - self.HOME[0]) < (0.45 if MPC else 0.25):
                    yield from self.go([(self.HOME[0], w, P)], tol=0.04, ytol=0.04, vmax=2.0, amax=2.5)
                yield
                continue
            mess = idle = self.t

    def do_flip(self, k):
        """Sang thap doi thu lat Sky. Doi thu toi gan thi bo, lui ve (khong tranh cai, khong dam)."""
        self.log(f'lat Sky doi thu o {k}')
        x, y, yaw, inb = self.tower(k)
        px, py, _ = self.stand(k)
        old, start = self.at, (self.x, self.y, self.yaw)
        path = self.between(old, k, flip=True) if old else inb
        def danger():
            q = self.see.foe('BR')
            if q is None or self.dead():
                return False
            return math.hypot(q[0] - self.x, q[1] - self.y) < 1.35 or (self.foe_on_l2(-1.0) and math.hypot(q[0] - px, q[1] - py) < 1.6)
        if danger():                                # dang sat doi thu: khoan di, o nguyen cho (hoac ve HOME neu vong run() bao)
            self.calm = self.t + 1.0
            return
        self.at = None
        go = self.par(self.go([*path, self.pose_for(x, y, yaw, RF)], tol=0.02, ytol=0.015, vmax=2.6, amax=self.AM), self.arm(z=0.80, x=0.12, half=0.145, wait=False))
        if (yield from self.watch(go, danger)):
            self.log('doi thu toi gan, lui ve')
            self.calm = self.t + (4.0 if self.m > 0 else 7.0)
            w = [q for q in reversed(inb) if q[0] < self.x - 0.15]        # cac moc da di qua
            if old and not old.startswith('L2'):            # di tu o L1, chua ra khoi duong ve cua o cu: di not duong do (cat thang ve HOME la dam vao thap L2)
                pts, n = [start, *path], len(self.SITE[old][2])
                def off(i):                                  # khoang cach toi doan i -> i+1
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
                self.log(f'{k} ' + ('dang la mau minh, khong lat' if tc > t else 'khong doc duoc mau, bo qua'))
                if tc > t:
                    self.see.placed(x, y)
                self.skip[k] = self.t + (3.0 if tc > t else 12.0)
                yield from self.leave(x, y, yaw, RF, 0.05)
                return
        ok = yield from self.sky_turn(x, y, yaw, 0.80, reach=RF)
        yield from self.leave(x, y, yaw, RF, 0.05)
        if ok:
            self.see.placed(x, y)
        self.log(f'da lat {k}' if ok else f'hut khi lat {k}')

    def recheck(self):
        """O da ghi 'hong' ma cot van dung yen, du hai khoi: dung lai. Cot nghieng trong tay luc tha con lac hon 1 s, luc do lidar chua nhan ra (noc 0.00),
        bo luon thi thieu mot thap va du mot khoi Sky chan cho trao bong (loat10/04)."""
        for k, v in self.stage.items():
            if v == 9:
                (x, y), _, _ = self.SITE[k]
                q = self.see.at(x, y, r=0.10, still=0.6)
                if q and abs(q[2] - self.level(k) - 0.70) < 0.04:
                    self.stage[k] = 1                       # da bao trong tai luc dat
                    self.log(f'cot {k} van dung yen o ({q[0]:.3f} {q[1]:.3f}), dung tiep')

    def slow_turn(self, k, inb):
        """Mang hang len L2: re truoc bac o x = -2.25 luc chan da bat dau vuon. Do 163 lan: toc do ngang trung vi 1.0 m/s; lan 1.6 m/s truot qua 20 cm, xe chui, banh mac mep L2, lat (loat9/02)."""
        return [(*inb[0][:3], 1.1), *inb[1:]] if k.startswith('L2') else inb

    def do_earth(self, k):
        self.log(f'lay cot Earth cho {k}')
        (sx, sy), yaw, inb = self.SITE[k]
        q = self.see.at(*TE, r=0.21) or TE
        path, w = self.sweep(q, 0.825, inb)
        yield from self.reach_col(q[0], q[1], P, path=path, reach=0.825, turn=self.TURN[k], lat0=0.022, vmax=3.0, amax=self.AM, fast=NHANH, abrake=3.6, **w)
        if not self.held(EB / 2):
            self.log('hut cot Earth, thu lai')
            yield from self.release(); yield from self.unhand()
            return
        self.see.took(*TE)
        self.at = k
        inb = self.slow_turn(k, inb)
        yield from self.yield_l2(k)
        place = lambda path: self.place_col(sx, sy, yaw, path=path, back=0, carry=0.10, sh=self.SH[k], glide=MPC, vmax=3.0, amax=self.AM, **self.SLOW)
        if k.startswith('C_') and self.see.duel():       # o chung co the bi doi thu chiem trong luc dang cho cot toi: con o goc L1 thi con doi duoc
            here = (sx, sy)
            if (yield from self.watch(place(inb), lambda: self.x < -1.75 and (self.see.height(*here) > 0 or self.foe_near(k, 1.5)))):
                n = self.free_site(but=k)
                self.log(f'{k} da bi chiem, doi sang {n}')
                self.sh = 0.0
                if n:
                    k = n; self.at = k
                    (sx, sy), yaw, inb = self.SITE[k]
                    s = math.copysign(1.0, self.y)          # dang o goc L1: di doc mep tay, tranh bac phu cua L2 (x > -1.8, |y| < 0.5)
                    inb = [inb[-1]] if sy * s > 2.0 else [(-2.20, 1.7 * s, P), (-2.30, 0.6 * s, P), *inb]
                yield from place(inb)
        else:
            yield from place(inb)
        self.stage[k] = 1
        self.tell(k, 1, 2)
        yield from self.leave(sx, sy, yaw, 0.515)
        yield from self.until(lambda: self.see.fresh(sx, sy, self.t_put + 0.08), 0.8)
        top = self.see.height(sx, sy, r=0.12)
        if abs(top - self.level(k) - 0.70) > 0.04:          # cot do: dung mang Sky toi day nua
            self.stage[k] = 9
            self.log(f'cot {k} hong (noc {top:.2f}), bo o nay')
            return
        self.log(f'da dat Earth {k}')

    def do_sky(self, s, a):
        """Moi chuyen mot khoi Sky: kep lai khoi thu hai o cao 1.0 m thi robot vuot 1200 mm (luat 11.7)."""
        self.log(f'lay Sky cho {a}')
        path, w = self.sweep(s, 0.86, self.SITE[a][2])
        yield from self.reach_sky(s[0], s[1], P, n=1, path=path, reach=0.86, turn=self.TURN[a], lat0=0.022, vmax=3.0, amax=self.AM, fast=False, z=0.30 if len(s) > 2 and s[2] > 0.9 else 0.10, **w)
        if not self.held(SB / 2):
            self.log('hut Sky, thu lai')
            yield from self.release(); yield from self.unhand()
            return
        self.see.took(s[0], s[1])
        yield from self.yield_l2(a)
        ax, ay, ya, ia = self.tower(a)
        if math.hypot(s[0] - TS[0], s[1] - TS[1]) < 0.25 and ia[0][1] > self.y + 0.20:
            # di ve phia bac la di ngang truoc mat cot TR co the vua dat o TE: lui thang ra truoc, khong thi khoi Sky / ngon tay quet do khoi tren cua cot (loat8/08)
            ia = [(self.x + 0.20, self.y, P), *self.slow_turn(a, ia)]
        yield from self.place_sky(ax, ay, ya, 0.80, path=ia, reach=RS, sh=0.8 * self.SH[a], high=0.89, clear=0.075, over=0.03, late=9.0, wide=0.045, vmax=3.0, amax=self.AM, **self.SLOW)
        self.at = a; self.stage[a] = 2; self.see.placed(ax, ay)
        self.tell(a, 3)
        self.log(f'da dat Sky {a}')
        yield from self.leave(ax, ay, ya, RS, 0.05)
        self.arm_later(z=0.24, x=0.12)              # ha tay truoc khi xuong bac (luat 11.7); thap han de khong che lidar nhin bong o Transfer

    def ease(self, k, a, b, v):
        """Dua dich ngon tay k tu a toi b voi toc do v (m/s)."""
        t = self.t
        while self.t - t < abs(b - a) / v:
            setattr(self, k, a + math.copysign(v * (self.t - t), b - a))
            yield
        setattr(self, k, b)

    def do_ball(self, m):
        self.log('nhan Mustika')
        z, half = m[2] - 0.6 + 0.004, (0.16, 0.114) if self.m > 0 else (0.114, 0.16)      # ngon phia TR mo hep: ngay canh ngon TR
        # tay phai mo san va len dung do cao roi moi vuon: dung o HOME da du gan, vuon som la ngon huc vao bong
        ready = self.arm(z=z, x=0.12, half=half, tol=0.012)
        yield from self.par(self.go([*self.back(), self.pose_for(m[0], m[1], P, HR)], tol=0.007, ytol=0.012, vmax=3.0, amax=self.AM),
                            self.seq(ready, self.slide_in(m[0], m[1], P, z, half, lat0=0.010)))
        # ngon TRAI (cung, 3 num) vao cho truoc, ngon phai (ep theo luc) sau: ngon phai cham truoc thi day bong long trong nia di 5 cm, day ca TR 1 cm,
        # bong chi con kep o mep va vang ra khi BR xoay (tran or, do: ngon phai 0.081 thay vi 0.105)
        # khep CHAM: 0.6 m/s la num hat bong lui 28 mm, len 45 mm, bong khong lot vao giua 3 num (do bang vet_bong.py) roi tuot doc duong
        self.loaded = True
        yield from self.ease('gl', half[0], RB + 0.012, 0.30)
        yield from self.ease('gl', RB + 0.012, RB - 0.001, 0.06)
        yield from self.until(lambda: self.j('left_finger_joint') < RB + 0.004, 0.4)
        yield from self.ease('gr', half[1], RB + 0.012, 0.30)
        yield from self.ease('gr', RB + 0.012, RB - 0.004, 0.06)
        yield from self.wait(0.12)
        ok = self.held(RB) and self.j('right_finger_joint') > RB + 0.0005       # bi bong chan lai truoc dich 0.095
        # roi moi ep het luc: ban thu cong_cu/ban_thu_kep.py (16 luot moi kieu) cho thay ep nong 0-10 mm thi bong tuot 16/16, ep het thi giu 16/16
        self.gr = RB - 0.03
        yield from self.wait(0.10)
        if not ok:
            self.log('hut bong, thu lai: ngon %.3f %.3f' % (self.j('left_finger_joint'), self.j('right_finger_joint')))
            yield from self.release(); yield from self.unhand()
            yield from self.go([self.HOME], tol=0.08, ytol=0.05, vmax=2.0, amax=self.AM)      # lui han ra cho TR thay la chua giu duoc
            return
        # giu yen cho toi khi TR da mo ngon va lui ra
        yield from self.until(lambda: (self.see.mate() or (0, 9))[1] > TB[1] + 0.20, 8.0)
        self.log('da nhan Mustika, mang toi tru giua')
        self.soft = (3.0, 2.5, 3.0, 3.0)            # mang bong: nang than, nang tay, vuon tay deu em, giat la bong tuot khoi 4 num
        self.arm_later(z=0.42, x=0.16)
        yield from self.until(lambda: self.j('slide_joint') < 0.35, 0.8)
        (px, py), yaw, inb = self.SITE['PIL']
        p1 = self.pose_for(px, py, yaw, 0.61)
        # leo xong bac moi nang tay, nang xong moi vuon ra: ba chuyen dong cung luc tung lam roi bong
        yield from self.par(self.go([*inb, p1], tol=0.008, ytol=0.012, vmax=1.7, amax=1.6, alpha=4.0, wmax=2.4),
                            self.seq(self.until(lambda: self.x > -1.10, 9.0), self.arm(z=0.928, x=0.16, tol=0.010, vz=1.0)))
        yield from self.arm(z=0.928, x=0.61, tol=0.006, vx=0.8)
        self.at = 'PIL'
        # bong trong tay troi toi 4 cm luc xe xoay va phanh: lidar do bong dang o dau so voi tay roi bu, tha lech la bong lan khoi mieng tru
        t = self.t
        yield from self.until(lambda: self.see.in_hand(t + 0.15), 1.2)
        o = self.see.in_hand(t + 0.15)
        self.log('bong trong tay lech %s' % ('(%+.0f %+.0f %+.0f) mm, ngon %.3f %.3f' % (*(1000 * q for q in o), self.j('left_finger_joint'), self.j('right_finger_joint')) if o else 'khong thay'))
        dx, dy, dz = o or (0.0, 0.0, 0.0)
        self.sh = clamp(-dy, -0.02, 0.02) if abs(dy) > 0.006 else 0.0
        yield from self.arm(x=0.618 - clamp(dx, -0.06, 0.06), tol=0.004, vx=0.4)      # +8 mm: do 8 lan bong deu lui 8-15 mm so voi tam tru
        yield from self.arm(z=0.862 - clamp(dz, -0.02, 0.03), tol=0.004, vz=0.5)
        yield from self.release(0.03, dwell=0.05)
        self.soft = None
        yield from self.arm(z=0.928, tol=0.03)
        yield from self.unhand()
        self.arm_later(z=0.42, x=0.12)              # ha tay truoc khi xuong bac: tay con gio thi robot cao toi 1.5 m (luat 11.7: 1.2 m)
        self.sh = 0.0
        self.log('da tha Mustika vao tru')

    def tower(self, k):
        """Cho dat Sky: ngam theo tam that cua thap dang co (lech toi da 7 cm so voi thiet ke)."""
        (x, y), yaw, inb = self.SITE[k]
        q = self.see.at(x, y, r=0.2, still=0.0)
        if q and math.hypot(q[0] - x, q[1] - y) < 0.10:
            x, y = q[0], q[1]
        return x, y, yaw, inb

    def between(self, a, b, flip=False):
        T = {('L2S', 'L2N'): [(-0.60, -0.95, P), (-0.60, 0.95, P)],
             ('L2S2', 'L2N2'): [(0.60, -0.95, 0.0), (0.60, 0.95, 0.0)],
             ('L2S', 'L2S2'): [(-0.32, -0.92, P), (0.32, -0.92, 0.0)],          # quay dau o khoang trong giua hai thap
             ('L2N', 'L2N2'): [(-0.32, 0.92, P), (0.32, 0.92, 0.0)],
             ('L1S', 'L1N'): [(-2.20, -2.2, P), (-2.20, 2.2, P)],
             ('L1S', 'C_S'): [(-2.15, -1.8, P), (-1.95, -2.28, U), (-1.35, -2.6, 0.0)],
             ('L1N', 'C_N'): [(-2.15, 1.8, P), (-1.95, 2.28, D), (-1.35, 2.6, 0.0)],
             ('C_S', 'C_N'): [(-0.75, -2.55, 0.0), (-1.9, -2.2, 0.0), (-2.30, -1.7, 0.0), (-2.30, 1.7, 0.0), (-1.9, 2.2, 0.0), (-0.75, 2.55, 0.0)]}
        if flip:                                            # di lat Sky: dung cach thap 0.86 m, khong can ap sat thap luc di ngang
            T['L2S', 'L2N'] = [(-0.60, -0.50, P), (-0.60, 0.50, P)]
            T['L2S2', 'L2N2'] = [(0.60, -0.50, 0.0), (0.60, 0.50, 0.0)]
        T.update({(q, p): list(reversed(v)) for (p, q), v in T.items()})
        if (a, b) in T:
            return T[a, b]
        if a and b and a[:2] == b[:2] == 'L2':              # cheo goc: di qua thap ke ben
            m = {'L2S': 'L2N', 'L2N': 'L2S', 'L2S2': 'L2N2', 'L2N2': 'L2S2'}[a]
            return [*T[a, m], *T[m, b]]
        return [*reversed(self.SITE[a][2]), *self.SITE[b][2]]
