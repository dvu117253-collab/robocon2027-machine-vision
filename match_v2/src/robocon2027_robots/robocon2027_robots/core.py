"""Tang thap: khung gam mecanum 4 truc co chan bam dia hinh + tay gap.
Moi chuyen dong viet duoi dang generator, tien 1 buoc moi khi nhan odometry (100 Hz sim)."""
import math
import os
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, JointState
from actuator_msgs.msg import Actuators
from .field import terrain, wrap
from .locate import Ins
from .vision import START
from .size import lift_cap

WHEEL_R, WHEEL_Y = 0.06, 0.265
AXLES = (0.285, 0.095, -0.095, -0.285)
ROLL_S = (-1, -1, 1, 1)          # huong con lan banh trai moi truc (banh phai nguoc dau)
STROKE = 0.445
MID = 0.006                      # nhac hai truc giua khi di tren mat phang
DISC_Z0, DISC_X0 = 0.07, 0.10    # vi tri tam dia khi L=0, S=0
SIM_DT = 0.01                    # buoc mo phong cua may chu
LZ, F0 = 0.14, 0.15              # diem 0 cua khop lift / ngon trong URDF
OFF = {'lift_joint': LZ, 'left_finger_joint': F0, 'right_finger_joint': F0, 'right_upper_joint': F0}


def clamp(v, a, b):
    return a if v < a else b if v > b else v


class Axis:
    """Bien dang van toc hinh thang cho mot truc tay (gioi han van toc + gia toc)."""
    def __init__(self, p, vmax):
        self.p, self.v, self.goal, self.vmax = p, 0.0, p, vmax
    def step(self, dt, amax, cap=9.0):
        """cap: khong duoc vuot qua (gioi han chieu cao robot theo luat)."""
        e = min(self.goal, cap) - self.p
        if abs(e) < 2e-4 and abs(self.v) < amax * dt * 1.5:
            self.p, self.v = min(self.goal, cap), 0.0
            return
        vd = math.copysign(min(self.vmax, math.sqrt(2 * 0.85 * amax * abs(e)), abs(e) / dt), e)
        self.v += clamp(vd - self.v, -amax * dt, amax * dt)
        self.p += self.v * dt


class RobotCore(Node):
    def __init__(self, name, team):
        super().__init__('ctl_' + name)
        self.robot, self.m = name, (1.0 if team == 'red' else -1.0)
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(Actuators, f'/{name}/actuators', q)
        # sensor: tu dinh vi (IMU + lidar, tin nhan /NS/percept); gazebo: doc toa do that tu OdometryPublisher
        self.sensing = os.environ.get('PERCEPT', 'sensor') != 'gazebo'
        if self.sensing:
            self.ins, self.moved, self._last = Ins(*START[name]), False, b''
            self.create_subscription(Imu, f'/{name}/imu', self._imu, QoSProfile(depth=20), raw=True)
            self.pose_pub = self.create_publisher(PoseStamped, f'/{name}/pose_est', 20)
        else:
            self.create_subscription(Odometry, f'/{name}/odom', self._odom, q)
        self.create_subscription(JointState, f'/{name}/joint_states', self._js, q)
        self.x = self.y = self.z = self.yaw = self.t = self.pitch = self.roll = 0.0
        self.t0 = None
        self.joints, self.jv = {}, {}
        self._co = None
        if os.environ.get('WATCH'):
            from .debug import Size
            self._co = Size()
        self.v = [0.0, 0.0, 0.0]            # lenh van toc trong he san (he do)
        self.vcmd = [0.0, 0.0, 0.0]
        self.legs = [0.0] * 4
        self.brake = None                            # ham (ux, uy) -> toc do toi da theo huong dang di (tranh doi thu); None: khong gioi han
        self.jam = 0                                 # so lan xe bi ket / het gio khi dang di
        self.zb = None
        self.snap = False
        self.soft = None                     # (gia toc nang than, ha than, tay nang[, tay vuon: chi khi mang bong]) khi can em
        self.amax, self.wamax = 5.0, 28.0
        # setpoint tay gap
        self.L, self.S = Axis(0.21, 2.0), Axis(0.0, 2.0)
        self.gl, self.gr, self.gu, self.spin, self.loaded = 0.2, 0.2, 0.2, 0.0, False
        self.fork = 0.0                     # nia do bong (TR): 0 = gap, -pi/2 = cho ra truoc
        self.shc = 0.0                       # gia tri dich ngang dang ra lenh (chay dan toi sh)
        self.shl = (0.0, 0.0, 0.0)           # shc may nhip truoc: ngon that cham hon lenh ~2 nhip
        self.shold = self.Shold = False       # MPC dat thang vi tri hai ngon / tay truot trong nhip nay
        self.shv = 0.0                       # sau khi MPC nha: hai ngon troi theo da cu roi dung em
        self.sh = 0.0                        # dich ngang ca hai ngon (+ = sang trai, he toa do doi do)
        # Khoi vang dan ra khoi tam tay khi xe xoay: moi buoc mo phong dt, diem cach tam xe r chay thang theo tiep tuyen nen
        # xa them r(w dt)^2/2. trim = tam khoi - tam tay (doc theo tay); truc truot luon tinh theo tam KHOI, lenh gui di tru trim.
        self.trim = self.trim0 = 0.0
        self.yaw0 = None
        self.tasks = []
        self.over = None                     # ham: tran da het gio chua (robot_node dat)
        self.halt = None                     # luc het gio: (t, van toc, toc do quay, thoi gian phanh, vi tri tay luc do)
        self.always = []                     # viec van chay sau khi het gio (chi de ghi nhat ky)
        self.climbing = False
        self.vz = 0.0
        self.vclimb = 1.0
        self.zgoal, self.zlow = -1.0, 9.0
        self.touch = None                   # do cao tay luc cham vat can gan nhat
        self.alpha = 15.0                   # gia toc goc cho phep khi lap quy dao
        self.hi = 0.0                       # nang than bang chan (noi them tam cao cho tay)
        self.lift_max = min(0.72 if '_TR_' in name else 0.88, lift_cap(name, 0.0))      # luat 11.6, 11.7: cao toi da 1200 mm
        self.top_was = self.lead = 0.0
        self.wall, self.t_lac = time.monotonic(), -9.0
        self.leg_next = 0.0                 # chan sap phai vuon dai bao nhieu (thay truoc ~0.55 s)
        self.dbg = {}
        self.miss = 0
        self.fixes, self.fixmax = 0, 0.0

    # ---------- IO ----------
    def _js(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.joints[n.split('/')[-1]] = p
        if self._co is not None:
            self._co(self)
        self.jv = {n.split('/')[-1]: v for n, v in zip(msg.name, msg.velocity)}

    def _imu(self, b):
        # moi robot nap mot plugin IMU nen cung mot mau co the toi 2-4 lan: bo ban trung truoc khi giai ma
        b = bytes(b)
        if b[4:12] == self._last:
            return
        self._last = b[4:12]
        m = deserialize_message(b, Imu)
        o, w, a = m.orientation, m.angular_velocity, m.linear_acceleration
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.moved = self.moved or any(self.v) or any(self.vcmd) or max(self.legs) > 0.001
        I = self.ins
        if not I.imu(t, (o.x, o.y, o.z, o.w), (w.x, w.y, w.z), (a.x, a.y, a.z), rest=not self.moved):
            return
        R = I.R
        s = PoseStamped()
        s.header.stamp, s.header.frame_id = m.header.stamp, 'map'
        s.pose.position.x, s.pose.position.y, s.pose.position.z = (float(v) for v in I.p)
        qw = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
        if qw > 0.05:
            qx, qy, qz = (R[2, 1] - R[1, 2]) / (4 * qw), (R[0, 2] - R[2, 0]) / (4 * qw), (R[1, 0] - R[0, 1]) / (4 * qw)
        else:                                               # xoay gan 180 do quanh truc dung
            qz = math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2
            qx, qy, qw = (R[0, 2] + R[2, 0]) / (4 * qz), (R[1, 2] + R[2, 1]) / (4 * qz), (R[1, 0] - R[0, 1]) / (4 * qz)
        s.pose.orientation.x, s.pose.orientation.y, s.pose.orientation.z, s.pose.orientation.w = float(qx), float(qy), float(qz), float(qw)
        self.pose_pub.publish(s)
        self._state(t, *(float(v) for v in I.p), float(qx), float(qy), float(qz), float(qw))

    def lidar_fix(self, t, x, C):
        if self.sensing:
            k = self.ins.rej
            d = self.ins.fix(t, x, np.diag(C))
            if self.ins.rej > k and os.environ.get('WATCH'):
                o = self.ins.odd * 1000
                print('[%6.2f] %s bo mot lan khop lidar lech (%.0f %.0f mm, %.0f mrad) tai (%.2f %.2f)' % (self.t - getattr(self, 'tstart', 0.0), self.robot[6:], *o, self.x, self.y), flush=True)
            if d is not None:
                self.fixes += 1
                self.fixmax = max(self.fixmax, float(np.abs(d[0][:2]).max())) if self.moved else 0.0

    def _odom(self, msg):
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        self._state(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, o.x, o.y, o.z, o.w)

    def _state(self, t, px, py, pz, ox, oy, oz, ow):
        dt = clamp(t - self.t, 0.0, 0.05) if self.t0 is not None else 0.01
        if self.t0 is not None and t <= self.t:
            return
        if self.t0 is None:
            self.t0 = t
        w = time.monotonic()                        # khung: tien trinh dung hinh roi xu ly don hang doi -> lenh toi muon, xe vot qua dich
        if w - self.wall > 0.045 and hasattr(self, 'tstart') and os.environ.get('WATCH'):
            print('[%6.2f] %s KHUNG %.0f ms (v %.2f m/s)' % (t - self.tstart, self.robot[6:], 1000 * (w - self.wall), math.hypot(*self.v[:2])), flush=True)
        self.wall = w
        self.miss += dt > 0.015                     # dem so nhip bi lo (de biet may co qua tai khong)
        self.t = t
        yaw = math.atan2(2 * (ow * oz + ox * oy), 1 - 2 * (oy * oy + oz * oz))
        self.pitch = math.asin(clamp(2 * (ow * oy - oz * ox), -1, 1))
        self.roll = math.atan2(2 * (ow * ox + oy * oz), 1 - 2 * (ox * ox + oy * oy))
        self.x, self.y, self.z = self.m * px, py, pz
        self.yaw = yaw if self.m > 0 else wrap(math.pi - yaw)
        self.dt = dt
        if self.loaded and self.yaw0 is not None and dt > 0 and not (self.soft and len(self.soft) > 3):      # bong nam long trong nia, khong truot trong tay
            self.trim += (DISC_X0 + self.j('slide_joint')) * (wrap(self.yaw - self.yaw0) / dt) ** 2 * dt * SIM_DT / 2
        self.yaw0 = self.yaw
        for g in list(self.tasks):
            try:
                next(g)
            except StopIteration:
                self.tasks.remove(g)
        if self.halt or self.over and self.over():
            self._halt()
        self._base(dt)

    def _halt(self):
        """Het gio: tay dung ngay tai cho (van kep khoi dang giu), xe phanh em doc theo duong dang chay roi bo het viec."""
        if self.halt is None:
            v, w = math.hypot(self.v[0], self.v[1]), abs(self.v[2])
            a = min(3.0, 0.85 * 0.7 * 9.81 * 0.27 / (0.24 + max(self.legs) + 0.12 * self.L.p))      # than dang cao thi phanh nhe hon (cung gioi han voi _base)
            for q, aa in ((self.L, 9.0), (self.S, 9.0)):
                q.goal = q.p + math.copysign(q.v ** 2 / (2 * 0.85 * aa), q.v)
            self.halt = (self.t, v, w, max(v / a, w / 9.0, 0.02), (self.L.goal, self.S.goal, self.gl, self.gr, self.gu, self.spin, self.sh))
            self.get_logger().info(f'HET GIO: dung lai ({v:.1f} m/s)')
        t, v, w, T, (self.L.goal, self.S.goal, self.gl, self.gr, self.gu, self.spin, self.sh) = self.halt
        k = max(0.0, 1.0 - (self.t - t) / T)
        if k == 0.0:
            self.tasks = [g for g in self.tasks if g in self.always]
            self.vcmd = [0.0, 0.0, 0.0]
            return
        n = math.hypot(self.vcmd[0], self.vcmd[1])
        f = min(1.0, v * k / n) if n > 1e-6 else 0.0
        self.vcmd = [self.vcmd[0] * f, self.vcmd[1] * f, clamp(self.vcmd[2] * (f if n > 0.05 else 1.0), -w * k, w * k)]

    # ---------- khung gam ----------
    def _base(self, dt):
        # gioi han gia toc
        dvx, dvy = self.vcmd[0] - self.v[0], self.vcmd[1] - self.v[1]
        n = math.hypot(dvx, dvy)
        hcom = 0.24 + max(self.legs) + 0.12 * self.L.p      # than cang cao thi gia toc cang phai nho de khong lat
        lim = min(self.amax, 9.81 * 0.27 / hcom * 0.7) * dt
        k = 1.0 if n <= lim else lim / n
        self.v[0] += dvx * k
        self.v[1] += dvy * k
        self.v[2] += clamp(self.vcmd[2] - self.v[2], -self.wamax * dt, self.wamax * dt)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        vx, vy = c * self.v[0] + s * self.v[1], -s * self.v[0] + c * self.v[1]
        wz = self.v[2]
        self._legs(dt, vx, vy)
        vy_r, wz_r = vy * self.m, wz * self.m           # ve he that cua robot
        msg = Actuators()
        msg.header.stamp = self.get_clock().now().to_msg()
        vel = []
        for x, sg in zip(AXLES, ROLL_S):
            for y, sgn in ((WHEEL_Y, sg), (-WHEEL_Y, -sg)):
                vel.append((vx - wz_r * y + sgn * (vy_r + wz_r * x)) / WHEEL_R)
        msg.velocity = vel
        # tay va chan bam lenh tre khac nhau: tinh truoc 60 ms theo toc do chan dang duoi, neu khong vuot 1200 mm vai mm luc len bac
        top = max(self.legs)
        lead = min(top + 0.06 * max(0.0, (top - self.top_was) / dt), STROKE) if dt > 0 else top
        # chan ngung duoi thi tran moi noi dan (0.25 m/s): noi ngay thi tay vut len dung luc chan that con dang duoi
        lead = self.lead = max(lead, self.lead - 0.25 * dt)
        lead += 0.010 if lead > 0.02 else 0.0
        self.top_was = top
        aa = 9.0 if self.loaded and not self.snap else 28.0      # snap: ngon dang khep trong luc tay con vuon (snatch), chua mang gi
        self.L.step(dt, (self.soft or (0, 0, aa))[2], lift_cap(self.robot, max(lead, self.leg_next)))      # leo bac: chan vuon ra thi tay phai ha xuong
        if self.Shold:
            self.Shold = False
        else:
            self.S.step(dt, self.soft[3] if self.soft and len(self.soft) > 3 else aa)
        lc = self.L.p
        lc = lc if self.S.p - self.trim > 0.27 else max(lc, LZ)      # tay dang thu tren khung: khong ha ngon xuyen khung
        # dang giu khoi thi dich ngon tu tu: ngon trai (cung) di truoc, ngon phai (gioi han luc) phai kip bam theo, khong thi khoi tut
        self.shl = (*self.shl[1:], self.shc)
        if self.shold:
            self.shold = False
        elif abs(self.shv) > 0.06 * dt / 0.01 and self.loaded:
            self.shv -= math.copysign(6.0 * dt, self.shv)
            self.shc = clamp(self.shc + self.shv * dt, -0.07, 0.07)
        else:
            self.shv = 0.0
            self.shc += clamp(self.sh - self.shc, -(0.12 if self.loaded else 1.0) * dt, (0.12 if self.loaded else 1.0) * dt)
        gl, gr, gu = (clamp(clamp(q, 0.07, 0.25) + d * self.m * self.shc, 0.03, 0.25) - F0 for q, d in ((self.gl, 1), (self.gr, -1), (self.gu, -1)))
        msg.position = [float(v) for v in (*self.legs, lc - LZ, clamp(self.S.p - self.trim, 0.0, 0.76), gl, gr, self.spin, self.spin, gu, self.fork)]
        self.pub.publish(msg)

    def _legs(self, dt, vx, vy):
        """Chan bam dia hinh: than luon nam ngang, tung truc tu thu/duoi theo do cao san.
        zb (do cao than) chay theo bien dang gioi han gia toc < g de banh khong roi san."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        X, Y = self.x, self.y
        my = 0.01 + 0.04 * abs(vy)
        ys = (WHEEL_Y + my, WHEEL_Y - my, -WHEEL_Y + my, -WHEEL_Y - my)
        h0 = terrain(X, Y)
        def hmax(px):                                   # vach cao hon 0.33 m so voi tam xe la tuong, khong phai bac
            m = -1.0
            for q in ys:
                h = terrain(X + c * px - s * q, Y + s * px + c * q)
                if h - h0 <= 0.33 and h > m:
                    m = h
            return m if m >= 0.0 else h0
        sg = 1.0 if vx >= 0 else -1.0
        av = abs(vx)
        T = []
        for ax in AXLES:
            h = max(hmax(ax - sg * (WHEEL_R + 0.012)), hmax(ax), hmax(ax + sg * (WHEEL_R + 0.018 + 0.06 * av)))
            hb = hmax(ax + sg * (WHEEL_R + 0.02 + 0.115 * av))
            T.append(hb if hb > h + 0.2 else h)
        tmax, tmin = max(T), min(T)
        # do cao than can co trong ~0.55 s toi (go() tinh truoc tu quy dao); dung yen thi lay ngay dia hinh duoi banh
        goal = max(tmax, min(max(self.zgoal, tmax) + self.hi, tmin + STROKE - 0.01))
        self._goal = goal
        # sap xuong bac: chan vuon ra ngay khi banh qua mep, nen tay phai ha truoc (zlow: cho thap nhat tren quy dao 0.55 s toi, go() tinh)
        self.leg_next = clamp(goal - min(tmin, self.zlow), 0.0, STROKE)
        if self.zb is None:
            self.zb, self.vz = goal, 0.0
        e = goal - self.zb
        up, dn = self.soft[:2] if self.soft else (6.5, 5.5)                                   # gia toc nang / ha than (nhe de khoi khong truot trong tay)
        ab = (dn if e > 0 else up)
        vd = math.copysign(min(1.3, math.sqrt(2 * 0.85 * ab * abs(e)), abs(e) / dt), e)
        self.vz += clamp(vd - self.vz, -dn * dt, up * dt)
        self.zb += self.vz * dt
        self.zb = max(self.zb, tmax - 0.10)
        self.legs = [clamp(self.zb - h, 0.0, STROKE) for h in T]
        if tmax - tmin < 0.10:                               # san phang / doc: hai truc giua nhac nhe, chi 4 banh goc chiu tai
            self.legs[1] -= MID
            self.legs[2] -= MID
        self.climbing = tmax - tmin > 0.13

    def edge_ahead(self, ux, uy, reach=0.9):
        """Khoang cach tu mep truoc cua xe toi bac gan nhat theo huong chay (None neu khong co)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        fwd = c * ux + s * uy
        half = 0.345 if abs(fwd) > 0.7 else 0.30
        prev, d = None, -2 * half if self.climbing else 0.0
        while d < reach:
            h = terrain(self.x + ux * (half + d), self.y + uy * (half + d))
            if prev is not None and abs(h - prev) > 0.1:
                return d
            prev, d = h, d + 0.04
        return None

    # ---------- primitive ----------
    def stop(self):
        self.vcmd = [0.0, 0.0, 0.0]

    def wait(self, sec):
        t = self.t
        while self.t - t < sec:
            yield

    def until(self, cond, timeout=3.0):
        t = self.t
        while not cond() and self.t - t < timeout:
            yield

    def par(self, *gens):
        gens = [g for g in gens if g is not None]
        while gens:
            for g in list(gens):
                try:
                    next(g)
                except StopIteration:
                    gens.remove(g)
            if gens:
                yield

    def watch(self, gen, stop):
        """Chay gen toi khi xong (tra False) hoac toi khi stop() dung thi bo ngang va phanh lai (tra True)."""
        for _ in gen:
            if stop():
                gen.close()
                self.stop()
                return True
            yield
        return False

    def seq(self, *gens):
        for g in gens:
            yield from g

    def plan(self, path, vmax, amax, cut, vend):
        """Duong gap khuc -> bo goc bang cung tron -> van toc theo quang duong (gioi han doc + huong tam + bac thang)."""
        path = [p for p, q in zip(path, [*path[1:], None]) if q is None or math.hypot(p[0] - q[0], p[1] - q[1]) > 0.01]      # hai moc trung nhau: doan dai 0 lam mat cho quay dau (xe lao qua het toc do)
        P = [(self.x, self.y)] + [(p[0], p[1]) for p in path]
        yaws = [self.yaw] + [p[2] for p in path]
        lim = [(p[3] if len(p) > 3 else vmax) for p in path]
        n, DS = len(path), 0.02
        trim = [0.0] * (n + 1)
        arcs = [None] * (n + 1)
        L = [math.hypot(P[i+1][0]-P[i][0], P[i+1][1]-P[i][1]) for i in range(n)]
        A = [math.atan2(P[i+1][1]-P[i][1], P[i+1][0]-P[i][0]) for i in range(n)]
        for i in range(1, n):
            th = wrap(A[i] - A[i-1])
            if abs(th) < 0.02 or L[i] < 1e-3 or L[i-1] < 1e-3:
                continue
            if abs(th) > 2.8:                       # quay dau: dung han tai dinh
                arcs[i] = (0.0, th); continue
            R = cut / (1 / math.cos(th / 2) - 1)
            T = min(R * math.tan(abs(th) / 2), 0.48 * L[i-1], 0.48 * L[i])
            trim[i] = T
            arcs[i] = (T / math.tan(abs(th) / 2), th)
        pts, iw = [], [0]                            # (x, y, tx, ty, kappa, vlim, yaw)
        for i in range(n):
            c, s = math.cos(A[i]), math.sin(A[i])
            l0, l1 = trim[i], L[i] - trim[i+1]
            m = max(1, int(math.ceil((l1 - l0) / DS)))
            for k in range(m + 1):
                q = l0 + (l1 - l0) * k / m
                pts.append((P[i][0] + c*q, P[i][1] + s*q, c, s, 0.0, lim[i], yaws[i+1]))
            if i == n - 1 or not arcs[i+1]:
                iw.append(len(pts) - 1)
            if i < n - 1 and arcs[i+1]:
                R, th = arcs[i+1]
                if R == 0.0:
                    pts[-1] = pts[-1][:5] + (0.05, yaws[i+1]); iw.append(len(pts) - 1); continue
                x0, y0 = pts[-1][0], pts[-1][1]
                sg = 1.0 if th > 0 else -1.0
                cx, cy = x0 - sg*R*s, y0 + sg*R*c
                m = max(2, int(math.ceil(R * abs(th) / DS)))
                iw.append(len(pts) - 1 + m // 2)
                for k in range(1, m):
                    an = A[i] + th * k / m
                    pts.append((cx + sg*R*math.sin(an), cy - sg*R*math.cos(an), math.cos(an), math.sin(an), 1/R, min(lim[i], lim[i+1]), yaws[i+2] if k > m/2 else yaws[i+1]))
        S = [0.0]
        for i in range(1, len(pts)):
            S.append(S[-1] + math.hypot(pts[i][0]-pts[i-1][0], pts[i][1]-pts[i-1][1]))
        # goc quay: noi muot (smoothstep) giua cac waypoint theo quang duong -> tu the tai moi diem la xac dinh truoc
        W, Q, ya = [0.0] * len(pts), [0.0] * len(pts), yaws[0]
        for i in range(n):
            a, b, dy = iw[i], iw[i+1], wrap(yaws[i+1] - ya)
            ln = S[b] - S[a]
            for k in range(a, b + 1):
                u = (S[k] - S[a]) / ln if ln > 0.03 else 1.0
                pts[k] = pts[k][:6] + (ya + dy * u * u * (3 - 2 * u),)
                W[k] = dy * 6 * u * (1 - u) / ln if ln > 0.03 else 0.0
                Q[k] = max(Q[k], abs(dy) * 6 * abs(1 - 2 * u) / ln ** 2) if ln > 0.03 else 0.0
            ya += dy
        V = []
        for q, wk, qk in zip(pts, W, Q):
            v = q[5]
            if qk > 1e-2:
                v = min(v, max(math.sqrt(self.alpha / qk), 0.12))      # gioi han gia toc goc
            if abs(wk) > 1e-3:
                v = min(v, max(self.wmax / abs(wk), 0.12))
            if q[4] > 0:
                v = min(v, math.sqrt(amax * 0.9 / q[4]))
            if self._steps(q[0], q[1], q[6]):
                v = min(v, self.vclimb)
            V.append(v)
        V[-1] = min(V[-1], vend)
        v0 = max(self.v[0]*pts[0][2] + self.v[1]*pts[0][3], 0.0)
        V[0] = max(min(V[0], v0), 0.0)
        for i in range(1, len(V)):
            V[i] = min(V[i], math.sqrt(V[i-1]**2 + 2 * amax * (S[i] - S[i-1])))
        for i in range(len(V) - 2, -1, -1):
            V[i] = min(V[i], math.sqrt(V[i+1]**2 + 2 * amax * (S[i+1] - S[i])))
        V[0] = max(V[0], v0)
        # do cao than can thiet va thoi gian du kien doc quy dao -> nang chan dung luc
        H = [self._need(q[0], q[1], q[6]) for q in pts]
        TT = [0.0]
        for i in range(1, len(pts)):
            TT.append(TT[-1] + (S[i] - S[i-1]) / max(0.5 * (V[i] + V[i-1]), 0.1))
        return pts, S, V, H, TT, W

    def _need(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        h0 = terrain(x, y)                       # cao hon tam xe > 0.33 m la tuong (canh L1 ben suon doc), khong phai bac phai leo
        m = 0.0
        for ax in (0.345, 0.285, 0.095, -0.095, -0.285, -0.345):
            for sd in (-WHEEL_Y, WHEEL_Y):
                h = terrain(x + c*ax - s*sd, y + s*ax + c*sd)
                if h - h0 <= 0.33:
                    m = max(m, h)
        return m

    def _low(self, x, y, yaw):
        """San thap nhat duoi bon banh goc khi xe o (x, y, yaw); vach cao hon 0.33 m la tuong, khong tinh."""
        c, s, h0 = math.cos(yaw), math.sin(yaw), terrain(x, y)
        L = [terrain(x + c * a - s * b, y + s * a + c * b) for a in (AXLES[0], AXLES[-1]) for b in (WHEEL_Y, -WHEEL_Y)]
        return min([h for h in L if h0 - h <= 0.33], default=h0)

    def _steps(self, x, y, yaw):
        """True neu duoi than xe (doc theo truc dai) co bac cao > 0.1 m."""
        c, s = math.cos(yaw), math.sin(yaw)
        h0 = terrain(x, y)
        for side in (-WHEEL_Y, WHEEL_Y):
            prev = None
            q = -0.39
            while q < 0.40:
                h = terrain(x + c*q - s*side, y + s*q + c*side)
                if h - h0 > 0.33:
                    prev = None; q += 0.04
                    continue
                if prev is not None and abs(h - prev) > 0.1:
                    return True
                prev = h
                q += 0.04
        return False

    def go(self, path, vmax=2.5, amax=4.0, tol=0.012, ytol=0.02, wmax=5.0, cut=0.10, vend=0.0, timeout=8.0, gate=None, alpha=None, shift=None, rein=None):
        """path: list (x, y, yaw[, v_gioi_han]). Bam quy dao da lap: van toc tien dinh + phan hoi vi tri.
        gate=(d, e): khi con cach dich < d ma lech ngang > e thi cham lai de chinh thang (dua ngon vao khe hep).
        shift(): dich ngang/doc (m) cua dich that so voi path, doc lai lien tuc trong met cuoi (lidar toi gan moi do dung cho khoi)."""
        self.wmax, self.alpha = wmax, alpha or 15.0
        pts, S, V, H, TT, W = self.plan(path, vmax, amax, cut, vend)
        low = [self._low(q[0], q[1], q[6]) for q in pts]
        N, i, t0, ih = len(pts), 0, self.t, 0
        self.amax = amax * 1.5
        timeout = max(timeout, 1.5 * TT[-1] + 3.0)   # duong dai thi cho lau hon
        tx, ty, tyaw = path[-1][0], path[-1][1], path[-1][2]
        TAU = 0.025                                  # tre tu lenh den chuyen dong
        xa, ya, wa, ta = self.x, self.y, self.yaw, self.t
        xs, ys, ts = self.x, self.y, self.t
        tb = self.t
        while True:
            x, y = self.x, self.y
            if shift:
                k = clamp((1.2 - (S[-1] - S[i])) / 0.4, 0.0, 1.0)
                dx, dy = shift()
                x, y = x - k * dx, y - k * dy
            # hinh chieu len quy dao (chi tim ve phia truoc)
            best, bi = 1e9, i
            for k in range(i, min(i + 14, N)):
                d2 = (pts[k][0]-x)**2 + (pts[k][1]-y)**2
                if d2 < best:
                    best, bi = d2, k
            i = bi
            k, m, w = i, 0.0, 9.0
            while k < N and TT[k] <= TT[i] + 0.55:
                m, w = max(m, H[k]), min(w, low[k]); k += 1
            self.zgoal, self.zlow = m, w
            q = pts[i]
            al = (x - q[0]) * q[2] + (y - q[1]) * q[3]
            off = -(x - q[0]) * q[3] + (y - q[1]) * q[2]
            s = S[i] + al
            rem_ = S[-1] - s
            sp = math.hypot(self.v[0], self.v[1])
            if (abs(off) > 0.05 or rem_ < -0.04) and self.t - self.t_lac > 0.15 and os.environ.get('WATCH'):
                self.t_lac = self.t
                print('[%6.2f] %s LAC DUONG ngang %+.0f mm, vot %.0f mm tai (%.2f %.2f %.2f) goc %.2f v(%.2f %.2f %.1f) lech goc %.2f diem %d/%d' % (self.t - self.tstart, self.robot[6:], 1000 * off, -1000 * rem_, self.x, self.y, self.z, self.yaw, *self.v, wrap(q[6] - self.yaw), i, N), flush=True)
            j = i
            while j < N - 1 and S[j] < s + max(sp, 0.15) * TAU + 0.004:
                j += 1
            f = pts[j]
            v = V[j]
            rem = S[-1] - s
            ey = wrap(f[6] - self.yaw)
            vlat = -math.copysign(min(8.0 * abs(off), math.sqrt(2 * 2.5 * abs(off)), 0.7), off)
            if rein and i >= N - 1 - rein.tail and rein.take(rem, sp):      # MPC cam cuong: toc do doc duong (am = da quay dau) do bai toan than + tay quyet dinh
                v = rein.step(rem, self.v[0] * q[2] + self.v[1] * q[3])
                if v is None:
                    break
            elif vend <= 0:
                d = math.hypot(tx - x, ty - y)
                if d < tol and abs(wrap(tyaw - self.yaw)) < ytol:
                    break
                if math.hypot(self.x - xs, self.y - ys) > 0.004 or d > 0.03:
                    xs, ys, ts = self.x, self.y, self.t
                elif self.t - ts > 0.5 and abs(wrap(tyaw - self.yaw)) < 0.05:      # chi con 1-3 cm ma khong nhuc nhich duoc nua (cham chan thap): coi nhu toi, tay bu (r2 xanh dung 5 s)
                    break
                if gate and rem < gate[0] and (abs(off) > gate[1] or abs(wrap(tyaw - self.yaw)) > 0.02):
                    v = min(v, 0.12 + 3.0 * max(rem - gate[0] + 0.06, 0.0))
                v = min(max(v, 0.25), 12.0 * abs(rem))
                v = math.copysign(v, rem)
            else:
                v = max(v, 0.2)
                if rem < 0.05:
                    break
            if self.brake:
                u = math.copysign(1.0, v)
                lim = self.brake(u * f[2], u * f[3])
                if abs(v) > lim:
                    v = u * lim
                    t0 += max(self.t - tb, 0.0) if lim < 0.4 else 0.0     # thoi gian nhuong duong khong tinh vao han gio
            tb = self.t
            w = clamp(W[j] * v + math.copysign(min(8.0 * abs(ey), math.sqrt(2 * 9.0 * abs(ey))), ey), -wmax * 1.3, wmax * 1.3)
            self.vcmd = [v * f[2] - vlat * q[3], v * f[3] + vlat * q[2], w]
            if math.hypot(self.x - xa, self.y - ya) > 0.01 or abs(wrap(self.yaw - wa)) > 0.02 or math.hypot(*self.vcmd[:2]) < 0.10:
                xa, ya, wa, ta = self.x, self.y, self.yaw, self.t
            elif self.t - ta > 1.0:                  # ra lenh chay ma xe dung yen ca giay: bi vuong, thoi un
                self.jam += 1
                self.get_logger().warning(f'xe bi ket tai ({self.x:.2f},{self.y:.2f}) dich {path[-1]}')
                break
            if self.t - t0 > timeout:
                self.jam += 1
                self.dbg['timeout'] = (round(self.x, 3), round(self.y, 3), path[-1])
                self.get_logger().warning(f'go timeout tai ({self.x:.2f},{self.y:.2f}) dich {path[-1]}')
                break
            yield
        self.zgoal, self.zlow = -1.0, 9.0
        if rein:
            rein.end = True
        if vend <= 0 and not (rein and rein.ok):
            self.stop()

    # ---------- tay gap ----------
    def j(self, n, d=0.0):
        if n not in self.joints:
            return d
        q = self.joints[n] + OFF.get(n, 0.0) + (self.trim if n == 'slide_joint' else 0.0)
        if (self.shc or self.shl[0]) and OFF.get(n) == F0:             # tra ve nua be rong mo quanh tam da dich ngang
            if n.startswith('left'):
                q -= self.m * self.shl[0]
            elif abs(self.shl[0] - self.shc) > 0.001:                  # hai ngon dang truot nhanh: do bang khoang cach giua hai ngon, khong phu thuoc do tre
                q += self.joints.get('left_finger_joint', 0.0) + F0 - self.gl
            else:
                q += self.m * self.shc
        return q

    def arm(self, z=None, x=None, half=None, spin=None, wait=True, tol=0.012, vz=2.0, vx=2.0, timeout=2.5, stol=0.06):
        """z: do cao tam dia so voi san duoi chan robot; x: khoang cach tam dia truoc tam khung; half: nua be rong mo."""
        if z is not None:
            self.L.goal, self.L.vmax = clamp(z - DISC_Z0, 0.0, self.lift_max), vz
        if x is not None:
            self.S.goal, self.S.vmax = clamp(x - DISC_X0, 0.0, 0.76), vx
        if isinstance(half, tuple):                 # (trai, phai) mo khac nhau
            self.gl, self.gr = half
            self.gu, half = half[1], None
        if half is not None:
            self.gl = self.gr = self.gu = half
        if spin is not None:
            self.spin = spin
        if not wait:
            return
        t = self.t
        stall = near = None
        while self.t - t < timeout:
            # ha tay bi can (khoi da cham san / cham khoi duoi): thoi ep, neu khong banh truoc se bi nhac len
            if z is not None and self.j('lift_joint') - self.L.p > 0.018:
                stall = stall or self.t
                if self.t - stall > 0.10:
                    self.touch = self.j('lift_joint') + DISC_Z0
                    self.L.p = self.L.goal = self.j('lift_joint') - 0.004
                    self.L.v = 0.0
                    return
            else:
                stall = None
            ex = abs(self.j('slide_joint') - self.S.goal)
            near = near or self.t if ex < 0.014 and self.S.p == self.S.goal else None       # tay truot tua vao cu chan cuoi hanh trinh (0.77), lech 1 cm ma khong ve: cho 0.2 s roi lam tiep (q1 do: dung im 2.4 s)
            ok = abs(self.j('lift_joint') - self.L.goal) < tol and (ex < tol or near is not None and self.t - near > 0.20)
            if half is not None:
                ok = ok and abs(self.j('left_finger_joint') - half) < 0.01 and abs(self.j('right_finger_joint') - half) < 0.01
            if spin is not None:
                ok = ok and abs(self.j('left_disc_joint') - spin) < stol
            if ok:
                return
            yield

    def raise_body(self, h, tol=0.006):
        self.hi = h
        yield
        yield from self.until(lambda: abs(self.vz) < 0.02 and abs(self.zb - self._goal) < tol, 1.0)

    def settle(self, deg=0.35, timeout=0.5):
        """Cho than het nguc/ngua (kep luc xe dang nghieng se keo lech thap)."""
        n = [0]
        def ok():
            n[0] = n[0] + 1 if abs(self.pitch) < math.radians(deg) and abs(self.roll) < math.radians(deg) else 0
            return n[0] >= 3
        yield from self.until(ok, timeout)

    def touch_down(self, z, over=0.014, under=0.012, v=0.32, rock=True):
        """Ha khoi dang cam xuong mat do cao z: nhanh toi z+over, roi cham va dung ngay khi cham (khoi nam lech trong tay +-13 mm)."""
        n, slow, p0 = 0, z + over - DISC_Z0, min(self.pitch, 0.0) if rock else -1.0      # xe dung tren san phang: goc chuan la 0, khong lay luc dang dao dong
        self.L.goal, self.L.vmax = clamp(z - under - DISC_Z0, 0.0, self.lift_max), 1.4
        while self.L.p > self.L.goal + 0.0005:
            if self.L.p - self.L.v * self.L.v / 7.0 < slow + 0.01:   # sap toi noi: ham lai con v
                self.L.vmax = max(v, math.sqrt(max(0.0, 7.0 * (self.L.p - slow))))
            lag = self.j('lift_joint') - self.L.p
            n = n + 1 if lag > 0.0065 + 2.5 * 0.01 * abs(self.L.v) else 0
            # khoi cham: luc nang khoe hon trong luong dau xe nen mui xe bi nhac len truoc khi khop bi tre
            high = self.j('lift_joint') + DISC_Z0 > z + 0.045          # con cao: chi la than dang lac, tru khi ngua han
            if n >= 2 or self.pitch < p0 - (0.022 if high else 0.007 if self.L.v > -0.45 else 0.014):
                break
            yield
        self.touch = self.j('lift_joint') + DISC_Z0
        self.L.p = self.L.goal = self.j('lift_joint') + 0.002 + 0.9 * max(0.0, p0 - self.pitch)      # tra mui xe ve ngang
        self.L.v = 0.0
        if rock:                                # rock=False: xe dang quay dau (MPC), goc nguc / nga khong noi len dieu gi
            yield from self.settle(0.35, 0.12)

    def arm_later(self, **kw):
        """Dat dich cho tay roi di tiep, khong cho."""
        for _ in self.arm(wait=False, **kw):
            pass

    def retrim(self, v):
        """Doi goc tinh cua truc truot giua tam tay (0) va tam khoi (v), tay khong nhuc nhich."""
        d = v - self.trim
        self.S.p += d; self.S.goal += d; self.trim = v

    def bias(self, turn, x=0.86, w=3.2):
        """Kep lech truoc mot nua do troi se gap khi quay goc turn, de khoi luon nam quanh tam tay."""
        return 0.5 * x * w * abs(turn) * SIM_DT / 2

    def grip(self, half, dwell=0.10, upper=True, trim=0.0):
        """Kep: ngon trai dung dung mat khoi (cung), ngon phai ep vao (gioi han luc). trim: tam khoi dang lech bao nhieu so voi tam tay."""
        self.retrim(trim)
        self.gl, self.gr, self.loaded = half - 0.001, half - 0.03, True
        self.gu = half - 0.03 if upper else half + 0.02
        t = self.t
        yield from self.until(lambda: self.j('left_finger_joint') < half + 0.004 and self.j('right_finger_joint') < half + 0.006 and (not upper or self.j('right_upper_joint') < half + 0.006), 1.2)
        yield from self.wait(dwell)

    def held(self, half):
        """Co vat trong tay khong: ngon phai (gioi han luc) phai bi vat chan lai truoc khi toi muc tieu."""
        return self.j('right_finger_joint') > half - 0.020 and self.j('left_finger_joint') < half + 0.01

    def release(self, extra=0.022, dwell=0.0):
        h = max(self.gl, 0.09)
        self.gl = self.gr = self.gu = h + extra
        self.loaded, self.trim0 = False, self.trim
        self.retrim(0.0)
        # dang dich ngang hai ngon thi mot ben cham gioi han mo (0.25) som hon: chi cho toi muc no mo duoc
        gl, gr = min(h + extra, 0.25 - self.m * self.shc) - 0.006, min(h + extra, 0.25 + self.m * self.shc) - 0.006
        yield from self.until(lambda: self.j('left_finger_joint') > gl and min(self.j('right_finger_joint'), self.j('right_upper_joint', 1.0)) > gr, 0.8)
        if dwell:
            yield from self.wait(dwell)
