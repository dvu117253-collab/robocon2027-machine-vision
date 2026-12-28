"""Low level: 4-axle mecanum base whose legs follow the terrain + gripper arm.
Every motion is written as a generator that advances one step per odometry message (100 Hz sim)."""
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
ROLL_S = (-1, -1, 1, 1)          # roller direction of the left wheel on each axle (right wheels are opposite)
STROKE = 0.445
MID = 0.006                      # lift the two middle axles while driving on flat ground
DISC_Z0, DISC_X0 = 0.07, 0.10    # disc centre position when L=0, S=0
SIM_DT = 0.01                    # simulation step of the server
LZ, F0 = 0.14, 0.15              # zero of the lift / finger joints in the URDF
OFF = {'lift_joint': LZ, 'left_finger_joint': F0, 'right_finger_joint': F0, 'right_upper_joint': F0}


def clamp(v, a, b):
    return a if v < a else b if v > b else v


class Axis:
    """Trapezoidal velocity profile for one arm axis (speed + acceleration limits)."""
    def __init__(self, p, vmax):
        self.p, self.v, self.goal, self.vmax = p, 0.0, p, vmax
    def step(self, dt, amax, cap=9.0):
        """cap: must not be exceeded (robot height limit of the rules)."""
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
        # sensor: self-localisation (IMU + lidar, message /NS/percept); gazebo: true position from OdometryPublisher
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
        self.v = [0.0, 0.0, 0.0]            # velocity command in the field frame (red frame)
        self.vcmd = [0.0, 0.0, 0.0]
        self.legs = [0.0] * 4
        self.brake = None                            # function (ux, uy) -> maximum speed in the driving direction (avoid the opponent); None: no limit
        self.jam = 0                                 # number of times the robot got stuck / timed out while driving
        self.zb = None
        self.snap = False
        self.soft = None                     # (body up acceleration, body down, arm lift[, arm extension: only while carrying the ball]) when gentleness is needed
        self.amax, self.wamax = 5.0, 28.0
        # gripper arm setpoints
        self.L, self.S = Axis(0.21, 2.0), Axis(0.0, 2.0)
        self.gl, self.gr, self.gu, self.spin, self.loaded = 0.2, 0.2, 0.2, 0.0, False
        self.fork = 0.0                     # ball cradle (TR): 0 = folded, -pi/2 = pointing forward
        self.shc = 0.0                       # commanded lateral shift (moves gradually to sh)
        self.shl = (0.0, 0.0, 0.0)           # shc a few ticks ago: the real fingers lag the command by ~2 ticks
        self.shold = self.Shold = False       # the MPC directly set the positions of both fingers / the slide in this tick
        self.shv = 0.0                       # after the MPC releases: both fingers coast at the old speed, then stop smoothly
        self.sh = 0.0                        # lateral shift of both fingers (+ = left, red team frame)
        # A block tends to fly out of the hand centre while the robot turns: in each simulation step dt a point at distance r from the robot centre moves straight along the tangent,
        # so it moves outward by r(w dt)^2/2. trim = block centre - hand centre (along the arm); the slide axis is always computed at the BLOCK centre and the command sent has trim subtracted.
        self.trim = self.trim0 = 0.0
        self.yaw0 = None
        self.tasks = []
        self.over = None                     # function: is the match over (set by robot_node)
        self.halt = None                     # at time-out: (t, velocity, turn rate, braking time, arm position at that moment)
        self.always = []                     # task still running after time-out (for the log only)
        self.climbing = False
        self.vz = 0.0
        self.vclimb = 1.0
        self.zgoal, self.zlow = -1.0, 9.0
        self.touch = None                   # arm height at the most recent contact with an obstacle
        self.alpha = 15.0                   # angular acceleration allowed when planning trajectories
        self.hi = 0.0                       # raising the body with the legs (adds height for the arm)
        self.lift_max = min(0.72 if '_TR_' in name else 0.88, lift_cap(name, 0.0))      # rules 11.6, 11.7: maximum height 1200 mm
        self.top_was = self.lead = 0.0
        self.wall, self.t_lac = time.monotonic(), -9.0
        self.leg_next = 0.0                 # how far the legs are about to extend (known ~0.55 s ahead)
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
        # each robot loads an IMU plugin, so one sample can arrive 2-4 times: drop duplicates before decoding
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
        else:                                               # rotated about 180 degrees around the vertical axis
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
                print('[%6.2f] %s rejected one lidar fit, off by (%.0f %.0f mm, %.0f mrad) at (%.2f %.2f)' % (self.t - getattr(self, 'tstart', 0.0), self.robot[6:], *o, self.x, self.y), flush=True)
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
        w = time.monotonic()                        # frame: the process froze and then works through its queue -> commands arrive late, the robot overshoots
        if w - self.wall > 0.045 and hasattr(self, 'tstart') and os.environ.get('WATCH'):
            print('[%6.2f] %s FRAME %.0f ms (v %.2f m/s)' % (t - self.tstart, self.robot[6:], 1000 * (w - self.wall), math.hypot(*self.v[:2])), flush=True)
        self.wall = w
        self.miss += dt > 0.015                     # count missed ticks (to know whether the computer is overloaded)
        self.t = t
        yaw = math.atan2(2 * (ow * oz + ox * oy), 1 - 2 * (oy * oy + oz * oz))
        self.pitch = math.asin(clamp(2 * (ow * oy - oz * ox), -1, 1))
        self.roll = math.atan2(2 * (ow * ox + oy * oz), 1 - 2 * (ox * ox + oy * oy))
        self.x, self.y, self.z = self.m * px, py, pz
        self.yaw = yaw if self.m > 0 else wrap(math.pi - yaw)
        self.dt = dt
        if self.loaded and self.yaw0 is not None and dt > 0 and not (self.soft and len(self.soft) > 3):      # the ball sits loosely in the cradle, it does not slip in the hand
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
        """Time-out: the arm stops where it is (still gripping the block it holds), the robot brakes gently along its current direction, then all work is dropped."""
        if self.halt is None:
            v, w = math.hypot(self.v[0], self.v[1]), abs(self.v[2])
            a = min(3.0, 0.85 * 0.7 * 9.81 * 0.27 / (0.24 + max(self.legs) + 0.12 * self.L.p))      # when the body is high, brake more gently (same limit as _base)
            for q, aa in ((self.L, 9.0), (self.S, 9.0)):
                q.goal = q.p + math.copysign(q.v ** 2 / (2 * 0.85 * aa), q.v)
            self.halt = (self.t, v, w, max(v / a, w / 9.0, 0.02), (self.L.goal, self.S.goal, self.gl, self.gr, self.gu, self.spin, self.sh))
            self.get_logger().info(f'TIME UP: stopping ({v:.1f} m/s)')
        t, v, w, T, (self.L.goal, self.S.goal, self.gl, self.gr, self.gu, self.spin, self.sh) = self.halt
        k = max(0.0, 1.0 - (self.t - t) / T)
        if k == 0.0:
            self.tasks = [g for g in self.tasks if g in self.always]
            self.vcmd = [0.0, 0.0, 0.0]
            return
        n = math.hypot(self.vcmd[0], self.vcmd[1])
        f = min(1.0, v * k / n) if n > 1e-6 else 0.0
        self.vcmd = [self.vcmd[0] * f, self.vcmd[1] * f, clamp(self.vcmd[2] * (f if n > 0.05 else 1.0), -w * k, w * k)]

    # ---------- base ----------
    def _base(self, dt):
        # gioi han gia toc
        dvx, dvy = self.vcmd[0] - self.v[0], self.vcmd[1] - self.v[1]
        n = math.hypot(dvx, dvy)
        hcom = 0.24 + max(self.legs) + 0.12 * self.L.p      # the higher the body, the smaller the acceleration must be to avoid tipping
        lim = min(self.amax, 9.81 * 0.27 / hcom * 0.7) * dt
        k = 1.0 if n <= lim else lim / n
        self.v[0] += dvx * k
        self.v[1] += dvy * k
        self.v[2] += clamp(self.vcmd[2] - self.v[2], -self.wamax * dt, self.wamax * dt)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        vx, vy = c * self.v[0] + s * self.v[1], -s * self.v[0] + c * self.v[1]
        wz = self.v[2]
        self._legs(dt, vx, vy)
        vy_r, wz_r = vy * self.m, wz * self.m           # to the robot's real frame
        msg = Actuators()
        msg.header.stamp = self.get_clock().now().to_msg()
        vel = []
        for x, sg in zip(AXLES, ROLL_S):
            for y, sgn in ((WHEEL_Y, sg), (-WHEEL_Y, -sg)):
                vel.append((vx - wz_r * y + sgn * (vy_r + wz_r * x)) / WHEEL_R)
        msg.velocity = vel
        # the arm and the legs follow commands with different delays: predict 60 ms ahead with the current leg speed, otherwise the height exceeds 1200 mm by a few mm when climbing
        top = max(self.legs)
        lead = min(top + 0.06 * max(0.0, (top - self.top_was) / dt), STROKE) if dt > 0 else top
        # relax the ceiling gradually (0.25 m/s) once the legs stop: relaxing at once makes the arm shoot up while the real legs are still extending
        lead = self.lead = max(lead, self.lead - 0.25 * dt)
        lead += 0.010 if lead > 0.02 else 0.0
        self.top_was = top
        aa = 9.0 if self.loaded and not self.snap else 28.0      # snap: the fingers close while the arm is still extending (snatch), nothing carried yet
        self.L.step(dt, (self.soft or (0, 0, aa))[2], lift_cap(self.robot, max(lead, self.leg_next)))      # climbing a step: when the legs extend the arm must go down
        if self.Shold:
            self.Shold = False
        else:
            self.S.step(dt, self.soft[3] if self.soft and len(self.soft) > 3 else aa)
        lc = self.L.p
        lc = lc if self.S.p - self.trim > 0.27 else max(lc, LZ)      # arm retracted over the chassis: do not lower the fingers through the chassis
        # while holding a block shift the fingers slowly: the left finger (stiff) leads and the right finger (force limited) must keep up, otherwise the block slips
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
        """Legs follow the terrain: the body stays level and each axle retracts/extends with the floor height.
        zb (body height) follows a profile with acceleration < g so the wheels stay on the floor."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        X, Y = self.x, self.y
        my = 0.01 + 0.04 * abs(vy)
        ys = (WHEEL_Y + my, WHEEL_Y - my, -WHEEL_Y + my, -WHEEL_Y - my)
        h0 = terrain(X, Y)
        def hmax(px):                                   # a ledge more than 0.33 m above the robot centre is a wall, not a step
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
        # body height needed over the next ~0.55 s (go() computes it from the trajectory); when standing still use the terrain under the wheels
        goal = max(tmax, min(max(self.zgoal, tmax) + self.hi, tmin + STROKE - 0.01))
        self._goal = goal
        # about to go down a step: the legs extend as soon as the wheels pass the edge, so the arm must go down first (zlow: lowest floor on the next 0.55 s of the trajectory, computed by go())
        self.leg_next = clamp(goal - min(tmin, self.zlow), 0.0, STROKE)
        if self.zb is None:
            self.zb, self.vz = goal, 0.0
        e = goal - self.zb
        up, dn = self.soft[:2] if self.soft else (6.5, 5.5)                                   # body up / down acceleration (gentle so the block does not slip in the hand)
        ab = (dn if e > 0 else up)
        vd = math.copysign(min(1.3, math.sqrt(2 * 0.85 * ab * abs(e)), abs(e) / dt), e)
        self.vz += clamp(vd - self.vz, -dn * dt, up * dt)
        self.zb += self.vz * dt
        self.zb = max(self.zb, tmax - 0.10)
        self.legs = [clamp(self.zb - h, 0.0, STROKE) for h in T]
        if tmax - tmin < 0.10:                               # flat floor / slope: the two middle axles lift slightly, only the 4 corner wheels carry load
            self.legs[1] -= MID
            self.legs[2] -= MID
        self.climbing = tmax - tmin > 0.13

    def edge_ahead(self, ux, uy, reach=0.9):
        """Distance from the robot's front edge to the nearest step in the driving direction (None if there is none)."""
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
        """Runs gen until it finishes (returns False) or until stop() is true, then aborts and brakes (returns True)."""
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
        """Polyline -> corners rounded with arcs -> speed along the path (longitudinal + centripetal limits + steps)."""
        path = [p for p, q in zip(path, [*path[1:], None]) if q is None or math.hypot(p[0] - q[0], p[1] - q[1]) > 0.01]      # two identical waypoints: the zero-length segment loses the reversal (the robot runs past at full speed)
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
            if abs(th) > 2.8:                       # reversal: full stop at the vertex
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
        # heading: smooth blending (smoothstep) between waypoints along the path -> the pose at every point is known in advance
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
                v = min(v, max(math.sqrt(self.alpha / qk), 0.12))      # angular acceleration limit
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
        # required body height and expected time along the trajectory -> raise the legs at the right moment
        H = [self._need(q[0], q[1], q[6]) for q in pts]
        TT = [0.0]
        for i in range(1, len(pts)):
            TT.append(TT[-1] + (S[i] - S[i-1]) / max(0.5 * (V[i] + V[i-1]), 0.1))
        return pts, S, V, H, TT, W

    def _need(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        h0 = terrain(x, y)                       # more than 0.33 m above the robot centre is a wall (the L1 side next to the slope), not a step to climb
        m = 0.0
        for ax in (0.345, 0.285, 0.095, -0.095, -0.285, -0.345):
            for sd in (-WHEEL_Y, WHEEL_Y):
                h = terrain(x + c*ax - s*sd, y + s*ax + c*sd)
                if h - h0 <= 0.33:
                    m = max(m, h)
        return m

    def _low(self, x, y, yaw):
        """Lowest floor under the four corner wheels when the robot is at (x, y, yaw); ledges above 0.33 m are walls and are ignored."""
        c, s, h0 = math.cos(yaw), math.sin(yaw), terrain(x, y)
        L = [terrain(x + c * a - s * b, y + s * a + c * b) for a in (AXLES[0], AXLES[-1]) for b in (WHEEL_Y, -WHEEL_Y)]
        return min([h for h in L if h0 - h <= 0.33], default=h0)

    def _steps(self, x, y, yaw):
        """True if there is a step > 0.1 m under the body (along its long axis)."""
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
        """path: list (x, y, yaw[, v_limit]). Follows the planned trajectory: feed-forward speed + position feedback.
        gate=(d, e): when the target is closer than d but the lateral error exceeds e, slow down to line up (to put the fingers into a narrow gap).
        shift(): lateral/longitudinal offset (m) of the real target from the path, reread continuously over the last metre (the lidar measures the block accurately only when close)."""
        self.wmax, self.alpha = wmax, alpha or 15.0
        pts, S, V, H, TT, W = self.plan(path, vmax, amax, cut, vend)
        low = [self._low(q[0], q[1], q[6]) for q in pts]
        N, i, t0, ih = len(pts), 0, self.t, 0
        self.amax = amax * 1.5
        timeout = max(timeout, 1.5 * TT[-1] + 3.0)   # long paths get a longer timeout
        tx, ty, tyaw = path[-1][0], path[-1][1], path[-1][2]
        TAU = 0.025                                  # delay from command to motion
        xa, ya, wa, ta = self.x, self.y, self.yaw, self.t
        xs, ys, ts = self.x, self.y, self.t
        tb = self.t
        while True:
            x, y = self.x, self.y
            if shift:
                k = clamp((1.2 - (S[-1] - S[i])) / 0.4, 0.0, 1.0)
                dx, dy = shift()
                x, y = x - k * dx, y - k * dy
            # projection onto the trajectory (search forward only)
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
                print('[%6.2f] %s OFF PATH side %+.0f mm, overshoot %.0f mm at (%.2f %.2f %.2f) yaw %.2f v(%.2f %.2f %.1f) yaw error %.2f point %d/%d' % (self.t - self.tstart, self.robot[6:], 1000 * off, -1000 * rem_, self.x, self.y, self.z, self.yaw, *self.v, wrap(q[6] - self.yaw), i, N), flush=True)
            j = i
            while j < N - 1 and S[j] < s + max(sp, 0.15) * TAU + 0.004:
                j += 1
            f = pts[j]
            v = V[j]
            rem = S[-1] - s
            ey = wrap(f[6] - self.yaw)
            vlat = -math.copysign(min(8.0 * abs(off), math.sqrt(2 * 2.5 * abs(off)), 0.7), off)
            if rein and i >= N - 1 - rein.tail and rein.take(rem, sp):      # the MPC is in control: the speed along the path (negative = already reversed) is decided by the body + arm problem
                v = rein.step(rem, self.v[0] * q[2] + self.v[1] * q[3])
                if v is None:
                    break
            elif vend <= 0:
                d = math.hypot(tx - x, ty - y)
                if d < tol and abs(wrap(tyaw - self.yaw)) < ytol:
                    break
                if math.hypot(self.x - xs, self.y - ys) > 0.004 or d > 0.03:
                    xs, ys, ts = self.x, self.y, self.t
                elif self.t - ts > 0.5 and abs(wrap(tyaw - self.yaw)) < 0.05:      # only 1-3 cm left but cannot move any more (touching the tower base): treat as arrived, the arm compensates (r2 blue stood 5 s)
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
                    t0 += max(self.t - tb, 0.0) if lim < 0.4 else 0.0     # time spent giving way does not count towards the timeout
            tb = self.t
            w = clamp(W[j] * v + math.copysign(min(8.0 * abs(ey), math.sqrt(2 * 9.0 * abs(ey))), ey), -wmax * 1.3, wmax * 1.3)
            self.vcmd = [v * f[2] - vlat * q[3], v * f[3] + vlat * q[2], w]
            if math.hypot(self.x - xa, self.y - ya) > 0.01 or abs(wrap(self.yaw - wa)) > 0.02 or math.hypot(*self.vcmd[:2]) < 0.10:
                xa, ya, wa, ta = self.x, self.y, self.yaw, self.t
            elif self.t - ta > 1.0:                  # commanded to drive but motionless for a second: blocked, stop pushing
                self.jam += 1
                self.get_logger().warning(f'robot stuck at ({self.x:.2f},{self.y:.2f}) target {path[-1]}')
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

    # ---------- gripper arm ----------
    def j(self, n, d=0.0):
        if n not in self.joints:
            return d
        q = self.joints[n] + OFF.get(n, 0.0) + (self.trim if n == 'slide_joint' else 0.0)
        if (self.shc or self.shl[0]) and OFF.get(n) == F0:             # return the opening half-width around the shifted centre
            if n.startswith('left'):
                q -= self.m * self.shl[0]
            elif abs(self.shl[0] - self.shc) > 0.001:                  # both fingers are sliding fast: measure by the distance between them, which does not depend on the delay
                q += self.joints.get('left_finger_joint', 0.0) + F0 - self.gl
            else:
                q += self.m * self.shc
        return q

    def arm(self, z=None, x=None, half=None, spin=None, wait=True, tol=0.012, vz=2.0, vx=2.0, timeout=2.5, stol=0.06):
        """z: disc centre height above the floor under the robot; x: distance of the disc centre ahead of the chassis centre; half: opening half-width."""
        if z is not None:
            self.L.goal, self.L.vmax = clamp(z - DISC_Z0, 0.0, self.lift_max), vz
        if x is not None:
            self.S.goal, self.S.vmax = clamp(x - DISC_X0, 0.0, 0.76), vx
        if isinstance(half, tuple):                 # different (left, right) openings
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
            # the arm is blocked on the way down (block touches the floor / the block below): stop pushing, otherwise the front wheels lift off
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
            near = near or self.t if ex < 0.014 and self.S.p == self.S.goal else None       # the slide rests on its end stop (0.77), 1 cm off and not returning: wait 0.2 s, then continue (q1 red: stood still 2.4 s)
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
        """Wait until the body stops pitching (gripping while the robot leans pulls the tower off centre)."""
        n = [0]
        def ok():
            n[0] = n[0] + 1 if abs(self.pitch) < math.radians(deg) and abs(self.roll) < math.radians(deg) else 0
            return n[0] >= 3
        yield from self.until(ok, timeout)

    def touch_down(self, z, over=0.014, under=0.012, v=0.32, rock=True):
        """Lower the held block onto a surface at height z: fast to z+over, then slowly, stopping at contact (the block sits +-13 mm off in the hand)."""
        n, slow, p0 = 0, z + over - DISC_Z0, min(self.pitch, 0.0) if rock else -1.0      # the robot stands on flat floor: the reference angle is 0, do not sample it while oscillating
        self.L.goal, self.L.vmax = clamp(z - under - DISC_Z0, 0.0, self.lift_max), 1.4
        while self.L.p > self.L.goal + 0.0005:
            if self.L.p - self.L.v * self.L.v / 7.0 < slow + 0.01:   # almost there: slow down to v
                self.L.vmax = max(v, math.sqrt(max(0.0, 7.0 * (self.L.p - slow))))
            lag = self.j('lift_joint') - self.L.p
            n = n + 1 if lag > 0.0065 + 2.5 * 0.01 * abs(self.L.v) else 0
            # block touching: the lift is stronger than the weight on the front of the robot, so the nose rises before the joint lags
            high = self.j('lift_joint') + DISC_Z0 > z + 0.045          # still high: the body is only swaying, unless it truly tips back
            if n >= 2 or self.pitch < p0 - (0.022 if high else 0.007 if self.L.v > -0.45 else 0.014):
                break
            yield
        self.touch = self.j('lift_joint') + DISC_Z0
        self.L.p = self.L.goal = self.j('lift_joint') + 0.002 + 0.9 * max(0.0, p0 - self.pitch)      # bring the nose back to level
        self.L.v = 0.0
        if rock:                                # rock=False: the robot is reversing (MPC), the pitch angle says nothing
            yield from self.settle(0.35, 0.12)

    def arm_later(self, **kw):
        """Set the arm targets and carry on without waiting."""
        for _ in self.arm(wait=False, **kw):
            pass

    def retrim(self, v):
        """Switch the reference point of the slide axis between hand centre (0) and block centre (v) without moving the arm."""
        d = v - self.trim
        self.S.p += d; self.S.goal += d; self.trim = v

    def bias(self, turn, x=0.86, w=3.2):
        """Grip off-centre by half of the drift expected when turning by angle turn, so the block stays around the hand centre."""
        return 0.5 * x * w * abs(turn) * SIM_DT / 2

    def grip(self, half, dwell=0.10, upper=True, trim=0.0):
        """Grip: the left finger stops exactly at the block face (stiff), the right finger presses (force limited). trim: how far the block centre is from the hand centre."""
        self.retrim(trim)
        self.gl, self.gr, self.loaded = half - 0.001, half - 0.03, True
        self.gu = half - 0.03 if upper else half + 0.02
        t = self.t
        yield from self.until(lambda: self.j('left_finger_joint') < half + 0.004 and self.j('right_finger_joint') < half + 0.006 and (not upper or self.j('right_upper_joint') < half + 0.006), 1.2)
        yield from self.wait(dwell)

    def held(self, half):
        """Is something in the hand: the right finger (force limited) must be stopped by the object before reaching its target."""
        return self.j('right_finger_joint') > half - 0.020 and self.j('left_finger_joint') < half + 0.01

    def release(self, extra=0.022, dwell=0.0):
        h = max(self.gl, 0.09)
        self.gl = self.gr = self.gu = h + extra
        self.loaded, self.trim0 = False, self.trim
        self.retrim(0.0)
        # while both fingers are shifted sideways one side reaches its opening limit (0.25) earlier: only wait for what it can open to
        gl, gr = min(h + extra, 0.25 - self.m * self.shc) - 0.006, min(h + extra, 0.25 + self.m * self.shc) - 0.006
        yield from self.until(lambda: self.j('left_finger_joint') > gl and min(self.j('right_finger_joint'), self.j('right_upper_joint', 1.0)) > gr, 0.8)
        if dwell:
            yield from self.wait(dwell)
