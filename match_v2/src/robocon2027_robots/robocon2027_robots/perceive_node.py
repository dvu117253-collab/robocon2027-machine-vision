"""Perception node of one robot: 3D lidar + camera -> positions of blocks / towers / other robots and its own position (fitted to the field map).
Subscribes: /NS/scan/points, /NS/camera/image, /NS/joint_states, /NS/pose_est (IMU integration, published by robot_node at 100 Hz)
Publishes: /NS/percept (std_msgs/String, JSON). Does not use true positions from Gazebo."""
import json
import os
import sys
import cv2
import numpy as np
import rclpy
from collections import deque
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, JointState, PointCloud2
from std_msgs.msg import String
from .vision import Vision


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class PoseBuf:
    """History of the positions estimated by robot_node; same interface as locate.Ins for use by Vision."""
    def __init__(self):
        self.h = deque(maxlen=60)

    def add(self, t, p, yaw, Rrp):
        self.h.append((t, np.array(p), None, yaw, Rrp))

    def at(self, ts):
        return min(self.h, key=lambda q: abs(q[0] - ts)) if self.h else None

    def fix(self, ts, x, C):
        for i, q in enumerate(self.h):
            if abs(q[0] - ts) < 1e-4:
                d = np.asarray(x[:3]) - q[1]
                dy = (x[3] - q[3] + np.pi) % (2 * np.pi) - np.pi
                k = 0.0 if np.abs(d).max() > 0.015 or abs(dy) > 0.015 else 0.4       # large error: let robot_node decide
                self.h[i] = (q[0], q[1] + k * d, None, q[3] + k * dy, q[4])


class Perceive(Node):
    def __init__(self, robot):
        super().__init__('eye_' + robot)
        self.V = Vision(robot)
        self.V.ins = self.B = PoseBuf()
        self.wait, self.last = {}, {}
        self.ghi = os.environ.get('EVAL_DIR')               # folder for saving image readings for evaluation (not used in a competition)
        self.V.keep, self.n_anh, self.n_quet, self.robot = bool(self.ghi), 0, 0, robot
        q1, qn = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT), QoSProfile(depth=60)
        self.pub = self.create_publisher(String, f'/{robot}/percept', 5)
        self.show = self.create_publisher(Image, f'/{robot}/camera/result', 1)
        self.create_subscription(PoseStamped, f'/{robot}/pose_est', self.pose, qn)
        self.create_subscription(JointState, f'/{robot}/joint_states', self.js, 1)
        self.create_subscription(PointCloud2, f'/{robot}/scan/points', lambda m: self.put('pc', m), q1)
        self.create_subscription(Image, f'/{robot}/camera/image', lambda m: self.put('im', m), q1)

    def js(self, m):
        self.V.j = {n.split('/')[-1]: v for n, v in zip(m.name, m.position)}

    def put(self, k, m):
        self.wait[k] = m
        self.work()

    def pose(self, m):
        p, o = m.pose.position, m.pose.orientation
        x, y, z, w = o.x, o.y, o.z, o.w
        yaw = float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        from .locate import tilt
        self.B.add(stamp(m), (p.x, p.y, p.z), yaw, tilt(x, y, z, w))
        if self.wait:
            self.work()

    def work(self):
        if not self.B.h:
            return
        for k in ('pc', 'im'):
            m = self.wait.get(k)
            if m is None:
                continue
            t = stamp(m)
            if t <= self.last.get(k, -1.0):                 # duplicate (two bridges running)
                del self.wait[k]
                continue
            if self.B.h[-1][0] < t - 1e-4:                  # position at that time not received yet
                continue
            del self.wait[k]
            self.last[k] = t
            if self.B.h[0][0] > t + 0.005:
                continue
            if k == 'pc':
                self.cloud(t, m)
            else:
                I = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
                self.n_anh += 1
                D = I.copy() if self.show.get_subscription_count() or self.ghi and self.n_anh % 10 == 0 else None        # image with the recognition results drawn on it, only made when someone is watching
                self.V.image(t, I, D)
                if self.ghi:
                    self.save(t, D)
                if D is not None:
                    self.show.publish(Image(header=m.header, height=m.height, width=m.width, encoding='rgb8', step=3 * m.width, data=D.tobytes()))

    def save(self, t, D):
        with open(f'{self.ghi}/{self.robot}_reads.jsonl', 'a') as f:
            for q in self.V.read:
                f.write(json.dumps(q) + '\n')
        self.V.read.clear()
        if D is not None:
            cv2.imwrite(f'{self.ghi}/{self.robot}_{t:07.2f}.jpg', D[:, :, ::-1])

    def cloud(self, t, m):
        a = np.frombuffer(m.data, np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3, 'offsets': [f.offset for f in m.fields[:3]], 'itemsize': m.point_step}))
        with np.errstate(invalid='ignore'):
            r = np.sqrt(a['x'].astype(float) ** 2 + a['y'].astype(float) ** 2 + a['z'].astype(float) ** 2).reshape(m.height, m.width)
        if self.V.dir is None:
            self.V.rays(m.height, m.width)
        self.n_quet += 1
        if self.ghi and self.n_quet % 12 == 0:              # save one scan per second for offline review
            q = self.V.ins.at(t)
            np.savez_compressed(f'{self.ghi}/{self.robot}_{t:07.2f}.npz', r=r.astype(np.float32), t=t, p=q[1], yaw=q[3], R=q[4], j=json.dumps(self.V.j),
                                o=json.dumps({c.name: [int(c.full), c.x, c.y, c.yaw, c.top, t - c.t_still, t - c.t_seen, int(getattr(c, 'busy', False)), c.jump] for c in self.V.cells}))
        ok = self.V.scan(t, r)
        if self.V.err:
            self.get_logger().error('PERCEPTION ERROR ' + self.V.err, throttle_duration_sec=5.0)
            self.V.err = None
        if not ok:
            return
        V = self.V
        _, x, C = V.meas
        rd = lambda v, n=4: round(float(v), n)
        out = dict(t=rd(t), x=[rd(v, 5) for v in x], C=[float(C[i][i]) for i in range(4)], n=V.info['n'], hand=V.hand, hd=getattr(V, 'dbg', ''),
                   cells={c.name: [int(c.full), rd(c.x), rd(c.y), rd(c.yaw), rd(c.top), rd(c.lump), rd(c.t_still, 2), rd(c.t_seen, 2), c.color, rd(c.t_col, 2), c.red, [rd(v) for v in c.sky] if c.sky else None] for c in V.cells},
                   ball=[rd(v, 4) for v in V.ball] if V.ball else None, noball=V.near_ball, emp=V.emp, hb=[rd(v, 4) for v in V.hb] if V.hb else None,
                   junk=[[rd(o['p'][0]), rd(o['p'][1])] for o in V.junk if o['n'] > 25 and t - o['t0'] > 4.0], duel=V.duel, robots={k: [rd(q['p'][0]), rd(q['p'][1]), rd(q.get('z', 0.0)), rd(q['t'], 2)] for k, q in V.trk.items() if q['on']})
        self.pub.publish(String(data=json.dumps(out)))


def main():
    name = next((a.split(':=')[1] for a in sys.argv if a.startswith('robot:=')), None) or os.environ['ROBOT']
    rclpy.init()
    n = Perceive(name)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise


if __name__ == '__main__':
    main()
