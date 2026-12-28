"""Reads the blocks' true positions from Gazebo (only for the referee and measurements, the robots do NOT use it).
ros_gz_bridge drops the names, so the name list is fetched once with `gz topic` and matched by order."""
import json, math, subprocess, threading, time
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

TOPIC = '/world/robocon2027/dynamic_pose/info'

class Blocks:
    def __init__(self, node, hz=0):
        self.gap, self.next = (1.0 / hz if hz else 0.0), 0.0
        self.p, self.names, self.busy, self.t = {}, None, False, 0.0
        node.create_subscription(TFMessage, TOPIC, self.raw, 1, raw=True)
    def raw(self, b):
        # decoding TF is heavy (~50 frames): do it only as often as needed so the control loop is not delayed
        t = time.monotonic()
        if t >= self.next:
            self.next = t + self.gap
            self.cb(deserialize_message(b, TFMessage))
    def _fetch(self):
        try:
            o = subprocess.run(['gz', 'topic', '-e', '-n', '1', '--json-output', '-t', TOPIC], capture_output=True, text=True, timeout=8).stdout
            self.names = [q.get('name', '') for q in json.loads(o.strip().splitlines()[-1])['pose']]
        except Exception as e:
            print('Blocks: block names not available yet', type(e).__name__, flush=True)
        self.busy = False
    def cb(self, m):
        if self.names is None or len(self.names) != len(m.transforms):
            if not self.busy:
                self.busy = True
                threading.Thread(target=self._fetch, daemon=True).start()
            return
        for n, t in zip(self.names, m.transforms):
            if n.startswith('cube_') or n.startswith('mustika') or n.startswith('robot_'):
                a, q = t.transform.translation, t.transform.rotation
                self.p[n] = (a.x, a.y, a.z, q.x, q.y, q.z, q.w)
    def axis(self, n, v):
        _, _, _, x, y, z, w = self.p[n]
        a, b, c = v
        tx, ty, tz = 2*(y*c - z*b), 2*(z*a - x*c), 2*(x*b - y*a)
        return (a + w*tx + y*tz - z*ty, b + w*ty + z*tx - x*tz, c + w*tz + x*ty - y*tx)
    def show(self, *names):
        return ' '.join('%s(%.3f %.3f %.3f up%.2f yw%.0f)' % ((n[5:],) + self.p[n][:3] + (self.axis(n, (0, 0, 1))[2], math.degrees(math.atan2(self.axis(n, (1, 0, 0))[1], self.axis(n, (1, 0, 0))[0])))) for n in names if n in self.p)
