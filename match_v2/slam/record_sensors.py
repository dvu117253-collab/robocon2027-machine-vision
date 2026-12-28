#!/usr/bin/env python3
"""Record the raw sensors of both robots during a match for SLAM: 3D lidar range images, IMU, joint angles.
The true robot pose from Gazebo is stored in a separate file (truth.npz) and is only used to measure errors.
Usage (ROS environment as in run_match.sh, before the match starts): record_sensors.py OUT_DIR [red|blue]"""
import json
import os
import sys
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, JointState, PointCloud2
from std_msgs.msg import String
from robocon2027_robots.world import Blocks

out, team = sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else 'red'
os.makedirs(out, exist_ok=True)
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
rclpy.init()
node = rclpy.create_node('record_sensors')
R = ('TR', 'BR')
imu, scan, js, truth, end, clock = {r: [] for r in R}, {r: [] for r in R}, {r: {} for r in R}, {r: [] for r in R}, [], [0.0]
B = Blocks(node, hz=60)


def robot(r):
    n = f'/robot_{r}_{team}'

    def on_imu(m):
        o, w, a = m.orientation, m.angular_velocity, m.linear_acceleration
        imu[r].append((st(m), o.x, o.y, o.z, o.w, w.x, w.y, w.z, a.x, a.y, a.z))
        q = B.p.get(n[1:])
        if q and (not truth[r] or truth[r][-1][1:] != q):
            truth[r].append((st(m), *q))

    def on_scan(m):
        a = np.frombuffer(m.data, np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3, 'offsets': [f.offset for f in m.fields[:3]], 'itemsize': m.point_step}))
        with np.errstate(invalid='ignore', over='ignore'):
            d = np.sqrt(a['x'].astype(float) ** 2 + a['y'].astype(float) ** 2 + a['z'].astype(float) ** 2).reshape(m.height, m.width)
        scan[r].append((st(m), (np.where(np.isfinite(d), d, 0.0) * 4000).astype(np.uint16), json.dumps(js[r])))       # 0.25 mm units
    node.create_subscription(Imu, n + '/imu', on_imu, QoSProfile(depth=200))
    node.create_subscription(PointCloud2, n + '/scan/points', on_scan, QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(JointState, n + '/joint_states', lambda m: js[r].update({k.split('/')[-1]: round(v, 4) for k, v in zip(m.name, m.position)}), 5)


def score(m):
    e = json.loads(m.data).get('elapsed_sec', 0.0)
    if e >= 179.9:
        end.append(1)
    if e > 0 and imu['TR']:
        clock.append(imu['TR'][-1][0] - e)


for r in R:
    robot(r)
node.create_subscription(String, '/competition/scoreboard', score, 10)
try:
    while rclpy.ok() and not end:
        rclpy.spin_once(node, timeout_sec=0.5)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
for r in R:
    np.savez_compressed(f'{out}/{r}.npz', imu=np.array(imu[r]), t=np.array([s[0] for s in scan[r]]), rng=np.array([s[1] for s in scan[r]]), js=np.array([s[2] for s in scan[r]]), t0=np.median(clock[1:] or [0.0]))
np.savez_compressed(f'{out}/truth.npz', **{r: np.array(truth[r]) for r in R})
print({r: (len(imu[r]), len(scan[r]), len(truth[r])) for r in R}, flush=True)
