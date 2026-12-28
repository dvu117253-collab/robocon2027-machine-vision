#!/usr/bin/env python3
"""Record what the robots' image processing works with during a match: raw camera images, robot pose, blocks found by the lidar.
Usage (match running, same ROS environment as run_match.sh): record_camera.py OUT_DIR [red|blue]. Stops at time-out. Then: vision_demo.py OUT_DIR"""
import json
import os
import sys
import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import String

out, team = sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else 'red'
os.makedirs(out, exist_ok=True)
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
last, clock, end = {'t': 0.0}, open(f'{out}/clock.jsonl', 'w', buffering=1), []
rclpy.init()
node = rclpy.create_node('record_camera')


def score(m):
    q = json.loads(m.data)
    if 'elapsed_sec' in q:
        clock.write(json.dumps([last['t'], q['elapsed_sec']]) + '\n')
        if q['elapsed_sec'] >= 179.9:
            end.append(1)


def robot(r):
    f = {k: open(f'{out}/{r}_{k}.jsonl', 'w') for k in ('pose', 'percept')}

    def image(m):
        I = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        cv2.imwrite(f'{out}/{r}_{st(m):07.2f}.png', I[:, :, ::-1], [cv2.IMWRITE_PNG_COMPRESSION, 1])
        last['t'] = st(m)

    def pose(m):
        p, o = m.pose.position, m.pose.orientation
        f['pose'].write(json.dumps([round(st(m), 4), p.x, p.y, p.z, o.x, o.y, o.z, o.w]) + '\n')
    n = f'/robot_{r}_{team}'
    node.create_subscription(Image, n + '/camera/image', image, 2)
    node.create_subscription(PoseStamped, n + '/pose_est', pose, QoSProfile(depth=100))
    node.create_subscription(String, n + '/percept', lambda m: f['percept'].write(m.data + '\n'), 10)


for r in ('TR', 'BR'):
    robot(r)
node.create_subscription(String, '/competition/scoreboard', score, 10)
try:
    while rclpy.ok() and not end:
        rclpy.spin_once(node, timeout_sec=0.5)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
