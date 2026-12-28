#!/usr/bin/env python3
"""Live view of what the robots see: left = camera image with the recognition results, right = HSV colour masks.
Run in a second terminal while a match is running: bash tools/watch_camera.sh [red|blue]      (q or Esc closes it)"""
import sys
import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image
from robocon2027_robots import camera

team = sys.argv[1] if len(sys.argv) > 1 else 'red'
COL = dict(red=(50, 50, 235), blue=(240, 110, 50), yellow=(40, 220, 240))
img = {}


def text(I, s):
    cv2.rectangle(I, (0, 0), (14 + 11 * len(s), 30), (40, 40, 40), -1)
    cv2.putText(I, s, (7, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)


def row(r, k):
    """k: 'image' (raw, for the masks) or 'result' (with the drawings)."""
    m = img.get((r, k))
    if m is None:
        I = np.full((camera.H, camera.W, 3), 40, np.uint8)
        text(I, f'{r}: waiting for images')
        return I
    I = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    if k == 'result':
        I = I[:, :, ::-1].copy()
        text(I, f'{r}: recognition')
        return I
    out = np.full_like(I, 30)
    for c, M in camera.segment(I).items():
        out[M > 0] = COL[c]
    text(out, f'{r}: red / blue / yellow masks')
    return out


rclpy.init()
node = rclpy.create_node('watch_camera')
for r in ('TR', 'BR'):
    for k in ('image', 'result'):
        node.create_subscription(Image, f'/robot_{r}_{team}/camera/{k}', lambda m, a=(r, k): img.__setitem__(a, m), 1)
win = 'Robot cameras'
cv2.namedWindow(win, cv2.WINDOW_NORMAL)
cv2.resizeWindow(win, 1120, 840)
try:
    while rclpy.ok():
        for _ in range(8):
            rclpy.spin_once(node, timeout_sec=0.02)
        cv2.imshow(win, np.vstack([np.hstack([row(r, 'result'), row(r, 'image')]) for r in ('TR', 'BR')]))
        if cv2.waitKey(1) & 255 in (27, ord('q')) or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
            break
except KeyboardInterrupt:
    pass
