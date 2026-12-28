"""record.py OUT.mp4 : records the arena camera (Gazebo topic /film_camera/image) to a video in simulation time; stop with SIGINT/SIGTERM.
The simulation time of the first frame is written to OUT.txt. Missing frames are filled by repeating the previous one, so the video always runs at the true speed of the match.
Reads directly from Gazebo (not through ROS) and encodes with OpenCV + GStreamer (x264): no ffmpeg needed."""
import queue
import signal
import sys
import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

FPS = 25
Q, stop = queue.Queue(200), []


def mo(ten, w, h, q):
    """x264 writer through GStreamer; q: quantizer (small = better quality)."""
    v = cv2.VideoWriter(f'appsrc ! videoconvert ! video/x-raw,format=I420 ! x264enc pass=quant quantizer={q} speed-preset=veryfast key-int-max=50 ! video/x-h264,profile=high ! h264parse ! mp4mux faststart=true ! filesink location="{ten}"',
                        cv2.CAP_GSTREAMER, 0, float(FPS), (w, h))
    assert v.isOpened(), 'cannot open the video writer (is gstreamer1.0-plugins-ugly missing?)'
    return v


def nhan(m):
    try:
        Q.put_nowait((m.header.stamp.sec + m.header.stamp.nsec * 1e-9, m.width, m.height, m.data))
    except queue.Full:
        pass


if __name__ == '__main__':
    out = sys.argv[1]
    nd = Node()
    nd.subscribe(Image, '/film_camera/image', nhan)
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *a: stop.append(1))
    v, t0, n, got = None, 0.0, 0, 0
    while not stop or not Q.empty():
        try:
            t, w, h, d = Q.get(timeout=0.2)
        except queue.Empty:
            continue
        if v is None:
            v, t0 = mo(out, w, h, 18), t
            open(out[:-3] + 'txt', 'w').write('%.3f\n' % t)
            print('recording started, simulation time %.2f' % t, flush=True)
        I = np.frombuffer(d, np.uint8).reshape(h, w, 3)[:, :, ::-1].copy()
        k = max(round((t - t0) * FPS) + 1 - n, 0)
        for _ in range(k):
            v.write(I)
        n, got = n + k, got + 1
    if v is not None:
        v.release()
    print('done: %d frames (%d real frames), %.1f s' % (n, got, n / FPS), flush=True)
