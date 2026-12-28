"""quay.py RA.mp4 : ghi anh may quay trong san (topic Gazebo /may_quay/image) thanh video theo gio mo phong, tat bang SIGINT/SIGTERM.
Gio mo phong cua khung dau ghi vao RA.txt. Khung nao toi thieu thi lap lai khung truoc nen video luon dung toc do that cua tran.
Doc thang tu Gazebo (khong qua ROS), nen video bang OpenCV + GStreamer (x264): khong can ffmpeg."""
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
    """Bo ghi x264 qua GStreamer; q: muc nen (nho = dep)."""
    v = cv2.VideoWriter(f'appsrc ! videoconvert ! video/x-raw,format=I420 ! x264enc pass=quant quantizer={q} speed-preset=veryfast key-int-max=50 ! video/x-h264,profile=high ! h264parse ! mp4mux faststart=true ! filesink location="{ten}"',
                        cv2.CAP_GSTREAMER, 0, float(FPS), (w, h))
    assert v.isOpened(), 'khong mo duoc bo ghi video (thieu goi gstreamer1.0-plugins-ugly?)'
    return v


def nhan(m):
    try:
        Q.put_nowait((m.header.stamp.sec + m.header.stamp.nsec * 1e-9, m.width, m.height, m.data))
    except queue.Full:
        pass


if __name__ == '__main__':
    out = sys.argv[1]
    nd = Node()
    nd.subscribe(Image, '/may_quay/image', nhan)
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
            print('bat dau quay, gio mo phong %.2f' % t, flush=True)
        I = np.frombuffer(d, np.uint8).reshape(h, w, 3)[:, :, ::-1].copy()
        k = max(round((t - t0) * FPS) + 1 - n, 0)
        for _ in range(k):
            v.write(I)
        n, got = n + k, got + 1
    if v is not None:
        v.release()
    print('xong: %d khung (%d khung that), %.1f s' % (n, got, n / FPS), flush=True)
