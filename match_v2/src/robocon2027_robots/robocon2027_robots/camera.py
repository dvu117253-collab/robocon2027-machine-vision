"""Image processing for an ordinary colour camera (no depth image).
Chain: denoise -> HSV -> colour thresholds -> morphological opening/closing -> contours / centroids of the colour regions.
Sky block: perspective transform (homography) of the block face to a square front view, then compare the centroids of the red and blue halves.
Mustika ball: yellow contour, circularity, distance computed from the known radius.
Pure OpenCV + numpy, no ROS dependency, so it can be tested on recorded images."""
import math
import cv2
import numpy as np

W, H, F = 640, 480, 320 / math.tan(0.8)
MOUNT, PITCH = np.array([-0.12, 0.28, 0.66]), 0.20      # camera position and downward tilt on the body (same as in the urdf)
N = 48                                                  # side of the block face image after rectification
SQ = np.array([[0, 0], [N, 0], [N, N], [0, N]], np.float32)
KER = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
BALL_R = 0.105


def segment(I):
    """RGB image -> red / blue / yellow masks (0, 255)."""
    hsv = cv2.cvtColor(cv2.GaussianBlur(I, (3, 3), 0), cv2.COLOR_RGB2HSV)
    red = cv2.inRange(hsv, (0, 110, 45), (8, 255, 255)) | cv2.inRange(hsv, (171, 110, 45), (180, 255, 255))      # the orange TR arm (hue 14) does not pass
    out = dict(red=red, blue=cv2.inRange(hsv, (105, 110, 40), (130, 255, 255)), yellow=cv2.inRange(hsv, (22, 110, 60), (36, 255, 255)))
    return {k: cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_OPEN, KER), cv2.MORPH_CLOSE, KER) for k, m in out.items()}


class View:
    """Camera at position p with rotation R (body -> field) at capture time: projects field points into the image."""
    def __init__(self, R, p):
        c, s = math.cos(PITCH), math.sin(PITCH)
        self.R, self.O = R @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]), R @ MOUNT + p

    def project(self, P):
        """Field points (n, 3) -> pixels (n, 2); None if a point is behind the camera or outside the image."""
        D = (np.asarray(P, float) - self.O) @ self.R
        if (D[:, 0] < 0.15).any():
            return None
        q = np.column_stack([W / 2 - F * D[:, 1] / D[:, 0], H / 2 - F * D[:, 2] / D[:, 0]])
        return q if (q >= 1).all() and (q[:, 0] <= W - 2).all() and (q[:, 1] <= H - 2).all() else None

    def ray(self, u, v):
        d = self.R @ np.array([1.0, (W / 2 - u) / F, (H / 2 - v) / F])
        return d / np.linalg.norm(d)


def rectify(mask, quad):
    """Rectify a quadrilateral (4 image corners) to an N x N square. None if the face is too small / too flat."""
    q = np.asarray(quad, np.float32)
    side = np.linalg.norm(q - np.roll(q, -1, 0), axis=1)
    if cv2.contourArea(q) < 60 or side.min() < 4.5:
        return None
    return cv2.warpPerspective(mask, cv2.getPerspectiveTransform(q, SQ), (N, N), flags=cv2.INTER_LINEAR) > 127


def halves(M, quad):
    """Two-colour block face: vector (unit: block side) from the centroid of the blue half to that of the red half; None if the halves are unclear."""
    r, b = rectify(M['red'], quad), rectify(M['blue'], quad)
    if r is None:
        return None
    m = N // 12                                         # drop the border: it mixes in the colour of the neighbouring block
    r, b = r[m:-m, m:-m], b[m:-m, m:-m]
    fr, fb = r.mean(), b.mean()
    if not (0.25 < fr < 0.70 and 0.25 < fb < 0.70 and fr + fb > 0.70):
        return None
    cr, cb = (np.array([q[1].mean(), q[0].mean()]) for q in (np.nonzero(r), np.nonzero(b)))
    d = (cr - cb) / N
    return d if 0.30 < np.linalg.norm(d) < 0.60 and min(abs(d)) < 0.35 * max(abs(d)) else None


def sky_top(M, view, x, y, yaw, top, h=0.10):
    """Sky block lying with both colours up: direction the red half points to, (+-1, 0) / (0, +-1) along the block axes (less than 45 degrees off the field axes)."""
    a = (yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4
    c, s = math.cos(a), math.sin(a)
    P = [(x + c * u - s * v, y + s * u + c * v, top) for u, v in ((-h, -h), (h, -h), (h, h), (-h, h))]      # horizontal axis of the rectified image = u, vertical = v
    q = view.project(P)
    d = None if q is None else halves(M, q)
    if d is None:
        return None, q
    return ((int(np.sign(d[0])), 0) if abs(d[0]) > abs(d[1]) else (0, int(np.sign(d[1])))), q


def side_face(view, x, y, yaw, z0, z1, h):
    """4 corners (top left, top right, bottom right, bottom left) of the vertical face that looks at the camera."""
    f = math.atan2(view.O[1] - y, view.O[0] - x)
    a = round((f - yaw) / (math.pi / 2)) * math.pi / 2 + yaw
    n, t = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    c = np.array([x, y]) + n * h
    return view.project([(*(c + k * t * h), z) for k, z in ((-1, z1), (1, z1), (1, z0), (-1, z0))])


def sky_side(M, view, x, y, yaw, top, h=0.10):
    """Sky block on top of a tower: +1 red up, -1 blue, 0 unclear."""
    q = side_face(view, x, y, yaw, top - 2 * h, top, h)
    d = None if q is None else halves(M, q)
    return (0 if d is None or abs(d[1]) < abs(d[0]) else -int(np.sign(d[1]))), q


def column(M, view, x, y, yaw, z0, z1, h=0.175):
    """Which team an Earth column belongs to: +1 red, -1 blue, 0 unclear (occluded)."""
    q = side_face(view, x, y, yaw, z0, z1, h)
    if q is None:
        return 0, q
    r, b = rectify(M['red'], q), rectify(M['blue'], q)
    if r is None:
        return 0, q
    r, b = r.mean(), b.mean()
    return (1 if r > 0.6 and b < 0.1 else -1 if b > 0.6 and r < 0.1 else 0), q


def balls(M, view):
    """Mustika ball: [(estimated field position x, y, z), (u, v, r)] for each sufficiently round yellow region."""
    out = []
    for c in cv2.findContours(M['yellow'], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        A = cv2.contourArea(c)
        if A < 60:
            continue
        (u, v), r = cv2.minEnclosingCircle(c)
        if A / (math.pi * r * r) < 0.70 or u - r < 1 or u + r > W - 2 or v - r < 1 or v + r > H - 2:
            continue
        r = math.sqrt(A / math.pi)
        d = view.ray(u, v)
        cs = float(d @ view.R[:, 0])                    # off the optical axis: a sphere looks larger than 1/cos^1.5
        out.append((view.O + d * (F * BALL_R / (r * cs ** 1.5) / 1.0), (u, v, r)))
    return out


def yellow_at(M, view, p):
    """Fraction of yellow pixels inside the circle that the ball at p would cover; None if not fully inside the image."""
    q = view.project([p])
    if q is None:
        return None
    r = 0.7 * F * BALL_R / max(np.linalg.norm(np.asarray(p) - view.O), 0.2)
    u, v = q[0]
    if u - r < 1 or v - r < 1 or u + r > W - 2 or v + r > H - 2 or r < 3:
        return None
    k = np.zeros((H, W), np.uint8)
    cv2.circle(k, (int(round(u)), int(round(v))), int(r), 255, -1)
    return float((M['yellow'][k > 0] > 0).mean())
