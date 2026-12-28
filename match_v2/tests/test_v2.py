"""Tests without Gazebo: camera image processing and the size limits of the rules."""
import math, os, sys
import cv2, numpy as np, pytest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'robocon2027_robots'))
from robocon2027_robots import camera, size
from robocon2027_robots.locate import Rz

RED, BLUE, YEL, GREY, ORANGE = (215, 30, 30), (30, 45, 215), (230, 210, 20), (120, 120, 120), (255, 128, 13)


def paint(I, view, P, col):
    q = view.project(P)
    assert q is not None
    cv2.fillConvexPoly(I, np.round(q).astype(np.int32), col)


def noisy(I, seed=0):
    r = np.random.default_rng(seed)
    return np.clip(cv2.GaussianBlur(I, (3, 3), 0) + r.normal(0, 8, I.shape), 0, 255).astype(np.uint8)


def look(yaw=0.0, p=(0, 0, 0)):
    return camera.View(Rz(yaw), np.array(p, float))


@pytest.mark.parametrize('w', [(1, 0), (-1, 0), (0, 1), (0, -1)])
@pytest.mark.parametrize('yaw', [0.0, 0.4, -0.5])
def test_sky_on_ground_red_half_direction(w, yaw):
    v, I = look(), np.full((480, 640, 3), GREY, np.uint8)
    x, y, h = 1.0, 0.35, 0.1
    c, s = math.cos(yaw), math.sin(yaw)
    P = lambda L: [(x + c * a - s * b, y + s * a + c * b, 0.2) for a, b in L]
    paint(I, v, P([(-h, -h), (h, -h), (h, h), (-h, h)]), BLUE)
    paint(I, v, P([(0, -h), (h, -h), (h, h), (0, h)] if w == (1, 0) else [(-h, -h), (0, -h), (0, h), (-h, h)] if w == (-1, 0)
                  else [(-h, 0), (h, 0), (h, h), (-h, h)] if w == (0, 1) else [(-h, -h), (h, -h), (h, 0), (-h, 0)]), RED)
    assert camera.sky_top(camera.segment(noisy(I)), v, x, y, yaw, 0.2)[0] == w


@pytest.mark.parametrize('up,want', [(RED, 1), (BLUE, -1)])
def test_sky_on_tower_colour_up(up, want):
    v, I = look(), np.full((480, 640, 3), GREY, np.uint8)
    q = lambda z0, z1: [(1.4, -0.1, z1), (1.4, 0.1, z1), (1.4, 0.1, z0), (1.4, -0.1, z0)]
    paint(I, v, q(0.7, 0.8), BLUE if up == RED else RED)
    paint(I, v, q(0.8, 0.9), up)
    assert camera.sky_side(camera.segment(noisy(I)), v, 1.5, 0.0, 0.0, 0.9)[0] == want


def test_single_colour_or_grey_face_is_not_a_reading():
    v = look()
    for col in (RED, GREY, ORANGE):
        I = np.full((480, 640, 3), GREY, np.uint8)
        paint(I, v, [(1.4, -0.1, 0.9), (1.4, 0.1, 0.9), (1.4, 0.1, 0.7), (1.4, -0.1, 0.7)], col)
        assert camera.sky_side(camera.segment(noisy(I)), v, 1.5, 0.0, 0.0, 0.9)[0] == 0


def test_orange_gripper_is_not_red():
    assert camera.segment(np.full((40, 40, 3), ORANGE, np.uint8))['red'].max() == 0


@pytest.mark.parametrize('col,want', [(RED, 1), (BLUE, -1), (GREY, 0)])
def test_earth_column_team(col, want):
    v, I = look(), np.full((480, 640, 3), GREY, np.uint8)
    paint(I, v, [(1.825, -0.175, 0.7), (1.825, 0.175, 0.7), (1.825, 0.175, 0.0), (1.825, -0.175, 0.0)], col)
    assert camera.column(camera.segment(noisy(I)), v, 2.0, 0.0, 0.0, 0.03, 0.67)[0] == want


@pytest.mark.parametrize('p', [(1.5, 0.2, 0.5), (2.5, -0.4, 0.56), (1.2, 0.6, 0.4)])
def test_ball_position_from_one_colour_image(p):
    v = look()
    yy, xx = np.mgrid[0:480, 0:640]                     # draw the sphere geometrically: rays that hit the sphere are yellow
    d = np.stack([np.ones_like(xx, float), (320 - xx) / camera.F, (240 - yy) / camera.F], 2)
    d /= np.linalg.norm(d, axis=2, keepdims=True)
    o = (np.array(p) - v.O) @ v.R
    b = d @ o
    I = np.full((480, 640, 3), GREY, np.uint8)
    I[(o @ o - b * b < camera.BALL_R ** 2)] = YEL
    B = camera.balls(camera.segment(noisy(I)), v)
    assert len(B) == 1 and math.dist(B[0][0], p) < 0.05 * np.linalg.norm(o)
    assert camera.yellow_at(camera.segment(I), v, p) > 0.95 and camera.yellow_at(camera.segment(I), v, (p[0], p[1] - 0.5, p[2])) < 0.05


def test_face_outside_image_gives_none():
    M = camera.segment(np.full((480, 640, 3), GREY, np.uint8))
    assert camera.sky_top(M, look(), -2.0, 0.0, 0.0, 0.2) == (None, None)


J = dict(lift_joint=0.0, slide_joint=0.0, left_finger_joint=0.0, right_finger_joint=0.0, right_upper_joint=0.0, leg1_joint=0.0, leg2_joint=0.0, leg3_joint=0.0, leg4_joint=0.0)


@pytest.mark.parametrize('r', ['robot_TR_red', 'robot_BR_blue'])
def test_lift_cap_keeps_robot_legal_for_every_leg_length(r):
    for leg in np.linspace(0, 0.445, 20):
        L = max(size.lift_cap(r, leg), 0.0)
        H = size.measure(r, dict(J, lift_joint=L - 0.14, leg3_joint=leg))[2]
        assert H <= size.HMAX or L == 0.0 and H <= size.HMAX


def test_setup_box_and_reach_are_legal():
    for r in ('robot_TR_red', 'robot_BR_red'):
        q = size.measure(r, dict(J, lift_joint=-0.14))
        assert max(q) <= 0.700
        assert size.measure(r, dict(J, slide_joint=0.77))[0] <= size.LMAX
