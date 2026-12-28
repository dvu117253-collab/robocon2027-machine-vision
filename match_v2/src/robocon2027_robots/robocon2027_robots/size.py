"""Kich thuoc robot theo luat 11.5-11.7: khi vuon het khong qua 1400 x 1000 x 1200 mm.
Dung chung: bo dieu khien (gioi han tay nang) va trong tai (do tu goc khop that)."""
import math

LMAX, WMAX, HMAX = 1.400, 1.000, 1.200
MARGIN = 0.005                                    # bo dieu khien giu thap hon luat bao nhieu
TOP = {'TR': 0.405, 'BR': 0.262}                  # dinh ngon kep cao hon tam dia
MAST = 0.685                                      # lidar / camera (co dinh tren than)
DISC0 = 0.07                                      # tam dia cao hon goc than khi L = 0


def role(name):
    return 'TR' if '_TR_' in name else 'BR'


def lift_cap(name, leg):
    """Tay duoc nang cao nhat bao nhieu (bien L) khi chan dang vuon dai leg."""
    return HMAX - MARGIN - DISC0 - TOP[role(name)] - max(leg, 0.0)


def measure(name, j):
    """(dai, rong, cao) tu goc khop do duoc; None neu chua du khop."""
    if 'lift_joint' not in j or 'leg1_joint' not in j:
        return None
    tr = role(name) == 'TR'
    out = 0.045
    if tr:                                         # nia do bong khi cho ra truoc
        out = max(math.sin(-j.get(f'{s}_fork_joint', 0.0)) * 0.1855 + 0.068 for s in ('left', 'right'))
    L = 0.3475 + max(0.3475, 0.10 + j['slide_joint'] + out)
    g = max(j[k] for k in ('left_finger_joint', 'right_finger_joint', 'right_upper_joint') if k in j)
    W = 2 * max(0.345, 0.15 + g + 0.042)
    H = max(MAST, 0.21 + j['lift_joint'] + TOP[role(name)]) + max(max(j[f'leg{i}_joint'] for i in (1, 2, 3, 4)), 0.0)
    return L, W, H
