"""Robot dimensions under rules 11.5-11.7: at most 1400 x 1000 x 1200 mm when fully extended.
Shared by the controller (lift limit) and the referee (measured from the true joint angles)."""
import math

LMAX, WMAX, HMAX = 1.400, 1.000, 1.200
MARGIN = 0.005                                    # margin the controller keeps below the rule
TOP = {'TR': 0.405, 'BR': 0.262}                  # top of the gripper fingers above the disc centre
MAST = 0.685                                      # lidar / camera (fixed on the body)
DISC0 = 0.07                                      # disc centre above the body origin when L = 0


def role(name):
    return 'TR' if '_TR_' in name else 'BR'


def lift_cap(name, leg):
    """How high the arm may be raised (variable L) while the legs are extended by leg."""
    return HMAX - MARGIN - DISC0 - TOP[role(name)] - max(leg, 0.0)


def measure(name, j):
    """(length, width, height) from the measured joint angles; None if some joints are missing."""
    if 'lift_joint' not in j or 'leg1_joint' not in j:
        return None
    tr = role(name) == 'TR'
    out = 0.045
    if tr:                                         # ball cradle when pointing forward
        out = max(math.sin(-j.get(f'{s}_fork_joint', 0.0)) * 0.1855 + 0.068 for s in ('left', 'right'))
    L = 0.3475 + max(0.3475, 0.10 + j['slide_joint'] + out)
    g = max(j[k] for k in ('left_finger_joint', 'right_finger_joint', 'right_upper_joint') if k in j)
    W = 2 * max(0.345, 0.15 + g + 0.042)
    H = max(MAST, 0.21 + j['lift_joint'] + TOP[role(name)]) + max(max(j[f'leg{i}_joint'] for i in (1, 2, 3, 4)), 0.0)
    return L, W, H
