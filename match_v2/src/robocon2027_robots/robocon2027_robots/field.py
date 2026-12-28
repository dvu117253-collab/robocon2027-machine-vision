"""Field geometry in the "red" frame (red team x<0). The blue team mirrors x -> -x."""
import math

L1, L2 = 0.6, 0.9
EB, SB = 0.35, 0.20

def terrain(x, y):
    """Floor height at (x, y) from the instructor's field mesh (the two teams are symmetric)."""
    ax, ay = abs(x), abs(y)
    if ax <= 1.497 and ay <= 1.497:
        return L2
    if ax <= 1.797 and ay <= 0.5:
        return 0.75
    if ax <= 3.0 and ay <= 3.0:
        if ay >= 2.955 or (ax >= 2.952 and not -1.80 < y < -0.79):   # L1 edge strip, 50 mm high
            return L1 + 0.05
        if ax > 2.975:                                 # collision mesh seams of the Transfer: lift each axle slightly
            return L1 + 0.012
        return L1
    if ax <= 3.997:
        if -1.797 <= y <= -0.795:
            return L1 + (0.012 if ax < 3.017 else 0.0)
        if -0.795 < y <= 2.71:                       # ramp
            return L1 * (2.705 - y) / 3.5 if y < 2.705 else 0.0
        if -2.1 <= y < -1.797:
            return 0.45
        if -2.4 <= y < -2.1:
            return 0.30
        if -2.698 <= y < -2.4:
            return 0.15
    return 0.0

# Earth blocks: columns (ix 0..4, iy 0..1), 2 layers per column
def earth_col(ix, iy):
    return (-5.325 + 0.41 * ix, 4.675 + 0.50 * iy)

# Sky: (column, row) -> direction of the RED half (unit vector) in the red frame
_SKY = [(0, 0, 'h', 'r'), (2, 0, 'v', 'b'), (4, 0, 'h', 'b'), (1, 1, 'v', 'r'), (3, 1, 'v', 'r'),
        (0, 2, 'h', 'b'), (4, 2, 'h', 'r'), (1, 3, 'v', 'b'), (3, 3, 'v', 'b'),
        (0, 4, 'h', 'r'), (2, 4, 'v', 'r'), (4, 4, 'h', 'b')]

def sky_blocks():
    out = {}
    for i, (c, r, sp, first) in enumerate(_SKY, 1):
        s = 1 if first == 'r' else -1
        d = (-s, 0) if sp == 'v' else (0, s)
        out[(c, r)] = dict(idx=i, x=-0.4 + 0.2 * c, y=-4.65 + 0.2 * r, own=d)
    return out

SPOTS = {
    'L2S': (-1.25, -1.25, L2), 'L2N': (-1.25, 1.25, L2),
    'L2S2': (1.25, -1.25, L2), 'L2N2': (1.25, 1.25, L2),
    'L1S': (-2.71, -2.71, L1), 'L1N': (-2.71, 2.71, L1),
    'C_S': (0.0, -2.71, L1), 'C_N': (0.0, 2.71, L1),
}
PILLAR = (0.0, 0.0, 1.7)
MUSTIKA = (0.0, 4.25, 0.5)

def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi
