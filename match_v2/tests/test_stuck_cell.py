"""Real scan from match loat7/04: cell TE recorded 14 cm off, both column faces outside the point search window. The cell must correct itself, otherwise BR waits for the whole match."""
import json
import os
import sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '../src/robocon2027_robots'))
from robocon2027_robots import vision as V  # noqa: E402
from robocon2027_robots.perceive_node import PoseBuf  # noqa: E402


def test_o_te_tu_sua():
    d = np.load(os.path.join(os.path.dirname(__file__), 'data/cell_TE_stuck.npz'))
    t = float(d['t'])
    v = V.Vision('robot_BR_blue')
    v.rays(*d['r'].shape)
    v.ins, v.j = PoseBuf(), json.loads(str(d['j']))
    c = next(c for c in v.cells if c.name == 'TE')
    c.full, c.x, c.y, c.yaw, c.top, c.t_still, c.t_seen, c.P = True, 3.499, -0.940, -0.016, 1.3, t, t, np.diag([1e-5] * 3)
    for k in range(8):
        v.ins.add(t + 0.08 * k, d['p'], float(d['yaw']), d['R'])
        assert v.scan(t + 0.08 * k, d['r'].astype(float))
    assert abs(c.x - 3.378) < 0.01 and abs(c.y + 1.017) < 0.01      # true position (Gazebo): 3.378, -1.017
    assert not c.busy and v.t - c.t_still > 0.30                    # BR considers it 'settled' and can take it


def test_cot_kho_lech_tu_sua():
    """Match loat9/10: cell E00 recorded 66 mm off, TR's arm nudged the column over when extending. When close (2.25 m) it must pull itself back to the real place."""
    d = np.load(os.path.join(os.path.dirname(__file__), 'data/cell_E00_off.npz'))
    t = float(d['t'])
    v = V.Vision('robot_TR_blue')
    v.rays(*d['r'].shape)
    v.ins, v.j = PoseBuf(), json.loads(str(d['j']))
    for c in v.cells:
        q = json.loads(str(d['o'])).get(c.name)
        if q:
            c.full, c.x, c.y, c.yaw, c.top = bool(q[0]), *q[1:5]
    c = next(c for c in v.cells if c.name == 'E00')
    c.P = np.diag([1e-5] * 3)
    assert abs(c.x - 5.315) > 0.05
    for k in range(5):
        v.ins.add(t + 0.08 * k, d['p'], float(d['yaw']), d['R'])
        assert v.scan(t + 0.08 * k, d['r'].astype(float))
    assert abs(c.x - 5.315) < 0.012 and abs(c.y - 4.675) < 0.012     # true position in Gazebo


def test_khoi_sky_slipped_in_hand():
    """Match video_hai_doi2: a Sky block slipped 78 mm (true position in Gazebo) in TR's gripper. It must be measured and compensated, otherwise the stack is misaligned, the upper block falls and TR runs over it and tips."""
    d = np.load(os.path.join(os.path.dirname(__file__), 'data/sky_slipped_in_hand.npz'))
    t = float(d['t'])
    v = V.Vision('robot_TR_blue')
    v.rays(*d['r'].shape)
    v.ins, v.j = PoseBuf(), json.loads(str(d['j']))
    v.ins.add(t, d['p'], float(d['yaw']), d['R'])
    assert v.scan(t, d['r'].astype(float))
    assert v.hand and abs(v.hand[0] - 0.078) < 0.006
