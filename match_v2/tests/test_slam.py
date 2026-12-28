"""SLAM without Gazebo: scan matching must find a known offset, and the occupancy grid must forget an object that was taken away."""
import os
import sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '../slam'))
import slam


def room(n, rs):
    """Random points and normals on the floor and two walls."""
    k = n // 3
    F = np.column_stack([rs.uniform(-3, 3, k), rs.uniform(-3, 3, k), np.zeros(k)])
    X = np.column_stack([np.full(k, 3.0), rs.uniform(-3, 3, k), rs.uniform(0, 1, k)])
    Y = np.column_stack([rs.uniform(-3, 3, k), np.full(k, 3.0), rs.uniform(0, 1, k)])
    return np.vstack([F, X, Y]), np.repeat([[0, 0, 1.0], [-1.0, 0, 0], [0, -1.0, 0]], k, 0)


def test_scan_matching_finds_offset():
    rs = np.random.default_rng(1)
    M = slam.Map()
    M.add(*room(30000, rs), 0.0)
    W, N = room(3000, rs)
    true = np.array([0.40, -0.25, 0.02, 0.30])
    R = slam.Rz(true[3])
    B = (W - true[:3]) @ R + rs.normal(0, 0.005, W.shape)
    x, _, n = M.fit(B, N @ R, true + [0.04, -0.03, 0.01, 0.015])
    assert n > 2000 and np.abs(x - true).max() < 0.003


def test_removed_block_disappears():
    G, O = slam.Grid(), np.array([0.0, 0.0, 0.5])
    y = np.linspace(-0.3, 0.3, 200)
    block, wall = np.column_stack([np.full(200, 2.0), y, np.full(200, 0.5)]), np.column_stack([np.full(200, 4.0), 2 * y, np.full(200, 0.5)])
    i = G.idx(np.array([[2.0, 0.0, 0.5]]))[0]
    for _ in range(4):
        G.add(O, block)
    assert G.L[tuple(i)] > 1.5
    for _ in range(12):
        G.add(O, wall)
    assert G.L[tuple(i)] < 0
