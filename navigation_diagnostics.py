"""Geometry-only diagnostics; never modify or bypass Collision Monitor."""
import math


def floor_odom_bounds(layout):
    """The test floor is axis-aligned in odom for an unrotated spawn."""
    x, y, yaw = layout['robot1_spawn']
    if abs(yaw) > 1e-9:
        raise ValueError('Test floor bounds require robot1 spawn yaw=0')
    half = float(layout['floor_half_extent'])
    return (-half-x, half-x, -half-y, half-y)


def floor_margin(bounds, x, y):
    """Distance to the nearest outer floor edge; negative outside."""
    xmin, xmax, ymin, ymax = bounds
    return min(x-xmin, xmax-x, y-ymin, ymax-y)


def scan_stop_zone(scan, sensor_pose, polygon, min_points):
    """Count finite scan returns inside a convex configured stop polygon."""
    tx, ty, yaw = sensor_pose
    ca, sa = math.cos(yaw), math.sin(yaw)
    edges = list(zip(polygon, polygon[1:] + polygon[:1]))
    hits = []
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or not scan.range_min <= r <= scan.range_max:
            continue
        a = scan.angle_min + i * scan.angle_increment
        lx, ly = r * math.cos(a), r * math.sin(a)
        x, y = tx + ca * lx - sa * ly, ty + sa * lx + ca * ly
        cross = [(b[0]-p[0])*(y-p[1])-(b[1]-p[1])*(x-p[0]) for p, b in edges]
        if all(c >= -1e-9 for c in cross) or all(c <= 1e-9 for c in cross):
            hits.append((r, x, y))
    hits.sort()
    return {'hit_count': len(hits), 'min_points': min_points,
            'blocked': len(hits) >= min_points,
            'nearest_hits_base_m': [[round(x, 4), round(y, 4)] for _, x, y in hits[:5]]}
