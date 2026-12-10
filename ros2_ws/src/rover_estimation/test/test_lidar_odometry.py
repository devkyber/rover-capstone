import math

import numpy as np

from rover_estimation.lidar_odometry import LidarOdomConfig, scan_points, scan_velocity

CFG = LidarOdomConfig(decimate=1)


def cast(walls, pose, n=360):
    """Ranges from pose (x, y, yaw) to polyline walls (list of (x0, y0, x1, y1))."""
    x, y, th = pose
    a = np.linspace(-math.pi, math.pi, n, endpoint=False)
    r = np.full(n, np.inf)
    for i, ang in enumerate(a):
        d = np.array([math.cos(ang + th), math.sin(ang + th)])
        for x0, y0, x1, y1 in walls:
            e = np.array([x1 - x0, y1 - y0])
            M = np.array([d, -e]).T
            if abs(np.linalg.det(M)) < 1e-9:
                continue
            s, u = np.linalg.solve(M, np.array([x0 - x, y0 - y]))
            if s > 0 and 0 <= u <= 1:
                r[i] = min(r[i], s)
    return r, -math.pi, 2 * math.pi / n


ROOM = [(0, 0, 4, 0), (4, 0, 4, 3), (4, 3, 0, 3), (0, 3, 0, 0), (2.5, 1.0, 2.8, 1.0), (2.8, 1.0, 2.8, 1.4)]


def pts(walls, pose):
    r, a0, da = cast(walls, pose)
    return scan_points(r, a0, da, CFG)


def test_forward_motion_in_a_room():
    v, why = scan_velocity(pts(ROOM, (1.5, 1.5, 0.0)), pts(ROOM, (1.52, 1.5, 0.0)), 0.2, CFG)
    assert v is not None, why
    assert abs(v[0] - 0.10) < 0.01 and abs(v[1]) < 0.01 and abs(v[2]) < 0.02


def test_sideways_and_turning():
    th = math.radians(3)
    v, why = scan_velocity(pts(ROOM, (1.5, 1.5, 0.0)), pts(ROOM, (1.5, 1.51, th)), 0.2, CFG, guess=(0, 0.05, 0.2))
    assert v is not None, why
    assert abs(v[1] - 0.05) < 0.01 and abs(v[2] - th / 0.2) < 0.03


def test_wedged_wheels_spinning_but_room_still():
    # odometry guess says 0.1 m/s forward; the scan says the rover did not move
    p = pts(ROOM, (1.5, 1.5, 0.0))
    v, why = scan_velocity(p, p, 0.2, CFG, guess=(0.1, 0.0, 0.0))
    assert v is not None and math.hypot(v[0], v[1]) < 0.01


def test_corridor_is_degenerate():
    corridor = [(-10, -0.8, 10, -0.8), (-10, 0.8, 10, 0.8)]
    v, why = scan_velocity(pts(corridor, (0, 0, 0)), pts(corridor, (0.02, 0, 0)), 0.2, CFG)
    assert v is None and why == "degenerate"
