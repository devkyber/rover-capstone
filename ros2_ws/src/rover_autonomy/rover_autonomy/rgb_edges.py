"""Corroborate measured obstacles at colour boundaries, independently of class."""
import numpy as np


def corroborated_cells(points_base, points_color, rgb, k, distortion, voxel, contrast=32):
    """XY voxels with two measured points on a registered RGB boundary.

    points_color is in the RGB optical frame. The input points have already
    passed the native stereo height test. Neither a colour boundary nor a
    filled pixel creates geometry. RGB and BGR give identical contrast.
    """
    h, w = rgb.shape[:2]
    in_front = np.isfinite(points_color).all(axis=1) & (points_color[:, 2] > 0)
    p = points_color[in_front]
    if not len(p):
        return np.empty((0, 2))
    x, y = (p[:, :2] / p[:, 2:3]).T
    # Brown-Conrady calibration for the native colour image (ROS plumb_bob).
    k1, k2, p1, p2, k3 = distortion
    r2 = x*x + y*y
    radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
    u = np.rint(k[0] * (x*radial + 2*p1*x*y + p2*(r2 + 2*x*x)) + k[2])
    v = np.rint(k[4] * (y*radial + p1*(r2 + 2*y*y) + 2*p2*x*y) + k[5])
    inside = (u >= 2) & (u < w-2) & (v >= 2) & (v < h-2)
    u, v = u[inside].astype(int), v[inside].astype(int)
    horizontal = np.abs(rgb[v, u-2].astype(np.int16) - rgb[v, u+2])
    vertical = np.abs(rgb[v-2, u].astype(np.int16) - rgb[v+2, u])
    edge = np.maximum(horizontal, vertical).max(axis=1) >= contrast
    cells = np.floor(points_base[in_front, :2][inside][edge] / voxel).astype(np.int32)
    cells, counts = np.unique(cells, return_counts=True, axis=0)
    return (cells[counts >= 2] + 0.5) * voxel
