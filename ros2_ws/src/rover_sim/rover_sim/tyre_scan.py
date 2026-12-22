"""First 3-D surface hit on CAD tyre cylinders, in chassis coordinates."""
import numpy as np


def noisy_ranges(world, tyres, rng, sigma, tyre_error_limit):
    """Apply range noise to the nearest surface, with the calibrated tyre bound."""
    ranges = world.copy() if tyres is None else np.minimum(world, tyres)
    hit = np.isfinite(ranges)
    error = rng.normal(0.0, 1.0, hit.sum()) * (sigma + 0.004 * ranges[hit])
    if tyres is not None:
        self_echo = tyres[hit] < world[hit]
        error[self_echo] = np.clip(error[self_echo], -tyre_error_limit, tyre_error_limit)
    ranges[hit] += error
    return ranges


def tyre_surface_ranges(rays, origin, wheels, angles, radius, half_width):
    nearest = np.full(rays.shape[1], np.inf)
    for wheel in wheels:
        a = angles.get(wheel.name, 0.0)
        c, s = np.cos(a), np.sin(a)
        x, y = origin[0] - wheel.x, origin[1] - wheel.y
        along, across = x*c + y*s, -x*s + y*c - wheel.offset
        dx, dy, dz = rays[0]*c + rays[1]*s, -rays[0]*s + rays[1]*c, rays[2]
        qa = dx**2 + dz**2
        qb = dx*along + dz*origin[2]
        qc = along**2 + origin[2]**2 - radius**2
        disc = qb**2 - qa*qc
        root = np.sqrt(np.maximum(disc, 0))
        axial = qa <= 1e-16
        denom = np.where(axial, 1.0, qa)
        near = np.where(axial, -np.inf, (-qb-root)/denom)
        far = np.where(axial, np.inf, (-qb+root)/denom)
        parallel = abs(dy) <= 1e-12
        dy = np.where(parallel, 1.0, dy)
        left, right = (-half_width-across)/dy, (half_width-across)/dy
        entry = np.maximum(near, np.where(parallel, -np.inf, np.minimum(left, right)))
        exit_range = np.minimum(far, np.where(parallel, np.inf, np.maximum(left, right)))
        hit = ((disc >= 0) & (~axial | (qc <= 0)) & (~parallel | (abs(across) <= half_width))
               & (entry >= 0) & (entry <= exit_range))
        nearest = np.minimum(nearest, np.where(hit, entry, np.inf))
    return nearest
