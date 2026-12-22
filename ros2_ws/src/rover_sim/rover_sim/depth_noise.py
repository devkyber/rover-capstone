"""D455 range noise on ray-cast geometry. All distances are metres."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class StereoNoise:
    dropout: float
    sigma_coeff: float
    floor_dropout: float
    floor_mirror: float
    grazing_deg: float
    mirror_depth: float

    def __post_init__(self):
        if not all(0 <= p <= 1 for p in (self.dropout, self.floor_dropout, self.floor_mirror)):
            raise ValueError("dropout and mirror probabilities must be in [0, 1]")
        if not 0 < self.grazing_deg < 90 or self.mirror_depth <= 0 or self.sigma_coeff < 0:
            raise ValueError("invalid grazing angle, mirror depth or stereo noise coefficient")

    def sample(self, origin_z, directions, ranges, ray_norm, min_z, max_range, rng):
        """Optical depth. Mirror returns are virtual images below the ground.

        Only a ray that first hits the nominal floor is eligible. Grazing
        incidence is computed in the world, so tilting the sensor at the same
        height cannot improve the return from a fixed patch by itself.
        """
        ranges = np.asarray(ranges)
        dz = directions[:, 2]
        finite = np.isfinite(ranges)
        hit = np.zeros_like(ranges)
        np.multiply(ranges, dz, out=hit, where=finite)
        floor = finite & (dz < 0) & (np.abs(origin_z + hit) < 1e-5)
        # Full glossy-floor stress at very shallow incidence, falling to zero
        # at the configured angle. The probabilities are scenario settings.
        weight = np.clip(1 + dz / np.sin(np.deg2rad(self.grazing_deg)), 0, 1)
        missing = floor & (rng.random(ranges.size) < self.floor_dropout * weight)
        mirror = floor & ~missing & (rng.random(ranges.size) < self.floor_mirror * weight)
        measured = ranges.copy()
        measured[mirror] += self.mirror_depth / -dz[mirror]
        ok = finite & ~missing & (measured <= max_range)
        z = np.zeros_like(ranges)
        z[ok] = measured[ok] / ray_norm[ok]
        z[ok] += rng.normal(size=np.count_nonzero(ok)) * self.sigma_coeff * z[ok] ** 2
        z[(z < min_z) | (rng.random(z.size) < self.dropout)] = 0
        return z
