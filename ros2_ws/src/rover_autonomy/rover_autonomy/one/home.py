"""Near-home scan registration independent of the growing occupancy map."""
import numpy as np
from scipy.spatial import cKDTree

from .mapping import rotate


class Anchor:
    def __init__(self, points):
        self.points = points
        self.tree = cKDTree(points)
        self.locked = False

    def match(self, pose, hits):
        if len(hits) < 50:
            return pose
        local = rotate(hits[::3], pose[2])
        query = local + pose[:2]
        if not self.locked:
            # Coarse relocalization tolerates drift accumulated in long aisles.
            steps = np.arange(-4, 5) * .10
            shifts = np.stack(np.meshgrid(steps, steps), axis=-1).reshape(-1, 2)
            if len(query) >= 200:
                # Nearest-point distance is 1-Lipschitz. One beam per group
                # bounds the other four by their separation from that beam.
                # Only reject shifts that cannot pass even this lower bound.
                centers = np.minimum(np.arange(0, len(query), 5) + 2, len(query)-1)
                offsets = np.linalg.norm(query - query[centers[np.arange(len(query))//5]], axis=1)
                d, _ = self.tree.query(query[centers] + shifts[:, None, :], distance_upper_bound=.2)
                lower = np.repeat(np.minimum(d, .2), 5, axis=1)[:, :len(query)] - offsets
                shifts = shifts[np.maximum(0., lower).mean(axis=1) <= .095 + 1e-12]
                if not len(shifts):
                    return pose
            # Anything farther away contributes exactly the capped penalty.
            d, _ = self.tree.query(query[None, :, :] + shifts[:, None, :],
                                   distance_upper_bound=.2)
            score = np.minimum(d, .2).mean(axis=1)
            best = score.argmin()
            if score[best] > .095:
                return pose
            pose = pose + np.r_[shifts[best], 0.]
            self.locked = True
        for _ in range(3):
            local = rotate(hits[::3], pose[2])
            query = local + pose[:2]
            d, index = self.tree.query(query)
            ok = d < .14
            if ok.mean() < .5:
                break
            source = local[ok]
            target = self.points[index[ok]]
            x, y = (source-source.mean(axis=0)).T
            u, v = (target-target.mean(axis=0)).T
            delta = np.arctan2(x @ v - y @ u, x @ u + y @ v)
            shift = target.mean(axis=0) - rotate(source.mean(axis=0), delta)
            pose = np.r_[shift, pose[2]+delta]
        return pose
