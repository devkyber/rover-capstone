"""Local measured surface heights in a world-aligned rolling grid (metres).

Unknown cells have zero samples and NaN height. Positive obstacle memory,
negative-obstacle evidence and command arbitration live in their own layers.
"""
import math
import numpy as np


_GRADE_RADIUS = 5


class RollingElevation:
    def __init__(self, size=4.0, resolution=.05, confirm_frames=3):
        self.resolution = float(resolution)
        self.confirm_frames = int(confirm_frames)
        if self.confirm_frames < 2:
            raise ValueError("historical terrain needs at least two consecutive exposures")
        n = int(round(size/resolution))
        if n < 8 or self.resolution <= 0 or not np.isclose(n*resolution, size):
            raise ValueError("elevation grid requires a positive whole number of cells")
        self.shape = n,n
        self.origin = None  # integer XY world cell of matrix [0,0]
        self.height = np.full(self.shape, np.nan)
        self.sample_x = np.zeros(self.shape)
        self.sample_y = np.zeros(self.shape)
        self.count = np.zeros(self.shape, np.uint32)
        self.span = np.zeros(self.shape)
        self.updated = np.full(self.shape, -np.inf)
        self.repeat = np.zeros(self.shape, np.int32)
        self.grade = np.full(self.shape, np.nan)       # radians
        self.roughness = np.full(self.shape, np.nan)   # rms residual around local grade, metres
        self.step_height = np.full(self.shape, np.nan)
        self.traversable = np.zeros(self.shape, bool)
        self.steep = np.zeros(self.shape, bool)
        margin = 2*_GRADE_RADIUS+1
        scratch_shape = (n+margin, n+margin)
        self._window_input = np.zeros(scratch_shape)
        self._window_sum = np.empty(scratch_shape)
        self._reach_work = np.empty(self.shape, bool)
        self.stamp = -np.inf

    def _roll(self, center):
        origin = np.floor(center[:2]/self.resolution).astype(int) - np.array(self.shape)//2
        delta = np.zeros(2, int) if self.origin is None else origin-self.origin
        if delta.any():
            for a, blank in ((self.height, np.nan), (self.sample_x,0.), (self.sample_y,0.),
                             (self.count, 0), (self.span, 0.),
                             (self.updated, -np.inf), (self.repeat, 0)):
                a[:] = np.roll(a, -delta, axis=(0,1))
                for axis,d in enumerate(delta):
                    if d:
                        cut = [slice(None),slice(None)]
                        cut[axis] = slice(-d,None) if d > 0 else slice(None,-d)
                        a[tuple(cut)] = blank
        self.origin = origin

    def _indices(self, xy):
        ij = np.floor(xy/self.resolution).astype(np.int64)-self.origin
        i, j = ij.T
        inside = np.flatnonzero((i >= 0) & (i < self.shape[0]) & (j >= 0) & (j < self.shape[1]))
        return ij[inside], inside

    def _surfaces(self, points, stamp, cfg, sampled):
        ij, inside = sampled
        if not len(inside):
            return
        z = points[inside, 2]
        keys = ij[:,0]*self.shape[1]+ij[:,1]
        order = np.lexsort((z, keys))
        ordered = keys[order]
        first = np.r_[0, np.flatnonzero(ordered[1:] != ordered[:-1])+1]
        number = np.diff(first, append=len(order))
        k = ordered[first]
        # A cell's lower fifth follows terrain, while a near-vertical face
        # usually spans a wider interval within one XY cell.
        last = number-1
        representative = order[first+last//5]
        lower = z[representative]
        extent = z[order[first+(9*last+9)//10]]-z[order[first+last//10]]
        i,j = np.unravel_index(k,self.shape)
        previous = self.height[i,j]
        same = np.isfinite(previous) & (abs(previous-lower)<=2*cfg.floor_band)
        # A current view can explain its own shape. Carry a height into later
        # views only after consecutive exposures agree on its odometry cell.
        previous_run = self.repeat[i,j]
        consecutive = (self.updated[i,j] == self.stamp) & (stamp-self.stamp < .35)
        continuing = same & ((previous_run >= self.confirm_frames) | consecutive)
        self.repeat[i,j] = np.where(continuing, np.minimum(previous_run+1, self.confirm_frames), 1)
        prior_samples = np.where(same,np.minimum(self.count[i,j],24),0)
        samples = np.minimum(number,24)
        total_samples = prior_samples+samples
        self.height[i,j] = (np.where(same, previous, 0.)*prior_samples+lower*samples)/total_samples
        self.count[i,j] = np.minimum(np.where(same,self.count[i,j],0).astype(np.int64)+number, 2**31-1)
        xy = points[inside[representative], :2]
        self.sample_x[i,j] = (self.sample_x[i,j]*prior_samples+xy[:,0]*samples)/total_samples
        self.sample_y[i,j] = (self.sample_y[i,j]*prior_samples+xy[:,1]*samples)/total_samples
        self.span[i,j] = extent
        self.updated[i,j] = stamp

    def _terrain(self, center, cfg, floor):
        eligible = (self.updated == self.stamp) | (self.repeat >= self.confirm_frames)
        valid = (self.count >= 2) & eligible
        self.grade.fill(np.nan)
        self.roughness.fill(np.nan)
        self.step_height.fill(np.nan)
        self.steep.fill(False)
        self.traversable.fill(False)
        rows, cols = np.where(valid)
        if not len(rows):
            return
        # Only measured cells can get a grade. Run the same zero-padded
        # windows over their bounding box, especially for sparse stereo.
        crop = np.s_[rows.min():rows.max()+1, cols.min():cols.max()+1]
        valid = valid[crop]
        h, w = valid.shape
        n = 2*_GRADE_RADIUS+1
        start = _GRADE_RADIUS+1
        window = self._window_input[:h+n, :w+n]
        window.fill(0.)
        interior = window[start:start+h, start:start+w]
        acc = self._window_sum[:h+n, :w+n]
        height = self.height[crop]
        slope, floor_z = floor
        x,y = self.sample_x[crop]-center[0],self.sample_y[crop]-center[1]
        z = np.where(valid, height-floor_z-slope[0]*x-slope[1]*y, 0.)
        # Local least-squares grade on 55 cm windows. The determinant and
        # residual reject single lines and mixed surfaces at a vertical face.
        def summed(a):
            # Keep the zero border and prefix-sum storage across all moments
            # and frames. Each result owns its storage.
            np.copyto(interior, a, where=valid)
            np.cumsum(window, axis=0, out=acc)
            np.cumsum(acc, axis=1, out=acc)
            total = acc[n:,n:] - acc[:-n,n:]
            total -= acc[n:,:-n]
            total += acc[:-n,:-n]
            return total
        count = np.maximum(summed(1.),1)
        mx,my,mz = summed(x)/count,summed(y)/count,summed(z)/count
        xx,xy,yy = summed(x*x)/count-mx*mx,summed(x*y)/count-mx*my,summed(y*y)/count-my*my
        xz,yz = summed(x*z)/count-mx*mz,summed(y*z)/count-my*mz
        det = xx*yy-xy*xy
        fitted = valid & (count>=8) & (det > self.resolution**4*.10)
        den = np.where(fitted,det,1.)
        a,b = (yy*xz-xy*yz)/den,(xx*yz-xy*xz)/den
        grade = np.arctan(np.hypot(a,b))
        rms = np.sqrt(np.maximum(0.,summed(z*z)/count-mz*mz-a*xz-b*yz))
        self.grade[crop] = np.where(fitted,grade,np.nan)
        self.roughness[crop] = np.where(fitted,rms,np.nan)
        residual_tol = 1.5*cfg.floor_band
        smooth = fitted & (rms<=residual_tol)
        grade_limit = math.radians(cfg.grade_limit_deg)
        # No invented floor across unobserved cells. Only measured cells can
        # establish terrain, including at a distance when their planar grade
        # extrapolates to the axle-calibrated ground below the rover.
        step = cfg.climbable_height+cfg.floor_band
        axle_height = mz-a*mx-b*my
        anchored = abs(axle_height) <= step
        absolute_slope = np.hypot(a+slope[0], b+slope[1])
        too_steep = smooth & ((grade > grade_limit) | (absolute_slope > math.tan(grade_limit)))
        surface = valid & (self.span[crop] <= step)
        seed = (abs(z) <= step) | (smooth & anchored)
        reachable = surface & seed
        east = surface[:-1] & surface[1:] & (abs(height[:-1]-height[1:])<=step)
        north = surface[:,:-1] & surface[:,1:] & (abs(height[:,:-1]-height[:,1:])<=step)
        # An observed staircase with a larger riser cannot connect merely
        # because a voxel mixing its top and bottom has an intermediate height.
        more = self._reach_work[crop]
        for _ in range(sum(self.shape)):
            more[:] = reachable
            more[1:] |= reachable[:-1] & east
            more[:-1] |= reachable[1:] & east
            more[:,1:] |= reachable[:,:-1] & north
            more[:,:-1] |= reachable[:,1:] & north
            if np.array_equal(more,reachable):
                break
            reachable[:] = more
        # An incline can start several decimetres ahead. Its tangent need
        # not pass under the axle: connectivity to measured low terrain
        # establishes the toe independently. A locally steep region gets
        # its own non-traversable class even when each cell step is small.
        self.steep[crop] = too_steep & (reachable | anchored)
        self.traversable[crop] = reachable & ~too_steep
        measured_step = np.zeros(valid.shape)
        dx = np.where(valid[:-1] & valid[1:], abs(z[:-1]-z[1:]), np.nan)
        dy = np.where(valid[:,:-1] & valid[:,1:], abs(z[:,:-1]-z[:,1:]), np.nan)
        for target,d in ((measured_step[:-1],dx),(measured_step[1:],dx),
                         (measured_step[:,:-1],dy),(measured_step[:,1:],dy)):
            np.fmax(target,d,out=target)
        self.step_height[crop] = np.where(valid,measured_step,np.nan)

    def observe(self, points, center, stamp, cfg, *, floor=None):
        """Integrate one capture and return its grid lookup for a subsequent query."""
        center = np.asarray(center)
        if self.origin is not None and stamp <= self.stamp:
            return
        self._roll(center)
        sampled = self._indices(points[:, :2])
        self._surfaces(points, stamp, cfg, sampled)
        self.stamp = stamp
        if floor is None:
            floor = (0., 0.), center[2]-cfg.base_height
        self._terrain(center, cfg, floor)
        return sampled

    def caution(self, cfg):
        """Odometry XY of confirmed, traversable cells that are stepped, sloped
        or rough enough to cost more than flat floor, but not to block.

        Only cells measured now or confirmed over consecutive exposures count,
        and only where the rover could reach them (traversable). Cells above
        the hard limits are already obstacles or steep."""
        if self.origin is None:
            return np.zeros((0, 2))
        eligible = (self.updated == self.stamp) | (self.repeat >= self.confirm_frames)
        base = self.traversable & eligible & (self.count >= 2)
        hit = np.zeros(self.shape, bool)
        with np.errstate(invalid="ignore"):
            if cfg.caution_step_height > 0:
                hit |= self.step_height > cfg.caution_step_height
            if cfg.caution_grade_deg > 0:
                hit |= self.grade > math.radians(cfg.caution_grade_deg)
            if cfg.caution_roughness > 0:
                hit |= self.roughness > cfg.caution_roughness
        i, j = np.nonzero(base & hit)
        return (np.stack((i, j), axis=1) + self.origin + .5) * self.resolution

    def query(self, points, cfg, *, sampled=None):
        """Masks of this capture's individually measured terrain and steep surfaces."""
        indices, inside = self._indices(points[:, :2]) if sampled is None else sampled
        terrain,steep = np.zeros(len(points),bool),np.zeros(len(points),bool)
        i,j = indices.T
        dz = points[inside,2]-self.height[i,j]
        close = abs(dz) <= cfg.floor_band + self.resolution*math.tan(math.radians(cfg.grade_limit_deg))
        terrain[inside] = self.traversable[i,j] & close
        steep[inside] = self.steep[i,j] & close
        return terrain,steep
