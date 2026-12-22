"""Native solver required by one_pilot. Host unit tests can exercise the SciPy reference."""
import ctypes as ct
import os
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt


def load():
    path = os.environ.get("ZERO_GRID")
    if not path:
        return None, None, None, None
    library = ct.CDLL(str(Path(path).resolve(strict=True)))
    fn = library.grid_search
    array = np.ctypeslib.ndpointer
    doubles = array(np.float64, ndim=2, flags=("C_CONTIGUOUS", "ALIGNED"))
    parents = array(np.int32, ndim=1, flags=("C_CONTIGUOUS", "ALIGNED"))
    fn.argtypes = [ct.c_int, ct.c_int, doubles, ct.c_int, ct.c_int,
                   ct.c_double, ct.c_double, doubles, parents]
    fn.restype = ct.c_int
    transform = library.grid_distance
    marks = array(np.uint8, ndim=2, flags=("C_CONTIGUOUS", "ALIGNED"))
    transform.argtypes = [ct.c_int, ct.c_int, marks, doubles]
    transform.restype = ct.c_int
    clear = library.grid_clear
    evidence = array(np.int8, ndim=2, flags=("C_CONTIGUOUS", "ALIGNED", "WRITEABLE"))
    ends = array(np.int32, ndim=2, flags=("C_CONTIGUOUS", "ALIGNED"))
    clear.argtypes = [ct.c_int, ct.c_int, evidence, ct.c_int, ct.c_int, ct.c_int, ends]
    clear.restype = ct.c_int
    centers = library.scan_centers
    centers.argtypes = [ct.c_int, doubles, ct.c_double, ct.c_double, doubles]
    centers.restype = ct.c_int
    return fn, transform, clear, centers


solver, transform, clear, centers = load()


def scan_centers(points, pose):
    points = np.require(points, dtype=np.float64, requirements=["C", "A"])
    if (points.ndim != 2 or points.shape[1] != 2 or points.size > np.iinfo(np.int32).max
            or not np.isfinite(points).all()):
        raise ValueError("expected finite xy pairs")
    result = np.empty((len(points)//3, 2))
    n = centers(len(points), points, pose[0], pose[1], result)
    return result[:n]


def clear_rays(evidence, source, ends):
    """Clear a scan in place. Bound the differences and flat indices to C int."""
    ends = np.asarray(ends)
    x, y = source
    if (evidence.ndim != 2 or evidence.size > np.iinfo(np.int32).max
            or not (0 <= x < evidence.shape[0] and 0 <= y < evidence.shape[1])
            or ends.ndim != 2 or ends.shape[1] != 2 or ends.size > np.iinfo(np.int32).max
            or not np.issubdtype(ends.dtype, np.integer)
            or (ends < -max(evidence.shape)).any() or (ends > 2*max(evidence.shape)).any()
            or max(evidence.shape) > np.iinfo(np.int32).max // 2):
        raise ValueError("invalid scan grid or endpoint")
    if clear(*evidence.shape, evidence, int(x), int(y), len(ends),
             np.require(ends, dtype=np.int32, requirements=["C", "A"])):
        raise RuntimeError("free-space update failed")


def distance(marks):
    """Distance in cells to the nearest True entry, including SciPy's empty case."""
    marks = np.asarray(marks, dtype=bool)
    if marks.ndim != 2 or marks.size > np.iinfo(np.int32).max:
        raise ValueError("expected a 2D mask")
    if transform is None or not marks.any():
        return distance_transform_edt(~marks)
    result = np.empty(marks.shape)
    if transform(*marks.shape, np.ascontiguousarray(marks, dtype=np.uint8), result):
        raise RuntimeError("grid distance failed")
    return result


def search(cost, start, goal=None):
    """Only the goal path is final on early exit. Otherwise return a full tree."""
    from .mapping import RES
    cost = np.require(cost, dtype=np.float64, requirements=["C", "A"])
    if cost.ndim != 2 or cost.size > np.iinfo(np.int32).max or (cost < 0).any():
        raise ValueError("expected a nonnegative 2D cost grid")
    source = np.ravel_multi_index(tuple(start), cost.shape, mode="raise")
    target = -1
    if goal is not None:
        goal = np.asarray(goal)
        if np.all(goal >= 0) and np.all(goal < cost.shape):
            target = np.ravel_multi_index(tuple(goal), cost.shape)
    dist = np.full(cost.shape, np.inf)
    parent = np.full(cost.size, -1, np.int32)
    if solver(*cost.shape, cost, source, target, .5*RES, .5*RES*np.sqrt(2.), dist, parent):
        raise RuntimeError("grid search failed")
    return dist, parent
