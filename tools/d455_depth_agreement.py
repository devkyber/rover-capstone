"""Compare rectified optical Z in the shared view, using D4 as the reference."""
from collections import Counter, defaultdict
from functools import lru_cache
from typing import NamedTuple

import numpy as np

from rover_autonomy.native_depth import native_depth


class Camera(NamedTuple):
    frame: str
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float


def camera_info(msg):
    p = np.asarray(msg.p, float).reshape(3, 4)
    if (not msg.header.frame_id or min(msg.width, msg.height) <= 0 or not np.isfinite(p).all()
            or min(p[0, 0], p[1, 1]) <= 0 or not np.allclose(p[2], [0, 0, 1, 0])
            or not np.allclose([p[0, 1], p[1, 0], p[0, 3], p[1, 3]], 0)
            or not np.allclose(msg.r, np.eye(3).ravel())):
        return None
    return Camera(msg.header.frame_id, msg.width, msg.height, p[0, 0], p[1, 1], p[0, 2], p[1, 2])


def record_static(edges, msg):
    """Record child -> (parent, matrix). Drop a conflicted child for the entire comparison."""
    for tf in msg.transforms:
        child, parent = tf.child_frame_id, tf.header.frame_id
        q, t = tf.transform.rotation, tf.transform.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        pose = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w), t.x],
                         [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w), t.y],
                         [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y), t.z], [0., 0., 0., 1.]])
        valid = bool(parent and child and child != parent and np.isfinite(pose).all()
                     and np.isclose(x*x+y*y+z*z+w*w, 1., atol=1e-5))
        if child in edges:
            existing = edges[child]
            valid = valid and existing is not None and existing[0] == parent and np.allclose(existing[1], pose)
        edges[child] = (parent, pose) if valid else None


def static_transform(edges, source, target):
    """Transform source optical XYZ into target optical XYZ through recorded fixed links only."""
    graph = defaultdict(list)
    for child, edge in edges.items():
        if edge is not None:
            parent, pose = edge
            graph[child].append((parent, pose))
            graph[parent].append((child, np.linalg.inv(pose)))
    pending, seen = [(source, np.eye(4))], {source}
    while pending:
        frame, pose = pending.pop()
        if frame == target:
            return pose
        for neighbour, transform in graph[frame]:
            if neighbour not in seen:
                seen.add(neighbour)
                pending.append((neighbour, transform @ pose))
    return None


def overlap(native, ess, transform, near, far):
    """ESS pixel centres also within the D4 imager over the entire comparison Z interval."""
    v, u = np.indices((ess.height, ess.width), dtype=np.float32)
    rays = np.stack(((u-ess.cx)/ess.fx, (v-ess.cy)/ess.fy, np.ones_like(u)), axis=-1)
    reverse = np.linalg.inv(transform).astype(np.float32)
    directions = rays @ reverse[:3, :3].T
    mask = np.ones(v.shape, bool)
    for depth in (near, far):  # each frustum bound is linear in Z along the ray
        nx, ny, nz = np.moveaxis(depth*directions + reverse[:3, 3], -1, 0)
        mask &= ((nz > 0) & (nx*native.fx >= (-0.5-native.cx)*nz)
                 & (nx*native.fx < (native.width-0.5-native.cx)*nz)
                 & (ny*native.fy >= (-0.5-native.cy)*nz) & (ny*native.fy < (native.height-0.5-native.cy)*nz))
    return mask


def project_reference(depth, source, dest, transform, near, far):
    """Nearest-pixel forward projection and a Z-buffer at ESS resolution."""
    iy, ix = np.nonzero(np.isfinite(depth) & (depth >= near) & (depth <= far))
    z = depth[iy, ix]
    xyz = np.column_stack(((ix-source.cx)*z/source.fx, (iy-source.cy)*z/source.fy, z)).astype(np.float32)
    rx, ry, rz = (xyz @ transform[:3, :3].T + transform[:3, 3]).T
    in_front = (rz >= near) & (rz <= far)
    z = rz[in_front]
    u = np.floor(rx[in_front]*dest.fx/z + dest.cx + 0.5).astype(np.int32)
    v = np.floor(ry[in_front]*dest.fy/z + dest.cy + 0.5).astype(np.int32)
    inside = (u >= 0) & (u < dest.width) & (v >= 0) & (v < dest.height)
    reference = np.full((dest.height, dest.width), np.inf, dtype=np.float32)
    np.minimum.at(reference, (v[inside], u[inside]), z[inside])
    return reference


def optical_depth(msg, scale):
    data, factor = native_depth(bytes(msg.data), msg.width, msg.height, msg.step,
                                msg.encoding, msg.is_bigendian, scale)
    return data if factor == 1 else data.astype(np.float32)*factor


def paired_depth(native_images, ess_images):
    """Merge capture-ordered iterators, keeping one current frame per source."""
    left, right = iter(native_images), iter(ess_images)
    a, b = next(left, None), next(right, None)
    while a is not None and b is not None:
        ns, es = a[0], b[0]
        if ns == es:
            yield ns, a[1], b[1]
        if ns <= es:
            a = next(left, None)
        if es <= ns:
            b = next(right, None)


def agreement(pairs, native_infos, ess_infos, edges, near, far, scale):
    @lru_cache(maxsize=4)
    def geometry(native, ess):
        tf = static_transform(edges, native.frame, ess.frame)
        return None if tf is None else (tf.astype(np.float32), overlap(native, ess, tf, near, far))

    counts, skipped = Counter(), Counter()
    # Quantiles of all paired pixels, rounded to 1 mm; cost is independent of bag length.
    hist = np.zeros(int(np.ceil(far*1000))+1, dtype=np.int64)
    for stamp, native_msg, ess_msg in pairs:
        native, ess = native_infos.get(stamp), ess_infos.get(stamp)
        if native is None or ess is None:
            skipped["missing_or_invalid_capture_calibration"] += 1
            continue
        if any((msg.header.frame_id, msg.width, msg.height) != (cam.frame, cam.width, cam.height)
               for msg, cam in ((native_msg, native), (ess_msg, ess))):
            skipped["image_calibration_mismatch"] += 1
            continue
        mapped = geometry(native, ess)
        if mapped is None:
            skipped["missing_or_conflicting_static_extrinsics"] += 1
            continue
        tf, mask = mapped
        try:
            n = optical_depth(native_msg, scale)
            e = optical_depth(ess_msg, 1.0)
            if ess_msg.encoding != "32FC1":
                raise ValueError("Expected optical metres")
        except (ValueError, TypeError):
            skipped["invalid_depth_encoding_or_payload"] += 1
            continue
        reference = project_reference(n, native, ess, tf, near, far)
        native_valid = mask & np.isfinite(reference)
        ess_valid = mask & np.isfinite(e) & (e >= near) & (e <= far)
        both = native_valid & ess_valid
        error_mm = np.rint(1000 * np.abs(reference[both]-e[both])).astype(np.int32)
        hist += np.bincount(error_mm, minlength=len(hist))
        counts.update(pairs=1, pixels=int(mask.sum()), native=int(native_valid.sum()),
                      ess=int(ess_valid.sum()), both=int(both.sum()))
    cumulative = np.cumsum(hist)
    def quantile(q):
        if not counts["both"]:
            return None
        rank = q*(counts["both"]-1)
        i, j = np.searchsorted(cumulative, [np.floor(rank)+1, np.ceil(rank)+1])
        return round(float(i+(j-i)*(rank-np.floor(rank))), 2)
    def fraction(key):
        return counts[key]/counts["pixels"] if counts["pixels"] else None
    return {"calibrated_capture_pairs": counts["pairs"], "skipped_pairs": dict(skipped),
            "optical_z_range_m": [near, far], "common_view_pixel_frames": counts["pixels"],
            "native_projected_valid_fraction": fraction("native"), "ess_valid_fraction": fraction("ess"),
            "joint_valid_fraction": fraction("both"), "paired_error_samples": counts["both"],
            "absolute_optical_z_error_mm_median": quantile(.5), "absolute_optical_z_error_mm_p95": quantile(.95)}
