"""Ground-truth XY audit of current and retained D455 collision geometry in SIL bags."""
from bisect import bisect_left
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import sys

import numpy as np

from rover_autonomy.terrain import SWEEP_PADDING_M

COLLISION = "/depth/collision"
OBSTACLES = "/depth/obstacles"
TRUTH = "/sim/ground_truth"
WORLD = "/sim/world"
STATUS = "/sim/status"
DEPTH_TRUTH = "/sim/depth_truth"
FOOTPRINT = "/local_costmap/published_footprint"
TOLERANCE = 0.15


def stamp_ns(header):
    return header.stamp.sec*1_000_000_000 + header.stamp.nanosec


def cloud_xy(msg):
    """Read projected XY from the declared layout, including padded rows."""
    if msg.header.frame_id != "base_link":
        raise ValueError("cloud frame differs from base_link")
    fields = {f.name: f for f in msg.fields}
    if any(k not in fields or fields[k].datatype != 7 or fields[k].count != 1
           or not 0 <= fields[k].offset <= msg.point_step-4 for k in ("x", "y")):
        raise ValueError("unsupported XY field layout")
    if msg.row_step < msg.width*msg.point_step or len(msg.data) != msg.height*msg.row_step:
        raise ValueError("cloud data length differs from layout")
    if not msg.width or not msg.height:
        return np.empty((0, 2), np.float32)
    dtype = ">f4" if msg.is_bigendian else "<f4"
    columns = [np.ndarray((msg.height, msg.width), dtype, msg.data, offset=fields[k].offset,
                          strides=(msg.row_step, msg.point_step)).ravel() for k in ("x", "y")]
    points = np.column_stack(columns)
    return points[np.isfinite(points).all(axis=1)]


def interpolate(t, times, rows, max_gap_ns, angular=False):
    """Refuse extrapolation or telemetry outages. Interpolate yaw across the wrap."""
    i = bisect_left(times, t)
    if i < len(times) and t == times[i]:
        return rows[i]
    if i == 0 or i == len(times) or times[i]-times[i-1] > max_gap_ns:
        return None
    a, b = rows[i-1:i+1]
    if a.shape != b.shape:
        return None
    delta = b-a
    if angular:
        delta[2] = math.atan2(math.sin(delta[2]), math.cos(delta[2]))
    return a + delta*((t-times[i-1])/(times[i]-times[i-1]))


class Surfaces:
    def __init__(self, world):
        model = world["depth_truth"]
        if model["frame"] != "sim_start":
            raise ValueError("world frame differs from simulator ground truth")
        self.tops = model["low_tops"]
        self.people = model["people"]
        seg = np.asarray(world["segments"] + model["drop_edges"], dtype=float).reshape(-1, 4)
        self.a = seg[:, :2]
        self.delta = seg[:, 2:] - self.a
        self.length2 = np.einsum("ij,ij->i", self.delta, self.delta)
        self.footprint = np.asarray(model["footprint_half"], dtype=float)
        if (self.footprint.shape != (2,) or np.any(self.footprint <= 0)
                or not np.isfinite(self.footprint).all() or not np.isfinite(seg).all()):
            raise ValueError("invalid simulator geometry or footprint")

    def phantom(self, points, people_xy):
        supported = np.zeros(len(points), bool)
        if len(points) and len(self.a):
            # Cull segments whose entire bounding box misses this local cloud.
            lo = np.minimum(self.a, self.a+self.delta)
            hi = np.maximum(self.a, self.a+self.delta)
            near = ((lo <= points.max(axis=0)+TOLERANCE) & (hi >= points.min(axis=0)-TOLERANCE)).all(axis=1)
            for a, d, d2 in zip(self.a[near], self.delta[near], self.length2[near]):
                off = points-a
                u = np.clip((off[:, 0]*d[0] + off[:, 1]*d[1])/max(d2, 1e-18), 0, 1)
                supported |= (off[:, 0]-u*d[0])**2 + (off[:, 1]-u*d[1])**2 <= TOLERANCE**2
        for x, y, w, h, yaw in self.tops:
            dx, dy = (points-[x, y]).T
            c, s = math.cos(yaw), math.sin(yaw)
            along = np.maximum(np.abs(c*dx+s*dy)-w/2, 0)
            across = np.maximum(np.abs(c*dy-s*dx)-h/2, 0)
            supported |= along**2+across**2 <= TOLERANCE**2
        for centre, cylinders in zip(people_xy, self.people):
            for ox, oy, radius in cylinders:
                dx, dy = (points-centre-[ox, oy]).T
                supported |= np.abs(np.hypot(dx, dy)-radius) <= TOLERANCE
        return ~supported


def legacy_geometry(world, bag, measured_half):
    """Reconstruct old world metadata only if its wall geometry and footprint agree."""
    import yaml
    src = Path(__file__).resolve().parents[1]/"ros2_ws/src/rover_sim"
    sys.path.insert(0, str(src))
    from rover_sim.world import World

    definitions = {p.stem:p for p in (src/"worlds").glob("*.yaml")}
    path = definitions.get(world["name"])
    bag = Path(bag)
    rig = next((p/"config/rover.yaml" for p in (bag, bag.parent, bag.parent.parent)
                if (p/"config/rover.yaml").is_file()), None)
    if path is None or rig is None or measured_half is None:
        raise ValueError("missing recorded world definition or footprint for legacy bag")
    # The D200 sim launch overrides the archived vehicle YAML dimensions.
    vehicle_half = yaml.safe_load(rig.read_text(encoding="utf8"))["drive"]["ros__parameters"]["footprint_half"]
    cad_half = yaml.safe_load((src/"config/d200_geometry.yaml").read_text(encoding="utf8"))["footprint_half"]
    half = next((h for h in (vehicle_half, cad_half)
                 if np.allclose(sorted(h), sorted(measured_half), atol=.002, rtol=0)), None)
    if half is None:
        raise ValueError("archived and published footprints disagree")
    reference = World(yaml.safe_load(path.read_text(encoding="utf8"))).depth_truth(half)
    recorded, expected = np.asarray(world["segments"]), np.asarray(reference["segments"])
    if recorded.shape != expected.shape or not np.allclose(recorded, expected, atol=.001, rtol=0):
        raise ValueError("archived static world differs from legacy world definition")
    return reference


def summarize(rows, skipped):
    # Rows are (finite points, phantoms, phantoms inside 1 m, inside footprint margin).
    ar = np.asarray(rows, dtype=np.int64).reshape(-1, 4)
    points, phantoms, near, footprint = ar.sum(axis=0)
    nonempty = ar[:, 0] > 0
    fractions = np.divide(ar[:, 1], ar[:, 0], out=np.zeros(len(ar)), where=nonempty)
    return {
        "scored_frames": len(ar), "empty_frames": int((~nonempty).sum()),
        "unscored_frames": dict(skipped), "points": int(points), "phantom_points": int(phantoms),
        "phantom_pct": float(100*phantoms/points) if points else None,
        "mean_frame_phantom_pct_including_empty": float(100*fractions.mean()) if len(ar) else None,
        "near_1m_point_observations": int(near), "near_1m_frames": int((ar[:, 2] > 0).sum()),
        "near_1m_max_per_frame": int(ar[:, 2].max()) if len(ar) else None,
        "footprint_point_observations": int(footprint), "footprint_frames": int((ar[:, 3] > 0).sum()),
        "footprint_max_per_frame": int(ar[:, 3].max()) if len(ar) else None,
    }


def audit(bag, begin, end, bag_records, warnings):
    poses, people, exact, clouds = {}, {}, {}, defaultdict(list)
    sessions = set()
    skipped = {k:Counter() for k in (COLLISION, OBSTACLES)}
    world, measured_half = None, None
    result = {"gate_passed": None, "metrics": {}, "surface_tolerance_m": TOLERANCE,
              "footprint_padding_m": SWEEP_PADDING_M, "max_phantom_pct_exclusive": 5.0}
    topics = (WORLD, STATUS, TRUTH, DEPTH_TRUTH, COLLISION, OBSTACLES, FOOTPRINT)
    for name, receipt, msg in bag_records(bag, topics, None, None, warnings):
        if name in skipped:
            t = stamp_ns(msg.header)
            if (begin is None or t >= begin) and (end is None or t < end):
                try:
                    clouds[name].append((t, cloud_xy(msg)))
                except ValueError as exc:
                    skipped[name][str(exc)] += 1
        elif name == WORLD:
            survey = json.loads(msg.data)
            if world and world != survey:
                result["reason"] = "world geometry changed during recording"
                return result
            world = survey
        elif name == STATUS:
            state = json.loads(msg.data)
            sessions.add(state.get("world_started_ns"))
            if "people" in state and "stamp_ns" in state:
                points = np.asarray(state["people"], dtype=float).reshape(-1, 3)[:, :2]
                if np.isfinite(points).all():
                    people[state["stamp_ns"]] = points
        elif name == DEPTH_TRUTH:
            state = json.loads(msg.data)
            sessions.add(state["world_started_ns"])
            pose = np.asarray(state["pose"], dtype=float)
            centres = np.asarray(state["people_xy"], dtype=float).reshape(-1, 2)
            if pose.shape == (3,) and np.isfinite(pose).all() and np.isfinite(centres).all():
                exact[state["stamp_ns"]] = (pose, centres)
        elif name == FOOTPRINT and measured_half is None and len(msg.polygon.points) == 4:
            vertices = np.array([[p.x, p.y] for p in msg.polygon.points])
            measured_half = np.linalg.norm(np.diff(vertices[:3], axis=0), axis=1)/2
        elif name == TRUTH and (msg.header.frame_id, msg.child_frame_id) == ("sim_start", "sim_base"):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            pose = np.array([p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))])
            if np.isfinite(pose).all():
                poses[stamp_ns(msg.header)] = pose
    if world is None:
        result["reason"] = "missing latched /sim/world"
        return result
    if len(sessions) > 1:
        result["reason"] = "simulator restarted during recording"
        return result
    try:
        result["survey"] = "recorded" if "depth_truth" in world else "legacy matched world definition"
        if "depth_truth" not in world:
            world = legacy_geometry(world, bag, measured_half)
        surfaces = Surfaces(world)
    except (ValueError, KeyError, TypeError) as exc:
        result["reason"] = str(exc)
        return result
    result["world"] = world["name"]
    result["footprint_half_m"] = surfaces.footprint.tolist()
    times = sorted(poses)
    poses = [poses[t] for t in times]
    person_times = sorted(people)
    people = [people[t] for t in person_times]
    for topic in (COLLISION, OBSTACLES):
        rows = []
        matched = Counter()
        for t, local in clouds[topic]:
            if not len(local):
                rows.append((0, 0, 0, 0))
                continue
            if t in exact:
                pose, centres = exact[t]
                source = "exact exposure"
            else:
                pose = interpolate(t, times, poses, 200_000_000, angular=True)
                centres = (interpolate(t, person_times, people, 1_050_000_000)
                           if surfaces.people else [])
                source = "interpolated"
            if pose is None or centres is None or len(centres) != len(surfaces.people):
                skipped[topic]["unbracketed ground truth or people"] += 1
                continue
            matched[source] += 1
            x, y, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            points = local @ np.array([[c, s], [-s, c]]) + [x, y]
            phantom = surfaces.phantom(points, centres)
            misses = local[phantom]
            near = np.einsum("ij,ij->i", misses, misses) < 1
            inside = (np.abs(misses) <= surfaces.footprint+SWEEP_PADDING_M).all(axis=1)
            rows.append((len(local), len(misses), near.sum(), inside.sum()))
        result[topic] = dict(summarize(rows, skipped[topic]), nonempty_truth_matches=dict(matched))
    collision = result[COLLISION]
    result["metrics"] = {
        "depth_collision_phantom_pct": collision["phantom_pct"],
        "depth_collision_phantom_near_1m_max": collision["near_1m_max_per_frame"],
        "depth_collision_phantom_in_footprint_max": collision["footprint_max_per_frame"],
    }
    if collision["phantom_pct"] is not None:
        failed = collision["phantom_pct"] >= 5 or collision["footprint_max_per_frame"] > 0
        result["gate_passed"] = False if failed else None if skipped[COLLISION] else True
    return result
