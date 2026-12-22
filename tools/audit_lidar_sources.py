# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy","PyYAML","mcap-ros2-support","lz4","zstandard"]
# ///
"""Test fixed-room and rigid-body explanations of previously audited LiDAR-only stops.

uv run tools/audit_lidar_sources.py field BOOT AUDIT.json OUTPUT
python3 tools/audit_lidar_sources.py controls OUTPUT/152110_escape.npz RESULT.json
"""

import argparse
from bisect import bisect_right
from collections import defaultdict
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
N_PHASE = 21  # pose samples spanning a measured clockwise scan (~5 ms spacing)
OFFSETS = np.arange(-2, 3)


def extract(run, audit_path, out):
    import yaml
    from mcap_ros2.reader import read_ros2_messages
    from audit_lidar_tyres import stop_bins
    import replay_d455 as rr

    audit = json.loads(audit_path.read_text(encoding="utf8"))
    bag = str(next((run / "bag").glob("*.mcap")))
    odom = rr.odometry(run)
    chassis = rr.chassis_poses(run)
    arrival, scans = rr.lidar_evidence(run, odom, tyre_filter_mode=audit.get("tyre_filter_override"))
    approach = rr.command_guard_config()[2]["FootprintApproach"]
    vehicle = yaml.safe_load((run / "config/rover.yaml").read_text(encoding="utf8"))["drive"][
        "ros__parameters"
    ]
    lidar = yaml.safe_load((run / "config/lidar.yaml").read_text(encoding="utf8"))["lidar"]["ros__parameters"]
    offset = np.deg2rad(lidar["angle_offset_deg"])
    mounted = None
    for rec in read_ros2_messages(bag, topics=["/tf_static"]):
        for tf in rec.ros_msg.transforms:
            if (tf.header.frame_id, tf.child_frame_id) == ("chassis_link", "laser"):
                mounted = rr.transform(tf.transform)
    if mounted is None:
        raise ValueError("no measured laser mount")

    out.mkdir(parents=True, exist_ok=True)
    reports = {}
    for clip, data in audit["clips"].items():
        labels = defaultdict(set)
        held = [row for row in data["commands"] if row["downstream"].get("source") == "lidar"]
        for row in held:
            t = row["t"]
            scan = scans[bisect_right(arrival, t) - 1]
            if scan[2] != 0 or scan[-1] != "reconstructed":
                raise ValueError("expected upright scan with unaltered raw laser indices")
            ids = stop_bins(
                scan,
                rr.vehicle_pose(t, odom),
                np.asarray(row["twist"]) * row["downstream"]["selector_scale"],
                approach,
            )
            labels[round(scan[0] * 1e9)].update(ids)
        if not labels:
            continue
        begin, end = min(labels) - 10_000_000_000, max(labels) + 10_000_000_000
        wheel_t, steering = [], []
        for rec in read_ros2_messages(
            bag, topics=["/rover/wheel_states"], start_time=begin - 200_000_000, end_time=end
        ):
            m = rec.ros_msg
            wheel_t.append(rr.stamp(m.header))
            valid = {w.name: w.steer for w in m.wheels if not w.hardware_error}
            steering.append([valid.get(k, np.nan) for k in vehicle["wheels"]])
        wheel_t = np.asarray(wheel_t)
        steering = np.asarray(steering)
        timeline, ranges, intensities, lab, transforms, heights, steers = [], [], [], [], [], [], []
        for rec in read_ros2_messages(bag, topics=["/scan"], start_time=begin, end_time=end):
            m = rec.ros_msg
            t = rr.stamp(m.header)
            if m.header.frame_id != "laser" or m.angle_min != 0:
                raise ValueError("unexpected raw range frame or layout")
            stamp = t + np.rint(np.linspace(0, m.scan_time * 1e9, N_PHASE)).astype(np.int64)
            poses, height = [], []
            for ti in stamp:
                a, b = rr.vehicle_pose(ti, odom), rr.vehicle_pose(ti, chassis)
                if a is None or b is None:
                    poses.append(np.full((4, 4), np.nan))
                    height.append(np.nan)
                else:
                    laser = a @ b @ mounted
                    poses.append(laser)
                    height.append(vehicle["wheel_radius"] + laser[2, 3] - a[2, 3])
            beam_steering = np.full((N_PHASE, len(vehicle["wheels"])), np.nan)
            if len(wheel_t):
                nearest = np.argmin(np.abs(stamp[:, None] - wheel_t[None, :]), axis=1)
                fresh = np.abs(wheel_t[nearest] - stamp) <= 45_000_000
                beam_steering[fresh] = steering[nearest[fresh]]
            steers.append(beam_steering)
            returns = np.asarray(m.ranges, np.float32)
            select = np.zeros(len(returns), bool)
            select[sorted(labels.get(round(t / 1e9 * 1e9), ()))] = True
            timeline.append(t)
            ranges.append(returns)
            intensities.append(np.asarray(m.intensities, np.uint8))
            lab.append(select)
            transforms.append(poses)
            heights.append(height)
        file = out / (clip + ".npz")
        np.savez_compressed(
            file,
            t=timeline,
            r=ranges,
            intensity=intensities,
            labels=lab,
            transforms=transforms,
            height=heights,
            steers=steers,
            inc=m.angle_increment,
            offset=offset,
        )
        with np.load(file) as d:
            reports[clip] = dict(held_commands=len(held), **score(dict(d)))
    return reports


def phase(bins, inc, offset):
    fraction = np.mod(offset - bins * inc, 2 * np.pi) / (2 * np.pi)
    return np.rint(fraction * (N_PHASE - 1)).astype(int)


def move_to_frame(world, pose):
    return np.einsum("ni,nij->nj", world - pose[:, :3, 3], pose[:, :3, :3])


def per_beam_projection(world, poses, inc, offset, n):
    """Reconstruct the target view at the acquisition time of its candidate beam."""
    xyz = (world - poses[N_PHASE // 2, :3, 3]) @ poses[N_PHASE // 2, :3, :3]
    for _ in range(2):
        theta = np.nan_to_num(np.arctan2(xyz[:, 1], xyz[:, 0]))
        bins = np.rint(theta / inc).astype(int) % n
        xyz = move_to_frame(world, poses[phase(bins, inc, offset)])
    return bins, xyz


def score(d):
    r, labels, poses, steer = d["r"], d["labels"], d["transforms"], d["steers"]
    n = r.shape[1]
    inc, offset = float(d["inc"]), float(d["offset"])
    sources = np.flatnonzero(labels.any(axis=1))
    if not len(sources):
        raise ValueError("no scored source beams")
    t = (d["t"] - d["t"][sources[0]]) / 1e9
    angular = np.arange(n) * inc
    front, rear = np.cos(angular) > np.cos(np.deg2rad(25)), np.cos(angular) < -np.cos(np.deg2rad(25))
    two = (((r < 0.28) & front).sum(axis=1) >= 30) & (((r < 0.28) & rear).sum(axis=1) >= 30)
    arcs = [
        a
        for a in np.split(np.flatnonzero(two), np.flatnonzero(np.diff(np.flatnonzero(two)) > 1) + 1)
        if len(a)
    ]
    all_height = []
    counts = defaultdict(int)
    for i in sources:
        ids = np.flatnonzero(labels[i])
        ray = np.column_stack([np.cos(ids * inc), np.sin(ids * inc), np.zeros(len(ids))])
        distance = r[i, ids]
        k = phase(ids, inc, offset)
        source_pose = poses[i, k]
        direction = np.einsum("nij,nj->ni", source_pose[:, :3, :3], ray)
        world = source_pose[:, :3, 3] + distance[:, None] * direction
        all_height.extend(d["height"][i, k] + distance * direction[:, 2])
        max_streak = np.zeros((4, len(ids)), int)
        streak = np.zeros_like(max_streak)
        previous = -np.inf
        # A stable opaque patch contradicts an entire angular neighbourhood
        # reaching farther on three consecutive measured revolutions.
        for j in np.flatnonzero((abs(t - t[i]) <= 3) & (abs(t - t[i]) >= 0.2)):
            if t[j] - previous > 0.17:
                streak[:] = 0
            previous = t[j]
            body_meas = r[j, (ids[:, None] + OFFSETS) % n]
            body_far = np.all(np.isfinite(body_meas) & (body_meas > distance[:, None] + 0.05), axis=1)
            same_steer = np.all(np.abs(steer[j, k] - steer[i, k]) <= np.deg2rad(2.0), axis=1)
            bins, local = per_beam_projection(world, poses[j], inc, offset, n)
            expected = np.hypot(local[:, 0], local[:, 1])
            measured = r[j, (bins[:, None] + OFFSETS) % n]
            # Match short baselines and the scan height of an opaque, vertically
            # extended patch. A longer return is evidence; Inf is missing data.
            target_pose = poses[j, phase(bins, inc, offset)]
            baseline = np.linalg.norm(source_pose[:, :3, 3] - target_pose[:, :3, 3], axis=1)
            trace = np.einsum("nij,nij->n", source_pose[:, :3, :3], target_pose[:, :3, :3])
            almost_same_pose = (baseline <= 0.035) & ((trace - 1) / 2 >= np.cos(np.deg2rad(5.0)))
            world_far = (
                (baseline <= 0.15)
                & (abs(local[:, 2]) <= 0.015)
                & np.all(np.isfinite(measured) & (measured > expected[:, None] + 0.05), axis=1)
            )
            streak = np.where(
                np.array([body_far, body_far & same_steer, world_far, world_far & almost_same_pose]),
                streak + 1,
                0,
            )
            max_streak = np.maximum(max_streak, streak)
        for name, count in zip(
            ("chassis", "chassis_same_steering", "room", "room_almost_same_pose"),
            (max_streak >= 3).sum(axis=1),
        ):
            counts[name] += int(count)
        counts["both_chassis_and_room"] += int(np.count_nonzero((max_streak[0] >= 3) & (max_streak[2] >= 3)))
        counts["both_same_steering_and_room"] += int(
            np.count_nonzero((max_streak[1] >= 3) & (max_streak[2] >= 3))
        )
    height = np.asarray(all_height)
    return {
        "source_scans": len(sources),
        "endpoints": int(labels.sum()),
        "in_front_or_rear_25deg": int(labels[:, front | rear].sum()),
        "saturated_intensity": int(np.count_nonzero(labels & (d["intensity"] == 255)))
        if "intensity" in d
        else None,
        "consecutive_longer_return_contradictions": dict(counts),
        "near_two_sided_intervals_s": [[round(t[a[0]], 3), round(t[a[-1]], 3), len(a)] for a in arcs],
        "level_floor_height_m_min_median": np.nanpercentile(height, [0, 50]).round(4).tolist()
        if np.isfinite(height).any()
        else None,
        "within_3cm_of_nominal_floor": int(np.count_nonzero(abs(height) <= 0.03)),
        "with_height_estimate": int(np.isfinite(height).sum()),
    }


def controls(file):
    """Re-raycast the measured scan timing and poses with known paired near panels."""
    sys.path.insert(0, str(ROOT / "ros2_ws/src/rover_sim"))
    from rover_sim.world import World
    import yaml

    with np.load(file) as data:
        d = dict(data)
    t, inc, offset = d["t"], float(d["inc"]), float(d["offset"])
    sources = np.flatnonzero(d["labels"].sum(axis=1) > 100)
    if not len(sources):
        raise ValueError("matched control needs the dense corridor episode")
    t0 = t[sources[0]]
    take = abs(t - t0) <= 4_000_000_000
    for key in ("r", "labels", "t", "height", "transforms", "steers", "intensity"):
        d[key] = d[key][take]
    centre = np.flatnonzero(d["t"] == t0)[0]
    pose = d["transforms"][centre, N_PHASE // 2]
    n = d["r"].shape[1]
    angles = inc * np.arange(n)
    panels = [[0.15, -0.10, 0.15, 0.10], [-0.18, -0.10, -0.18, 0.10]]
    wall = World({"walls": [[-8, -8, 8, -8, 8, 8, -8, 8, -8, -8]]})
    body_world = World({"walls": panels})
    body = body_world.cast((0.0, 0.0), angles, 20.0)

    def fixed_xy(v):
        local = np.asarray(v).reshape(-1, 2)
        return (local @ pose[:2, :2].T + pose[:2, 3]).ravel().tolist()

    scene = World({"walls": [fixed_xy(v) for v in panels]})
    room, background = [], []
    for p in d["transforms"]:
        phase_id = phase(np.arange(n), inc, offset)
        beam_poses = p[phase_id]
        rays = np.cos(angles)[:, None] * beam_poses[:, :3, 0] + np.sin(angles)[:, None] * beam_poses[:, :3, 1]
        theta = np.arctan2(rays[:, 1], rays[:, 0])
        scale = np.hypot(rays[:, 0], rays[:, 1])
        fixed, far = np.full(n, np.inf), np.full(n, np.inf)
        for k in np.unique(phase_id):
            ix = phase_id == k
            fixed[ix] = scene.cast(p[k, :2, 3], theta[ix], 20.0) / scale[ix]
            far[ix] = wall.cast(p[k, :2, 3] - pose[:2, 3], theta[ix], 20.0) / scale[ix]
        room.append(fixed)
        background.append(far)
    del d["intensity"]  # the renderer models range, without a reflectance channel
    cfg = yaml.safe_load((ROOT / "ros2_ws/src/rover_sim/config/sim.yaml").read_text(encoding="utf8"))[
        "sim_world"
    ]["ros__parameters"]
    results = {"noise_seed": 6, "range_sigma_m": cfg["lidar_sigma"], "dropout": cfg["lidar_dropout"]}
    active = abs(d["t"] - t0) <= 700_000_000
    for name, model in (
        ("fixed_room", room),
        ("rigid_chassis", body),
        ("transient_chassis", np.where(active[:, None], body, np.inf)),
    ):
        ranges = np.minimum(model, background)
        # Score interior surfaces and both sides of the same event, excluding
        # grazing silhouette boundaries. Controls share the field scan cadence.
        labels = (ranges < 0.27) & (np.abs(np.cos(angles)) > np.cos(np.deg2rad(15))) & active[:, None]
        results[name] = score(dict(d, r=ranges, labels=labels))
        rng = np.random.default_rng(6)
        noisy = ranges.copy()
        hit = np.isfinite(noisy)
        noisy[hit] += rng.normal(size=hit.sum()) * (cfg["lidar_sigma"] + 0.004 * noisy[hit])
        noisy[rng.random(noisy.shape) < cfg["lidar_dropout"]] = np.inf
        results[name + "_noise"] = score(dict(d, r=noisy, labels=labels & np.isfinite(noisy)))
    return results


def main():
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cmds = cli.add_subparsers(dest="mode", required=True)
    field = cmds.add_parser("field")
    for k in ("run", "audit", "out"):
        field.add_argument(k, type=Path)
    control = cmds.add_parser("controls")
    control.add_argument("sample", type=Path)
    control.add_argument("output", type=Path)
    args = cli.parse_args()
    if args.mode == "field":
        result = extract(args.run, args.audit, args.out)
        output = args.out / "source-evidence.json"
    else:
        result = controls(args.sample)
        output = args.output
    output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
