# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "mcap-ros2-support", "PyYAML", "lz4", "zstandard"]
# ///
"""Compare the retained depth memory and nvblox on archived D455 clips."""
import argparse
from collections import Counter
from contextlib import contextmanager
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

import numpy as np
import yaml

import replay_d455 as replay
from rover_autonomy.depth_pipeline import DepthPipeline
from rover_autonomy.native_depth import native_depth


def cells(xy, voxel):
    return set(map(tuple, np.floor(xy / voxel).astype(np.int64)))


def slice_states(msg, xy):
    """Apply the release-3.2 Nav2 plugin's nearest-cell and lethal rules."""
    distances = np.asarray(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
    pos = (np.asarray(xy, dtype=np.float32) - np.float32([msg.origin.x, msg.origin.y])) / msg.resolution
    # C++ round() rounds half away from zero.
    x, y = (np.copysign(np.floor(np.abs(pos) + .5), pos).astype(int)).T
    inside = (0 <= x) & (x < msg.width) & (0 <= y) & (y < msg.height)
    values = np.full(len(x), np.nan, dtype=np.float32)
    values[inside] = distances[y[inside], x[inside]]
    known = np.isfinite(values) & (values != np.float32(msg.unknown_value))
    return known, known & (values <= 0)


def fixed_points(local, pose):
    return local @ pose[:3, :local.shape[1]].T + pose[:3, 3]


def stable_info(bag, topic):
    fields = ("width", "height", "distortion_model", "d", "k", "r", "p", "binning_x", "binning_y", "roi")
    samples = [r.ros_msg for r in replay.read_ros2_messages(bag, topics=[topic])]
    if not samples:
        raise ValueError(f"{bag.name} has no {topic}")
    first = samples[0]
    first_values = tuple(repr(getattr(first, key)) for key in fields)
    if any(m.header.frame_id != first.header.frame_id or
           tuple(repr(getattr(m, key)) for key in fields) != first_values for m in samples[1:]):
        raise ValueError(f"{bag.name} changes intrinsics on {topic}")
    return first


def rgb_witnesses(depth, scale, info, color_info, color_tf, segment, pose, config):
    rays, z = replay.candidate.deproject(depth * scale, *replay.intrinsics(info), 1)
    points = rays * z[:, None]
    points = points[(z >= config.min_range) & (np.linalg.norm(points, axis=1) <= config.max_range)]
    group = replay.rgb_region(points, color_tf, color_info, segment)
    points = points[group]
    # Compare returns within the native height band at the original exposure.
    height = fixed_points(points, pose)[:, 2] + config.base_height
    return points[(height > config.climbable_height) & (height <= config.obstacle_max)]


def outside_view(points, camera, info, config):
    optical = (points - camera[:3, 3]) @ camera[:3, :3]
    x, y, z = optical.T
    fx, fy, cx, cy = replay.intrinsics(info)
    return ((z < config.min_range) | (z > config.max_range) |
            (fx * x < -cx * z) | (fx * x >= (info.width - cx) * z) |
            (fy * y < -cy * z) | (fy * y >= (info.height - cy) * z))


def label_regions(path):
    if path is None:
        return []
    rows = json.loads(path.read_text(encoding="utf8"))
    for row in rows:
        x0, y0, x1, y1 = row["bounds_odom_m"]
        if (row["kind"] not in {"drop_lip", "empty_floor", "low_object"} or
                not all(map(math.isfinite, [x0, y0, x1, y1])) or
                not (x0 < x1 and y0 < y1 and 0 < row["start_ns"] <= row["end_ns"])):
            raise ValueError(f"invalid survey label {row}")
    return rows


def region_cells(bounds, voxel):
    x0, y0, x1, y1 = np.ceil(np.array(bounds) / voxel - .5).astype(int)
    return {(x, y) for y in range(y0, y1) for x in range(x0, x1)}


def tally(totals, kind, targets, occupied, voxel, esdf=None):
    if not targets:
        return
    row = totals.setdefault(kind, Counter())
    row.update(frames=1, cell_samples=len(targets), cpu_marks=len(targets & occupied))
    if esdf is not None:
        xy = (np.array(sorted(targets)) + .5) * voxel
        known, lethal = slice_states(esdf, xy)
        row.update(paired_frames=1, paired_cell_samples=len(targets),
                   paired_cpu_marks=len(targets & occupied), gpu_marks=int(lethal.sum()),
                   gpu_unknown=int((~known).sum()))


def gpu_unavailable():
    try:
        import rclpy  # noqa: F401
        from rover_autonomy.nvblox_runtime import unavailable_reason
    except ImportError:
        return "sourced Linux Humble Python environment is unavailable"
    if shutil.which("ros2") is None:
        return "ros2 CLI is unavailable"
    reason = unavailable_reason()
    if reason:
        return reason
    try:
        from nvblox_msgs.msg import DistanceMapSlice  # noqa: F401
    except ImportError:
        return "nvblox_msgs is unavailable in this Python environment"
    return None


@contextmanager
def gpu_replay(height, params, info):
    """Use the production launch, in a loopback ROS domain, for one clip."""
    from array import array
    from types import SimpleNamespace
    from geometry_msgs.msg import TransformStamped
    from nvblox_msgs.msg import DistanceMapSlice
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2, RegionOfInterest
    from tf2_ros import TransformBroadcaster

    # Use a separate domain for concurrent local work. Set localhost before rclpy init.
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    domain = 10 + os.getpid() % 90
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain))
    launch = ["ros2", "launch", "rover_autonomy", "nvblox.launch.py", "use_sim_time:=true",
              f"base_height_override:={height}"]
    with subprocess.Popen(launch, env=env) as process:
        context = rclpy.context.Context()
        node, executor = None, None
        try:
            rclpy.init(args=[], context=context, domain_id=domain)
            node = rclpy.create_node("compare_nvblox", context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            clock = node.create_publisher(Clock, "/clock", qos_profile_sensor_data)
            depth = node.create_publisher(Image, params["depth_topic"], 4)
            camera = node.create_publisher(CameraInfo, params["info_topic"], 4)
            tf = TransformBroadcaster(node)
            state = SimpleNamespace(slice=None, published=0, integrated=set())

            def on_slice(msg):
                if msg.width and msg.height and np.any(np.asarray(msg.data) != msg.unknown_value):
                    if msg.header.frame_id != "odom" or not msg.resolution > 0:
                        raise ValueError("unexpected ESDF slice frame or resolution")
                    state.slice = msg
                    state.published += 1

            node.create_subscription(DistanceMapSlice, "/nvblox_node/static_map_slice", on_slice, 4)
            node.create_subscription(PointCloud2, f"/nvblox_node/back_projected_depth/{info.header.frame_id}",
                                     lambda msg: state.integrated.add(replay.stamp(msg.header)), 10)
            roi = RegionOfInterest(**{k: getattr(info.roi, k) for k in
                                      ("x_offset", "y_offset", "height", "width", "do_rectify")})
            calibration = CameraInfo(width=info.width, height=info.height, distortion_model=info.distortion_model,
                                     d=list(info.d), k=list(info.k), r=list(info.r), p=list(info.p),
                                     binning_x=info.binning_x, binning_y=info.binning_y, roi=roi)

            def pump(seconds):
                until = time.monotonic() + seconds
                while (left := until - time.monotonic()) > 0:
                    executor.spin_once(timeout_sec=left)
                    if process.poll() is not None:
                        raise RuntimeError("nvblox launch exited during replay")

            deadline = time.monotonic() + 20
            while not (depth.get_subscription_count() and camera.get_subscription_count() and
                       clock.get_subscription_count() and
                       node.count_publishers("/nvblox_node/static_map_slice")):
                if time.monotonic() >= deadline:
                    raise RuntimeError("nvblox endpoints did not appear within 20 s")
                pump(.05)

            def send(msg, ts, available_ns, body, pose):
                stamp = Time(nanoseconds=ts).to_msg()
                transforms = []
                for parent, child, matrix in (("odom", "base_link", body),
                                               ("base_link", msg.header.frame_id, pose)):
                    tr = TransformStamped()
                    tr.header.stamp, tr.header.frame_id, tr.child_frame_id = stamp, parent, child
                    v, q = tr.transform.translation, tr.transform.rotation
                    v.x, v.y, v.z = map(float, matrix[:3, 3])
                    q.x, q.y, q.z, q.w = Rotation.from_matrix(matrix[:3, :3]).as_quat()
                    transforms.append(tr)
                tf.sendTransform(transforms)
                image = Image(width=msg.width, height=msg.height, encoding=msg.encoding,
                              is_bigendian=msg.is_bigendian, step=msg.step, data=array("B", msg.data))
                image.header.stamp, image.header.frame_id = stamp, msg.header.frame_id
                calibration.header = image.header
                # Let TF and the exact image/info pair reach the queue before advancing
                # sim time. Evaluate an ESDF generated on this clock step.
                camera.publish(calibration)
                depth.publish(image)
                pump(.05)
                before = state.published
                clock.publish(Clock(clock=Time(nanoseconds=available_ns).to_msg()))
                pump(.10)
                return state.slice if state.published > before else None

            yield send, state
        finally:
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()
            if context.ok():
                rclpy.shutdown(context=context)
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()


@contextmanager
def cpu_only():
    yield None, None


def compare_clip(bag, archive, params, vehicle, surveyed, has_gpu):
    mount, color_tf, odom, chassis, scans, twists = archive
    cfg = replay.candidate.DepthConfig(**{k: params[k] for k in vars(replay.candidate.DepthConfig())
                                         if k in params})
    cfg.base_height = vehicle["wheel_radius"]
    cfg.corridor_half_width = vehicle["footprint_half"][1]
    memory = DepthPipeline(cfg, params["obstacle_confirm_frames"], params["drop_confirm_frames"],
                           footprint_half=tuple(vehicle["footprint_half"]), depth_backend="numpy")
    info = stable_info(bag, replay.DINFO)
    annotations = replay.paired_annotations(bag) if bag.parent.name == "151956_escape" else {}
    color_info = stable_info(bag, replay.CINFO) if annotations else None
    regions = [(row, region_cells(row["bounds_odom_m"], cfg.voxel)) for row in surveyed
               if row["clip"] == bag.parent.name]
    counts, scores, targets = Counter(), {}, []
    previous, first_depth = None, None
    with (gpu_replay(cfg.base_height, params, info) if has_gpu else cpu_only()) as (send, gpu):
        for rec in replay.read_ros2_messages(bag, topics=[replay.DEPTH]):
            msg, receipt = rec.ros_msg, rec.log_time_ns
            ts = replay.stamp(msg.header)
            if first_depth is None:
                first_depth = ts
            counts["depth_frames"] += 1
            replay.apply_twists(memory.memory, twists, previous, receipt)
            counts["lidar_scans"] += replay.apply_scans(memory.memory, scans, previous, receipt)[0]
            previous = receipt
            body, face = replay.vehicle_pose(ts, odom), replay.vehicle_pose(ts, chassis)
            if body is None or face is None or not -.05e9 <= receipt-ts < .35e9:
                counts["unregistered_frames"] += 1
                continue
            if (msg.header.frame_id, msg.width, msg.height) != (info.header.frame_id, info.width, info.height):
                raise ValueError(f"image does not match CameraInfo at {ts}")
            native, scale = native_depth(msg.data, msg.width, msg.height, msg.step, msg.encoding,
                                        msg.is_bigendian, params["depth_scale"])
            pose = face @ mount
            camera = body @ pose
            result = memory.update(ts / 1e9, native, scale, replay.intrinsics(info), pose[:3, :3],
                                   pose[:3, 3], body[:3, :3], body[:3, 3])
            memory.memory.expire(receipt / 1e9)
            obstacles = cells(memory.memory.snapshot(), cfg.voxel)
            drops = cells(memory.memory.drop_snapshot(), cfg.voxel)
            marks = obstacles | drops
            counts.update(cpu_retained_obstacle_cell_samples=len(obstacles),
                          cpu_retained_drop_cell_samples=len(drops))
            esdf = send(msg, ts, receipt, body, pose) if send else None
            counts["paired_esdf_frames"] += int(esdf is not None)
            counts["registered_frames"] += 1

            floor = fixed_points(result.extra["floor_points_base"], body)
            tally(scores, "native_floor_conflicts", cells(floor[:, :2], cfg.voxel), marks, cfg.voxel, esdf)
            tally(scores, "cpu_retained_lip_agreement", drops, marks, cfg.voxel, esdf)
            if ts in annotations:
                _, _, (kind, *segment) = annotations[ts]
                if kind == "chair":
                    counts["chair_rgb_labels"] += 1
                    witnesses = rgb_witnesses(native, scale, info, color_info, color_tf, segment, pose, cfg)
                    if len(witnesses):
                        counts["chair_labels_with_height_matched_depth"] += 1
                        points = fixed_points(witnesses, camera)
                        tally(scores, "rgb_low_object", cells(points[:, :2], cfg.voxel), marks, cfg.voxel, esdf)
                        targets.append((ts, points))
            targets = [(seen, xy) for seen, xy in targets if ts - seen <= 3e9]
            delayed, blind = set(), set()
            for seen, points in targets:
                if seen < ts:
                    # The projected obstacle must stay within the analysis window.
                    nearby = np.linalg.norm(points[:, :2] - body[:2, 3], axis=1) <= cfg.max_range
                    if ts - seen >= .5e9:
                        delayed |= cells(points[nearby, :2], cfg.voxel)
                    sel = nearby & outside_view(points, camera, info, cfg)
                    blind |= cells(points[sel, :2], cfg.voxel)
            tally(scores, "rgb_low_object_0_5_to_3_s_later", delayed, marks, cfg.voxel, esdf)
            tally(scores, "rgb_low_object_out_of_view", blind, marks, cfg.voxel, esdf)
            for label, region in regions:
                if label["start_ns"] <= ts <= label["end_ns"]:
                    tally(scores, f"surveyed_{label['kind']}", region, marks, cfg.voxel, esdf)
    if gpu:
        counts["gpu_integrated_depth_acks"] = len(gpu.integrated)
        counts["gpu_nonempty_esdf_slices"] = gpu.published
    return dict(clip=bag.parent.name, counts=counts, scores=scores, first_depth_ns=first_depth)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="path to 20261210-151147_boot")
    parser.add_argument("--survey-labels", type=Path, help="independent labelled odom regions (docs/03)")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    clips = sorted(args.run.glob("clips/*/*.mcap"))
    if not clips or not list((args.run / "bag").glob("*.mcap")):
        parser.error("expected native depth clips and the boot bag with calibrated TF and odometry")
    reason = gpu_unavailable()
    params = yaml.safe_load((replay.ROOT / replay.PKG / "config/depth.yaml").read_text(
        encoding="utf8"))["depth_obstacles"]["ros__parameters"]
    vehicle = yaml.safe_load((args.run / "config/rover.yaml").read_text(
        encoding="utf8"))["drive"]["ros__parameters"]
    twists = []
    trajectory = replay.odometry(args.run, twists=twists)
    chassis = replay.chassis_poses(args.run)
    mount, color_tf, _ = replay.calibration(args.run)
    if mount is None or not len(trajectory[0]) or not len(chassis[0]):
        parser.error("run is missing the calibrated camera mount or timestamped pose")
    archive = mount, color_tf, trajectory, chassis, replay.lidar_evidence(args.run, trajectory), twists
    labels = label_regions(args.survey_labels)
    nvblox_config = replay.ROOT / replay.PKG / "config/nvblox.yaml"
    report = dict(run=args.run.name, gpu_unavailable=reason, surveyed_labels=len(labels), clips=[],
                  cpu_source_sha256=replay.production_fingerprint(),
                  nvblox_config_sha256=sha256(nvblox_config.read_bytes()).hexdigest())
    for bag in clips:
        report["clips"].append(compare_clip(bag, archive, params, vehicle, labels, reason is None))
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    if reason is None and any(not c["counts"]["paired_esdf_frames"] or
                              not c["counts"]["gpu_integrated_depth_acks"] for c in report["clips"]):
        parser.exit(1, "No usable GPU integration or ESDF samples for one or more clips. See the report.\n")


if __name__ == "__main__":
    main()
