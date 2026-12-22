# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "mcap-ros2-support", "PyYAML", "lz4", "zstandard"]
# ///
"""Replay archived D455 geometry on the same measured depth and recorded mount.

Run with uv run tools/replay_d455.py LOGS/vehicle_runs --output report.json.
The baseline is the tracked geometry/config at 2998556, loaded with git show.
The capture files are read-only. This replays geometry, not camera firmware.
"""
import argparse
from collections import Counter
from dataclasses import dataclass, fields
from bisect import bisect_left, bisect_right
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from time import perf_counter_ns
from timeit import timeit
import types

from mcap_ros2.reader import read_ros2_messages
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
PKG = Path("ros2_ws/src/rover_autonomy")
sys.path.insert(0, str(ROOT / PKG))
sys.path.insert(0, str(ROOT / "ros2_ws/src/rover_lidar"))
from rover_autonomy import depth_filter as candidate
from rover_autonomy.escape import choose_heading
from rover_autonomy.floor_support import motion_policy
from rover_autonomy.moving_obstacles import MovingObstacleTracker
from rover_autonomy.retained_objects import OdometryYaw
from rover_autonomy.terrain import TerrainConfig, drop_motion_limit, swept_limit
from rover_lidar.wheel_returns import WheelReturnFilter

DEPTH = "/camera/camera/depth/image_rect_raw"
COLOR = "/camera/camera/color/image_raw"
DINFO = "/camera/camera/depth/camera_info"
CINFO = "/camera/camera/color/camera_info"
BASELINE = "29985568ce183cb33184201781d5dc48bba66282"
SELECTED = "/cmd_vel/autonomy_selected"
FOOTPRINT = "/local_costmap/published_footprint"
LIDAR_BEARINGS = "/rover/lidar_beam_bearings"

# A narrow segment inside one visible lower leg per selected colour frame.
# Coordinates are in the 640x480 RGB image rotated 180 degrees for viewing.
# Selected from RGB before running either filter. Chairs are behind glass.
# Entries are (target, x1, y1, x2, y2, radius_px); consecutive frames can
# contain the same physical object. Indices are zero-based within 151956_escape.
RGB_LABELS = {
    13: ("pedestrian", 514, 228, 519, 247, 4),
    17: ("pedestrian", 463, 222, 468, 251, 5),
    20: ("pedestrian", 308, 222, 307, 249, 5),
    29: ("chair", 104, 200, 108, 247, 2),
    35: ("chair", 97, 196, 102, 240, 2),
    46: ("chair", 56, 202, 61, 248, 2),
    50: ("chair", 94, 202, 98, 252, 2),
    52: ("chair", 102, 202, 106, 251, 2),
    57: ("chair", 142, 201, 147, 254, 2),
    66: ("chair", 69, 200, 82, 255, 2),
}


def git_file(path):
    return subprocess.check_output(
        ["git", "-C", str(ROOT), "show", f"{BASELINE}:{path.as_posix()}"], encoding="utf-8")


def load_filters():
    old = types.ModuleType("d455_replay_baseline")
    sys.modules[old.__name__] = old
    source = git_file(PKG / "rover_autonomy/depth_filter.py")
    exec(compile(source, f"{BASELINE}:depth_filter.py", "exec"), old.__dict__)
    path = PKG / "config/depth.yaml"
    return [(module, yaml.safe_load(data)["depth_obstacles"]["ros__parameters"])
            for module, data in [(old, git_file(path)), (candidate, (ROOT / path).read_text(encoding="utf8"))]]


def stamp(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def rotation_matrix(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def odometry(run, *, twists=None):
    """Capture-time odom -> base_link, including the archived IMU-fused roll and pitch."""
    poses = {}
    full = next((run / "bag").glob("*.mcap"))
    for rec in read_ros2_messages(str(full), topics=["/odometry/local"]):
        m = rec.ros_msg
        if m.header.frame_id != "odom" or m.child_frame_id != "base_link":
            continue
        p, q = m.pose.pose.position, m.pose.pose.orientation
        if twists is not None:
            w = m.twist.twist.angular
            rate = OdometryYaw.rate((q.w,q.x,q.y,q.z), w.y, w.z)
            twists.append((rec.log_time_ns, stamp(m.header)*1e-9, rate))
        quat = np.array([q.x, q.y, q.z, q.w])
        norm = np.linalg.norm(quat)
        if not np.isfinite(norm) or norm < 1e-6 or not np.isfinite([p.x, p.y, p.z]).all():
            continue
        poses[stamp(m.header)] = (np.array([p.x, p.y, p.z]), quat / norm)
    times = np.array(sorted(poses), dtype=np.int64)
    return times, [poses[t] for t in times]


def apply_twists(memory, twists, previous, arrival):
    """Feed only odometry that had arrived by this exposure's recorded receipt."""
    begin = arrival-350_000_000 if previous is None else previous
    first = bisect_right(twists, begin, key=lambda sample: sample[0])
    end = bisect_right(twists, arrival, key=lambda sample: sample[0])
    for _, stamp_s, rate in twists[first:end]:
        memory.twist_yaw.add(stamp_s, rate)


def chassis_poses(run):
    """The flip estimator publishes the stamped base_link -> chassis_link rotation."""
    poses = {}
    for rec in read_ros2_messages(str(next((run/"bag").glob("*.mcap"))),topics=["/tf"]):
        for m in rec.ros_msg.transforms:
            if (m.header.frame_id,m.child_frame_id) == ("base_link","chassis_link"):
                p,q = m.transform.translation,m.transform.rotation
                quat = np.array([q.x,q.y,q.z,q.w])
                poses[stamp(m.header)] = (np.array([p.x,p.y,p.z]), quat/np.linalg.norm(quat))
    times = np.asarray(sorted(poses),dtype=np.int64)
    return times, [poses[t] for t in times]


def map_poses(run):
    """Recorded map <- odom <- base_link, using corrections available at receipt."""
    full = next((run / "bag").glob("*.mcap"))
    correction = None
    poses = {}
    for rec in read_ros2_messages(str(full), topics=["/tf"]):
        base_transforms = []
        for tf in rec.ros_msg.transforms:
            frames = tf.header.frame_id, tf.child_frame_id
            if frames == ("map", "odom"):
                correction = transform(tf.transform)
            elif frames == ("odom", "base_link"):
                base_transforms.append(tf)
        if correction is None:
            continue
        for tf in base_transforms:
            body = correction @ transform(tf.transform)
            yaw = np.arctan2(body[1, 0], body[0, 0])
            poses[stamp(tf.header)] = (*body[:2, 3], yaw)
    return sorted(poses.items())


def vehicle_pose(time_ns, trajectory):
    """Match a TF-style interpolation or reject a missing pose / >100 ms bracket."""
    time, poses = trajectory
    i = bisect_left(time, time_ns)
    if i < len(time) and time[i] == time_ns:
        p, q = poses[i]
    else:
        if i == 0 or i >= len(time) or time[i]-time[i-1] > 100_000_000:
            return None
        w = (time_ns-time[i-1]) / (time[i]-time[i-1])
        a, qa = poses[i-1]
        b, qb = poses[i]
        p = (1-w)*a + w*b
        dot = float(qa @ qb)
        if dot < 0:
            qb, dot = -qb, -dot
        if dot > .9995:
            q = (1-w)*qa + w*qb
            q /= np.linalg.norm(q)
        else:
            angle = np.arccos(dot)
            q = (np.sin((1-w)*angle)*qa + np.sin(w*angle)*qb) / np.sin(angle)
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = rotation_matrix(q), p
    return out


def recorded_upright_scans(direct, transforms, trajectory):
    """Use the actual navigation measurements and their exact emitted relay transforms."""
    scans = []
    for t in direct.keys() & transforms.keys():
        arrival,m = direct[t]
        received,relay = transforms[t]
        receipt = max(arrival,received)
        if not -50_000_000 <= receipt-t < 350_000_000:
            continue
        body = vehicle_pose(t,trajectory)
        if body is None:
            continue
        fixed = body @ relay
        scans.append((receipt,(t/1e9,m.ranges,m.angle_min,m.angle_increment,m.range_min,m.range_max,
                               fixed[:3,:3],fixed[:3,3],0,"recorded_upright")))
    return scans


def matching_beam_bearings(companions, scan_stamp, receipt_ns, scan):
    """Decode a raw scan's native bearings if its complete companion was available at receipt."""
    pair = companions.get((scan_stamp, scan.frame_id))
    if pair is None or pair[0] > receipt_ns:
        return None
    msg = pair[1]
    n = len(scan.ranges)
    fields = [(f.name,f.offset,f.datatype,f.count) for f in msg.fields]
    if (fields != [("bearing",0,7,1)] or msg.is_bigendian or msg.height != 1 or msg.width != n
            or msg.point_step != 4 or msg.row_step != 4*n or len(msg.data) != 4*n):
        return None
    values = np.frombuffer(bytes(msg.data),dtype="<f4")
    measured = np.isfinite(scan.ranges)
    if (np.any(~np.isnan(values[~measured])) or not np.all(np.isfinite(values[measured]))
            or np.any(values[measured] < 0) or np.any(values[measured] > np.float32(2*np.pi))):
        return None
    # A wrong permutation can have the right count and stamp. Allow only
    # float32 wire rounding at the half-bin and 2π boundaries.
    centres = scan.angle_min + np.flatnonzero(measured)*scan.angle_increment
    error = (values[measured].astype(float)-centres+np.pi) % (2*np.pi)-np.pi
    if np.any(abs(error) > scan.angle_increment/2 + 1e-6):
        return None
    return values


def lidar_evidence(run, trajectory, *, tyre_filter_mode=None, scan_durations=None):
    """Read the navigation stream if recorded; otherwise reconstruct demonstrated upright scans.

    The field recorder kept /scan and the matching laser_upright TF. Pair an
    exact stamp and validate raw laser origin/heading against that relay TF.
    Count receipt at the later of the scan and the relay TF's bag timestamps.
    """
    full = str(next((run/"bag").glob("*.mcap")))
    chassis_times, chassis = [], []
    raw, external, direct, upright, companions = {}, {}, {}, {}, {}
    saw_direct = False
    mounted, mount_q = None, None
    wheel_times, wheel_states = [], []
    for rec in read_ros2_messages(full, topics=["/tf", "/tf_static", "/scan", "/scan_external",
                                                "/scan_upright","/rover/wheel_states",LIDAR_BEARINGS]):
        msg = rec.ros_msg
        if rec.channel.topic == LIDAR_BEARINGS:
            if rec.schema.name == "sensor_msgs/msg/PointCloud2":
                companions.setdefault((stamp(msg.header),msg.header.frame_id),(rec.log_time_ns,msg))
            continue
        if rec.channel.topic == "/rover/wheel_states":
            wheel_times.append(rec.log_time_ns)
            wheel_states.append((stamp(msg.header)/1e9,msg.wheels))
            continue
        if rec.channel.topic in ("/scan","/scan_external","/scan_upright"):
            is_upright = rec.channel.topic == "/scan_upright"
            saw_direct |= is_upright
            if msg.header.frame_id == ("laser_upright" if is_upright else "laser"):
                collection = direct if is_upright else raw if rec.channel.topic == "/scan" else external
                sample = types.SimpleNamespace(frame_id=msg.header.frame_id,ranges=np.asarray(msg.ranges,np.float32),angle_min=msg.angle_min,
                                               angle_max=msg.angle_max,angle_increment=msg.angle_increment,
                                               range_min=msg.range_min,range_max=msg.range_max,scan_time=msg.scan_time)
                collection[stamp(msg.header)] = (rec.log_time_ns,sample)
            continue
        for tf in msg.transforms:
            pair = tf.header.frame_id, tf.child_frame_id
            if pair == ("chassis_link","laser"):
                mounted = transform(tf.transform)
                q = tf.transform.rotation
                mount_q = (q.w,q.x,q.y,q.z)
            elif pair == ("base_link","laser_upright"):
                upright[stamp(tf.header)] = (rec.log_time_ns, transform(tf.transform))
            elif pair == ("base_link","chassis_link"):
                chassis_times.append(rec.log_time_ns)
                chassis.append(transform(tf.transform))
    use_direct = saw_direct and tyre_filter_mode is None
    if scan_durations is not None:
        source = direct if use_direct else raw
        scan_durations.update((t / 1e9, sample.scan_time) for t, (_, sample) in source.items())
    scans = recorded_upright_scans(direct,upright,trajectory) if use_direct else []
    if not use_direct and mounted is not None:
        vehicle = yaml.safe_load((run/"config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
        current = yaml.safe_load((ROOT/"ros2_ws/src/rover_drive/config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
        # Test the current D200 CAD offset on D200 evidence; retain the old rig's own geometry.
        if vehicle["wheel_radius"] == current["wheel_radius"]:
            vehicle = current
        lidar = yaml.safe_load((ROOT/"ros2_ws/src/rover_lidar/config/lidar.yaml").read_text(encoding="utf8"))["lidar"]["ros__parameters"]
        rig = [(name,w["x"],w["y"],w.get("offset",0.)) for name,w in vehicle.get("wheels",{}).items()]
        angular_offset = np.deg2rad(lidar["angle_offset_deg"])
        next_wheel, mask = 0, None
        for t in sorted(raw.keys() & upright.keys(), key=lambda s:raw[s][0]):
            arrival, m = raw[t]
            received, relay = upright[t]
            j = bisect_right(chassis_times, received)-1
            body = vehicle_pose(t, trajectory)
            if j < 0 or body is None or not -.05e9 <= max(received,arrival)-t < .35e9:
                continue
            laser = chassis[j] @ mounted
            if (abs(laser[2,2]) < .9 or not np.allclose(laser[:3,3], relay[:3,3], atol=.001)
                    or not np.allclose(laser[:2,0]/np.linalg.norm(laser[:2,0]), relay[:2,0], atol=.01)):
                continue
            # /scan is the unmasked diagnostic stream. Reconstruct /scan_external
            # using the measured steering at each clockwise beam's acquisition.
            # Causally available encoder messages only, at scan assembly time.
            assembled = min(arrival, t+round(m.scan_time*1e9))
            if mask is None and rig:
                mask = WheelReturnFilter(
                    rig,vehicle["wheel_radius"],lidar["tyre_echo_half_width"],lidar["tyre_radius_margin"],
                    mounted[:3,3],mount_q,len(m.ranges),angular_offset,
                    tyre_outer_radius=vehicle.get("tyre_outer_radius",0.),
                    tyre_half_width=.5*vehicle.get("tyre_width",0.),
                    mode=tyre_filter_mode or lidar.get("tyre_filter_mode","calibrated_echo"))
            while next_wheel < len(wheel_times) and wheel_times[next_wheel] <= assembled:
                if mask is not None:
                    mask.update_wheels(*wheel_states[next_wheel])
                next_wheel += 1
            source = "reconstructed"
            if t in external and tyre_filter_mode is None:
                source = "recorded_external"
                external_arrival, observation = external[t]
                arrival = max(arrival,external_arrival)
                ranges = observation.ranges
                n_occluded = int(np.count_nonzero(np.isfinite(m.ranges) & ~np.isfinite(ranges)))
            else:
                ranges = m.ranges.copy()
                bearings = matching_beam_bearings(companions,t,max(received,arrival),m)
                if bearings is not None and mask is not None and mask.mode in ("cad_solid","cad_echo"):
                    source = "reconstructed_native_bearings"
                occluded = mask.mask(ranges,t/1e9,m.scan_time,beam_bearings=bearings) if mask is not None else []
                ranges[occluded] = np.nan
                n_occluded = len(occluded)
            amin = m.angle_min
            if laser[2,2] < 0:
                ranges, amin = ranges[::-1], -m.angle_max
            fixed = body @ relay
            scans.append((max(received,arrival), (t/1e9, ranges, amin, m.angle_increment,
                          m.range_min, m.range_max, fixed[:3,:3], fixed[:3,3],n_occluded,source)))
    if tyre_filter_mode is not None and not scans:
        raise ValueError("tyre filter comparison needs timestamp-matched raw scans and transforms")
    scans.sort(key=lambda x:x[0])
    return [r[0] for r in scans], [r[1] for r in scans]


def apply_scans(memory, timeline, previous, arrival):
    times, scans = timeline
    # New clips start with empty memory. Replaying earlier scans cannot
    # create marks and would leave stale clearance votes across clip gaps.
    if previous is None:
        return 0, 0, 0
    start, end = bisect_right(times, previous), bisect_right(times, arrival)
    for scan in scans[start:end]:
        memory.clear_scan(*scan[:8])
    used = scans[start:end]
    return end-start, sum(scan[8] for scan in used), sum(scan[9]=="recorded_upright" for scan in used)


def transform(msg):
    q, t = msg.rotation, msg.translation
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = rotation_matrix((q.x, q.y, q.z, q.w)), [t.x, t.y, t.z]
    return matrix


def calibration(run):
    static = {}
    unstable_times = []
    # Both recorded clip sets are upright. Drop frames during a reported
    # transition, or within one second after it, to mirror the node's gate.
    full = next((run / "bag").glob("*.mcap"))
    for rec in read_ros2_messages(str(full), topics=["/tf_static", "/rover/flip_state"]):
        msg = rec.ros_msg
        if rec.channel.topic == "/tf_static":
            for tf in msg.transforms:
                static[(tf.header.frame_id, tf.child_frame_id)] = transform(tf.transform)
        elif msg.inverted or msg.state != 0:
            unstable_times.append(stamp(msg.header))
    mount = static.get(("chassis_link", "camera_link"))
    if mount is None:
        return None, None, None
    depth = static["camera_link", "camera_depth_frame"] @ static["camera_depth_frame", "camera_depth_optical_frame"]
    color = static["camera_link", "camera_color_frame"] @ static["camera_color_frame", "camera_color_optical_frame"]
    return mount @ depth, np.linalg.inv(color) @ depth, np.sort(unstable_times)


def intrinsics(info):
    return (info.k[0], info.k[4], info.k[2], info.k[5])


def paired_annotations(bag):
    """Resolve labels only to exposures within 12 ms on the camera clock."""
    stamps = {DEPTH: [], COLOR: []}
    for rec in read_ros2_messages(str(bag), topics=stamps.keys()):
        stamps[rec.channel.topic].append(stamp(rec.ros_msg.header))
    depth_ns = np.array(stamps[DEPTH])
    pairs = {}
    for index, label in RGB_LABELS.items():
        rgb_ns = stamps[COLOR][index]
        depth_stamp = int(depth_ns[np.argmin(np.abs(depth_ns - rgb_ns))])
        skew_ms = (depth_stamp - rgb_ns) / 1e6
        if abs(skew_ms) > 12:
            raise ValueError(f"label {index} has {skew_ms:.1f} ms skew")
        pairs[depth_stamp] = (index, skew_ms, label)
    return pairs


def rgb_region(points, color_tf, info, segment):
    """Transform optical-frame source points into the distorted raw RGB image."""
    xyz = points @ color_tf[:3, :3].T + color_tf[:3, 3]
    x, y = xyz[:, 0] / xyz[:, 2], xyz[:, 1] / xyz[:, 2]
    if info.distortion_model != "plumb_bob":
        raise ValueError(f"unsupported RGB distortion: {info.distortion_model}")
    k1, k2, p1, p2, k3 = info.d
    r2 = x*x + y*y
    scale = 1 + r2 * (k1 + r2 * (k2 + r2*k3))
    fx, fy, cx, cy = intrinsics(info)
    u = info.width - 1 - (fx * (x*scale + 2*p1*x*y + p2*(r2 + 2*x*x)) + cx)
    v = info.height - 1 - (fy * (y*scale + p1*(r2 + 2*y*y) + 2*p2*x*y) + cy)
    x1, y1, x2, y2, radius = segment
    dx, dy = x2-x1, y2-y1
    where = np.clip(((u-x1)*dx + (v-y1)*dy) / (dx*dx + dy*dy), 0, 1)
    selected = np.flatnonzero((xyz[:, 2] > 0) & (np.hypot(u - x1 - where*dx, v - y1 - where*dy) <= radius))
    # Several native samples can project to one colour pixel. Keep its nearest
    # visible depth to avoid crediting a background sample behind a foreground.
    order = selected[np.argsort(xyz[selected, 2])]
    pixel_ids = np.rint(v[order]).astype(int) * info.width + np.rint(u[order]).astype(int)
    _, first = np.unique(pixel_ids, return_index=True)
    return order[first]


def matched_voxels(xy, marks, voxel):
    keys = {tuple(k) for k in np.floor(marks / voxel).astype(int)}
    samples = {tuple(k) for k in np.floor(xy / voxel).astype(int)}
    return len(keys & samples)


class ReplayFilter:
    def __init__(self, module, params, base_height, *, benchmark=False):
        self.module = module
        self.cfg = module.DepthConfig(**{f.name: params[f.name] for f in fields(module.DepthConfig)
                                         if f.name in params and f.name != "base_height"},
                                      base_height=base_height)
        self.memory = (production_pipeline(self.cfg, params) if module is candidate else
                       module.Persistence(params.get("persist_frames", 3), params.get("persist_need", 2),
                                          self.cfg.voxel))
        self.timing = []
        self.benchmark = benchmark
        self.stage_times = {}
        if benchmark and module is candidate:
            stages = ((self.memory, "update", "depth_pipeline"),
                      (self.memory.backend, "project", "deprojection"),
                      (self.memory.backend, "classify", "bands_and_voxels"),
                      (self.memory.elevation, "observe", "rolling_elevation"),
                      (self.memory.surfaces, "update", "surface_confirmation"),
                      (self.memory.memory, "update", "retained_memory"))
            for owner, name, label in stages:
                setattr(owner, name, self.timed(getattr(owner, name), label))
        self.counts = Counter()

    def timed(self, call, label):
        samples = self.stage_times.setdefault(label, [])

        def measured(*args, **kwargs):
            result = None

            def invoke():
                nonlocal result
                result = call(*args, **kwargs)

            samples.append(1000*timeit(invoke, setup="import gc; gc.enable()", number=1))
            return result

        return measured

    def frame(self, mm, intr, pose, capture_ns, body):
        extra = {}
        t0 = perf_counter_ns()
        if self.module is candidate:
            result = self.memory.update(capture_ns/1e9, mm, .001, intr, pose[:3, :3], pose[:3, 3],
                                        body[:3, :3], body[:3, 3])
            self.result = result
            extra, marks, drops, patch, stats = result.extra, result.obstacles, result.drops, result.patch, result.stats
            extra["replayed_guard_xy"] = result.guard
            extra["replayed_collision_xy"] = result.collision
            extra["replayed_drop_world"] = self.memory.memory.drop_snapshot()
            clear = extra["clear"]
            self.counts["frames_with_guard"] += int(bool(len(result.guard)))
        else:
            depth_m = mm * .001  # baseline node converted the whole 16UC1 image
            obs, _, _, stats = self.module.process(depth_m, intr, pose[:3, :3], pose[:3, 3], self.cfg, extra)
            marks = self.memory.update(obs)
            clear = self.module.view_clear(extra["points_base"], pose[:3, 3], marks, self.cfg)
        self.timing.append((perf_counter_ns() - t0) / 1e6)
        self.counts.update(frames=1, frames_with_marks=int(bool(len(marks))),
                           persisted_cells=len(marks), frames_with_clear=int(bool(len(clear))))
        if "forward_floor_observed" in stats:
            self.counts["frames_with_observed_forward_floor"] += int(stats["forward_floor_observed"])
            self.counts["frames_with_floor_model"] += int(stats["floor_model"])
            self.evidence = extra, marks, drops, patch, stats["below_plane_samples"]
        return marks

    def summary(self):
        if not self.timing:
            return dict(self.counts, frames=0, ms_p50=None, ms_p95=None)
        report = dict(self.counts, ms_p50=round(float(np.median(self.timing)), 2),
                      ms_p95=round(float(np.percentile(self.timing, 95)), 2))
        if self.module is candidate:
            report["depth_backend"] = self.memory.backend.name
        if self.benchmark:
            report["timeit"] = {name: dict(calls=len(ms), first_ms=round(ms[0], 3),
                                            mean_ms=round(float(np.mean(ms[1:])), 3),
                                            p50_ms=round(float(np.median(ms[1:])), 3),
                                            p95_ms=round(float(np.percentile(ms[1:], 95)), 3))
                                for name, ms in self.stage_times.items() if len(ms) > 1}
        return report


def production_pipeline(cfg, params):
    from rover_autonomy.depth_pipeline import DepthPipeline
    return DepthPipeline(cfg, obstacle_frames=params.get("obstacle_confirm_frames", 3),
                         drop_frames=params.get("drop_confirm_frames", 3),
                         depth_backend=params.get("depth_backend", "auto"),
                         on_backend_fallback=lambda message: print(message, file=sys.stderr))


def production_fingerprint():
    package = ROOT/PKG
    sources = [package/"rover_autonomy"/(name+".py") for name in
               ("depth_filter","depth_pipeline","floor_support","drop_tracker","elevation","retained_objects",
                "terrain","moving_obstacles")]
    sources.extend((package/"config/depth.yaml",package/"config/nav2.yaml",ROOT/"ros2_ws/src/rover_drive/config/rover.yaml",
                    ROOT/"ros2_ws/src/rover_lidar/config/lidar.yaml",ROOT/"ros2_ws/src/rover_lidar/rover_lidar/wheel_returns.py",
                    ROOT/"ros2_ws/src/rover_lidar/rover_lidar/lidar_node.py",
                    ROOT/"ros2_ws/src/rover_lidar/rover_lidar/ld_protocol.py",
                    ROOT/"ros2_ws/src/rover_drive/launch/drive.launch.py"))
    return {path.relative_to(ROOT).as_posix():hashlib.sha256(path.read_bytes()).hexdigest() for path in sources}


def planar_axes(body):
    yaw = np.arctan2(body[1,0], body[0,0])
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c,-s],[s,c]])


def command_guard_config():
    nav = yaml.safe_load((ROOT/PKG/"config/nav2.yaml").read_text(encoding="utf8"))
    monitor = nav["collision_monitor"]["ros__parameters"]
    polygon = np.array(monitor["FootprintApproach"]["points"]).reshape(-1,2)
    return TerrainConfig(), np.abs(polygon).max(axis=0), monitor


def guard_scale(guard_world, capture, receipt, body, cmd, dims, config, drop_world=None):
    """Reproject the recorded cloud at command time, as Escape._send does."""
    if body is None or not 0 <= receipt-capture < 350_000_000:
        return None
    terrain, turning, _ = config
    axes = planar_axes(body)
    nearby = (guard_world - body[:2,3]) @ axes
    scale = 1.0
    if drop_world is not None and len(drop_world):
        lips = (drop_world - body[:2,3]) @ axes
        radius = np.linalg.norm(np.maximum(dims, turning))
        scale = drop_motion_limit(lips, *cmd, radius, terrain, 0.0)
    dims = np.maximum(dims, turning) if cmd[2] else dims
    return min(scale, swept_limit(nearby, *cmd, *dims, terrain, (receipt-capture)/1e9))


def monitor_points(guard_xyz, body, receipt, scans, config):
    """Humble time-shifted cloud and planar LaserScan projected to command-time base."""
    depth_cfg = config["depth"]
    cloud = (guard_xyz-body[:3,3]) @ body[:3,:3]
    cloud = cloud[(cloud[:,2] >= depth_cfg["min_height"]) & (cloud[:,2] <= depth_cfg["max_height"]),:2]
    times, messages = scans
    j = bisect_right(times,receipt)-1
    if j < 0 or receipt/1e9-messages[j][0] > config["source_timeout"]:
        return cloud, np.empty((0,2)), False
    _, r, amin, inc, lo, hi, rotation, xyz = messages[j][:8]
    ok = (r >= lo) & (r <= hi)
    theta = amin + np.flatnonzero(ok)*inc
    laser = np.column_stack((r[ok]*np.cos(theta),r[ok]*np.sin(theta),np.zeros(ok.sum())))
    fixed = laser @ rotation.T + xyz
    return cloud, ((fixed-body[:3,3]) @ body[:3,:3])[:,:2], True


def monitor_scale(points, cmd, config):
    """Independent rectangle prediction of Humble Polygon::getCollisionTime and SLOWDOWN.

    Static count uses >= max_points. Projected count and SLOWDOWN use >.
    The configured empty footprint topic has no APPROACH polygon in stock Humble.
    """
    approach = config["FootprintApproach"]
    def bounds(poly):
        p = np.asarray(poly["points"]).reshape(-1,2)
        half = abs(p).max(axis=0)
        if len(p) != 4 or not np.allclose(abs(p), half):
            raise ValueError("monitor model requires a centred rectangular polygon")
        return half
    def inside(pts, half):
        return np.all((pts >= -half) & (pts < half),axis=1).sum()
    scale = 1.
    for name in config["polygons"]:
        polygon = config[name]
        if (polygon["action_type"] == "slowdown" and polygon.get("enabled", True)
                and inside(points, bounds(polygon)) > polygon["max_points"]):
            scale = min(scale, polygon["slowdown_ratio"])
    if not approach["footprint_topic"]:
        return scale
    half = bounds(approach)
    dt, horizon, threshold = (approach[k] for k in ("simulation_time_step","time_before_collision","max_points"))
    near = points[np.linalg.norm(points,axis=1) <= np.linalg.norm(half)+(horizon+dt)*np.linalg.norm(cmd[:2])]
    if inside(near,half) >= threshold:
        return 0.
    delta = np.asarray(cmd[:2])*dt
    turn = cmd[2]*dt
    c, s = np.cos(turn), np.sin(turn)
    step = np.array([[c,-s],[s,c]])
    orientation = np.eye(2)
    position = np.zeros(2)
    t = 0.
    while t <= horizon:
        position += orientation @ delta
        orientation = orientation @ step
        if inside((near-position) @ orientation,half) > threshold:
            return min(scale,t/horizon)
        t += dt
    return scale


def score_labels(depth_m, camera, pose, color_tf, color_info, label, outputs, cfg):
    index, skew_ms, (kind, *segment) = label
    # The RGB-scoring grid stays at native resolution for *both* methods,
    # independent of the stride being tested by either predictor.
    rays, z = candidate.deproject(depth_m, *camera, 1)
    optical = rays * z[:, None]
    valid = (z >= cfg.min_range) & (np.linalg.norm(optical, axis=1) <= cfg.max_range)
    optical = optical[valid]
    selected = rgb_region(optical, color_tf, color_info, segment)
    body = optical[selected] @ pose[:3, :3].T + pose[:3, 3]
    # Exclude projected ceiling/background and returns below the nominal floor.
    heights = body[:, 2] + cfg.base_height
    xy = body[(heights > 0) & (heights <= cfg.obstacle_max), :2]
    return dict(rgb_index=index, kind=kind, skew_ms=round(skew_ms, 1), body_height_returns=len(xy),
                **{name: matched_voxels(xy, marks, cfg.voxel) for name, marks in outputs.items()})


def read_commands(run):
    """The legacy selector has already applied steering, mission and recovery arbitration."""
    times, commands = [], []
    footprints = Counter()
    for rec in read_ros2_messages(str(next((run / "bag").glob("*.mcap"))), topics=[SELECTED, FOOTPRINT]):
        if rec.channel.topic == FOOTPRINT:
            xy = np.array([(p.x, p.y) for p in rec.ros_msg.polygon.points])
            if len(xy) >= 3:
                # Published in odom. Side lengths do not change with vehicle yaw.
                lengths = np.linalg.norm(xy - np.roll(xy, 1, axis=0), axis=1)
                footprints[tuple(np.round(np.sort(lengths), 4))] += 1
            continue
        twist = rec.ros_msg
        times.append(rec.log_time_ns)  # geometry_msgs/Twist has no header
        commands.append((twist.linear.x, twist.linear.y, twist.angular.z))
    return times, commands, footprints


@dataclass
class FloorObservation:
    capture: int
    arrival: int
    patch: tuple
    obstacles: np.ndarray
    drops: np.ndarray
    obstacle_patch: tuple
    drop_patch: tuple
    below_plane_samples: int
    guard_active: bool = False
    guard_world: np.ndarray | None = None
    guard_xyz: np.ndarray | None = None
    drop_world: np.ndarray | None = None
    protrusions: np.ndarray | None = None
    fitted: bool = False

    @classmethod
    def from_frame(cls, capture, arrival, extra, obstacles, drops, patch, below, origin, cfg, trace):
        empty = np.empty((0, 2))
        ground_object = candidate.decision_patch(extra, obstacles, empty, origin, cfg)
        positive_drop = candidate.decision_patch(extra, empty, drops, origin, cfg)
        sample = cls(capture, arrival, patch, obstacles, drops, ground_object, positive_drop,
                     below, bool(len(extra.get("replayed_guard_xy", ()))))
        if trace:
            fitted = candidate.fit_floor(extra["points_base"], origin, cfg)
            # This diagnostic intentionally compares to the uncorrected chassis
            # tangent. A biased gravity prior can elevate true level floor.
            sample.fitted = fitted is not None
            a, b, c = fitted if fitted is not None else (0, 0, -cfg.base_height)
            xyz = extra["obstacle_points_base"]
            def pack(xy):
                keys = np.floor(xy / cfg.voxel).astype(np.int32)
                return (keys[:, 0].astype(np.int64) << 32) | keys[:, 1].astype(np.uint32)
            xyz = xyz[np.isin(pack(xyz[:, :2]), pack(obstacles))]
            sample.protrusions = np.column_stack((xyz[:, :2], xyz[:, 2] - (a*(xyz[:, 0]-origin[0])
                                                + b*(xyz[:, 1]-origin[1]) + c)))
        return sample

    def hazard_trace(self, cmd, dims):
        """Native heights in retained voxels whose 10 cm support cells intersect this sweep."""
        grid, x0, y0, res = self.obstacle_patch
        retained = np.zeros(grid.shape, bool)
        for iy, ix in zip(*np.nonzero(grid == 100)):
            single = np.full_like(grid, -1)
            single[iy, ix] = 100
            _, reason = motion_policy((single, x0, y0, res), *cmd, *dims)
            retained[iy, ix] = reason == "hazard"
        xyz = self.protrusions
        ix = np.floor((xyz[:, 0]-x0)/res).astype(int)
        iy = np.floor((xyz[:, 1]-y0)/res).astype(int)
        inside = (ix >= 0) & (ix < grid.shape[1]) & (iy >= 0) & (iy < grid.shape[0])
        selected = xyz[inside][retained[iy[inside], ix[inside]]]
        info = {"obstacle_cells": int(retained.sum()), "native_returns": len(selected),
                "chassis_tangent_fit": self.fitted}
        if len(selected):
            info.update(median_xy_m=np.median(selected[:, :2], axis=0).round(3).tolist(),
                        height_mm_p10_p50_p90=np.percentile(selected[:, 2]*1000, [10, 50, 90]).round(1).tolist())
        return info


def percentiles(values):
    if not values:
        return {}
    return {key: round(float(v), 2) for key, v in zip(("p50", "p95", "max"),
                                                      np.percentile(values, [50, 95, 100]))}


def count_decision(frame, cmd, dims, counts, receipt, body, config, scans=None):
    scale, reason = motion_policy(frame.patch, *cmd, *dims, braking=config[0],
                                  observation_age=max(0., (receipt-frame.capture)/1e9))
    speed = float(np.hypot(*cmd[:2]))
    kind = "translating" if speed > 1e-6 else "turn_only" if abs(cmd[2]) > 1e-6 else "zero"
    counts[kind] += 1
    counts["policy_" + reason] += 1
    if kind == "translating":
        counts["unobserved_ground"] += int(reason == "unknown")
        counts["unknown_cap_binding"] += int(reason == "unknown" and scale < 1 - 1e-6)
        counts["crest_crawl_binding"] += int(reason == "crest" and scale < 1-1e-6)
    if reason == "hazard":
        has_current = False
        for label, type_patch in (("obstacle", frame.obstacle_patch), ("positive_drop", frame.drop_patch)):
            _, specific_reason = motion_policy(type_patch, *cmd, *dims)
            has_current |= specific_reason == "hazard"
            counts["directed_" + label] += int(specific_reason == "hazard")
        counts["directed_retained_only"] += int(not has_current)
    brake = guard_scale(frame.guard_world, frame.capture, receipt, body, np.array(cmd)*scale, dims, config,
                        frame.drop_world)
    if brake is None:
        counts["guard_pose_missing"] += 1
        return speed, scale*speed
    if kind == "translating":
        counts["translation_patch_stops"] += int(scale == 0.)
        counts["translation_extra_guard_stops"] += int(scale > 0. and brake == 0.)
        counts["translation_patch_or_guard_stops"] += int(scale*brake == 0.)
        counts["translation_extra_guard_slows"] += int(scale > 0. and 0. < brake < 1-1e-6)
        if scans is not None:
            cloud,laser,fresh = monitor_points(frame.guard_xyz,body,receipt,scans,config[2])
            counts["monitor_fresh_lidar"] += int(fresh)
            selected = np.array(cmd)*scale*brake
            counts["monitor_lidar_on_original_command_stops"] += int(monitor_scale(laser,cmd,config[2]) == 0.)
            for label,pts in (("depth",cloud),("lidar",laser),("both",np.vstack((laser,cloud)))):
                factor = monitor_scale(pts,selected,config[2])
                counts["monitor_"+label+"_extra_stops"] += int(scale*brake > 0. and factor == 0.)
                counts["monitor_"+label+"_extra_slows"] += int(scale*brake > 0. and 0. < factor < 1-1e-6)
    return speed, scale * brake * speed


def score_motion(frames, timeline, vehicle, trace, trajectory, scans):
    times, commands, footprints = timeline
    if not times or not frames:
        return {"available": False, "topic": SELECTED, "reason": "missing selector commands or native depth"}
    result = Counter()
    command_age, frame_age, translation_in, translation_out = [], [], [], []
    dims = vehicle.get("footprint_half")
    if dims is None or "nav_timeout_s" not in vehicle:
        return {"available": False, "topic": SELECTED, "reason": "missing recorded footprint or command timeout"}
    expected = tuple(np.sort(np.repeat(np.asarray(dims) * 2, 2)).round(4))
    if footprints and set(footprints) != {expected}:
        return {"available": False, "topic": SELECTED, "reason":
                "published footprint differs from the vehicle config; register its polygon to the body before scoring"}
    max_command_age_ns = int(vehicle["nav_timeout_s"] * 1e9)
    floor_expiry_ns = 350_000_000  # escape.sensor_timeout_s in this vehicle config
    frame_trace = []
    guard_cfg = command_guard_config()
    for _, frame in frames:
        if frame is None:
            continue
        result["eligible_depth_frames"] += 1
        result["global_obstacle_frames"] += int(bool(len(frame.obstacles)))
        result["global_positive_drop_frames"] += int(bool(len(frame.drops)))
        result["global_either_hazard_frames"] += int(bool(len(frame.obstacles) or len(frame.drops)))
        result["global_guard_frames"] += int(frame.guard_active)
        result["frames_with_below_plane_return"] += int(frame.below_plane_samples > 0)
        frame_age.append((frame.arrival - frame.capture) / 1e6)
        index = bisect_right(times, frame.arrival) - 1
        if index < 0:
            result["no_prior_command"] += 1
            continue
        age = frame.arrival - times[index]
        command_age.append(age / 1e6)
        if age >= max_command_age_ns:
            result["stale_prior_command"] += 1
            continue
        fresh = 0 <= frame.arrival - frame.capture < floor_expiry_ns
        result["fresh_commands"] += 1
        result["fresh_depth_at_pair"] += int(fresh)
        if not fresh:
            continue
        speed, output_speed = count_decision(frame, commands[index], dims, result, frame.arrival,
                                             vehicle_pose(frame.arrival,trajectory),guard_cfg)
        if trace:
            cmd = commands[index]
            _, reason = motion_policy(frame.patch, *cmd, *dims)
            row = dict(capture_ns=frame.capture, command_age_ms=round(age/1e6, 2),
                       cmd=list(cmd), reason=reason, speed_out_mps=round(output_speed, 4))
            if reason == "hazard":
                row.update(frame.hazard_trace(cmd, dims))
            frame_trace.append(row)
        if speed > 1e-6:
            translation_in.append(speed)
            translation_out.append(output_speed)

    # The reciprocal question at command cadence. Only commands *inside the
    # recorded raw clip* can support a comparison. Never back-fill future depth.
    arrivals = [t for t, _ in frames]
    decisions = Counter()
    for i in range(bisect_left(times, arrivals[0]), bisect_right(times, arrivals[-1])):
        t = times[i]
        frame = frames[bisect_right(arrivals, t) - 1][1]
        decisions["commands_in_clip"] += 1
        if frame is None or not 0 <= t - frame.capture < floor_expiry_ns:
            decisions["no_recent_eligible_depth"] += 1
            continue
        decisions["paired"] += 1
        count_decision(frame, commands[i], dims, decisions,t,vehicle_pose(t,trajectory),guard_cfg,scans)
    return dict(available=True, topic=SELECTED, command_max_age_ms=max_command_age_ns/1e6,
                floor_max_age_ms=floor_expiry_ns/1e6, counts=dict(result), command_cadence=dict(decisions),
                all_recorded_commands=len(times), clip_receipt_span_s=round((arrivals[-1]-arrivals[0])/1e9, 3),
                footprint_full_m=[round(2*v, 4) for v in dims],
                matching_footprint_messages=sum(footprints.values()),
                **({"frame_trace": frame_trace} if trace else {}),
                prior_command_age_ms=percentiles(command_age),
                depth_arrival_age_ms=percentiles(frame_age), paired_translation_in_mps=percentiles(translation_in),
                paired_translation_out_mps=percentiles(translation_out))


def score_people_commands(frames, timeline, scans):
    """Measure causal track availability and update time at recorded commands."""
    times, commands, _ = timeline
    scan_times, samples = scans
    if not frames or not times or not scan_times:
        return {"available": False}
    tracker = MovingObstacleTracker()
    start, end = frames[0][0], frames[-1][0]
    # Warm associations before the clip. No future scan is visible to a command.
    j = bisect_left(scan_times, start - 1_500_000_000)
    counts = Counter(commands_with_motion_tracks=0)
    timings = []
    for i in range(bisect_left(times, start), bisect_right(times, end)):
        t, cmd = times[i], commands[i]
        while j < len(scan_times) and scan_times[j] <= t:
            capture, ranges, start_angle, step, rmin, rmax, rotation, origin, _, _ = samples[j]
            j += 1
            if capture - tracker.stamp < tracker.config.scan_period_s - 1e-6:
                continue
            begin = perf_counter_ns()
            tracker.observe(ranges, start_angle, step, rmin, rmax,
                            (*origin[:2], np.arctan2(rotation[1, 0], rotation[0, 0])), capture)
            timings.append((perf_counter_ns() - begin) / 1e6)
        if not any(cmd):
            continue
        kind = "translation" if np.hypot(*cmd[:2]) > 1e-6 else "turn"
        counts[kind + "_commands"] += 1
        counts["commands_with_motion_tracks"] += bool(tracker.predictions(t * 1e-9))
    return dict(available=bool(timings), scan_updates=len(timings), track_update_ms=percentiles(timings), **counts)


def footprint_coverage(run, rows, dims, map_trajectory=None):
    """Did the recorded pose later put the footprint over the implicated location?"""
    traced = [r for r in rows if "median_xy_m" in r]
    if not traced:
        return {}
    start, end = traced[0]["capture_ns"], traced[-1]["capture_ns"]
    if map_trajectory is None:
        bag = next((run / "bag").glob("*.mcap"))
        poses = []
        for rec in read_ros2_messages(str(bag), topics=["/odometry/local"],
                                      start_time=start-1_000_000_000, end_time=end+6_000_000_000):
            msg = rec.ros_msg
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = np.arctan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            poses.append((stamp(msg.header), p.x, p.y, yaw))
        poses.sort(key=lambda p: p[0])
    else:
        poses = [(ts, *pose) for ts, pose in map_trajectory
                 if start - 1_000_000_000 <= ts < end + 6_000_000_000]
    if not poses:
        return {}
    ts = np.array([p[0] for p in poses])
    body = np.array([p[1:] for p in poses])
    coverage = Counter()
    for row in traced:
        t = row["capture_ns"]
        i = int(np.argmin(np.abs(ts-t)))
        if abs(ts[i]-t) > 50_000_000 or ts[-1] < t + 5_000_000_000:
            continue
        x, y = row["median_xy_m"]
        c, s = np.cos(body[i, 2]), np.sin(body[i, 2])
        world = body[i, :2] + (c*x-s*y, s*x+c*y)
        window = (ts > t) & (ts <= t+5_000_000_000)
        delta = world - body[window, :2]
        c, s = np.cos(body[window, 2]), np.sin(body[window, 2])
        x, y = delta.T
        overlaps = (np.abs(c*x+s*y) <= dims[0]) & (np.abs(-s*x+c*y) <= dims[1])
        coverage["frames_with_pose"] += 1
        for seconds in (2, 3, 5):
            coverage[f"covered_within_{seconds}s"] += int(np.any(overlaps & (ts[window]-t <= seconds*1e9)))
    return dict(coverage)


def assert_depth_equivalent(cpu, gpu):
    """Compare native geometry, discrete decisions and retained cloud outputs."""
    assert cpu.stats == gpu.stats
    for name in ("obstacles", "drops", "low_marks", "floor"):
        np.testing.assert_array_equal(getattr(cpu, name), getattr(gpu, name), err_msg=name)
    np.testing.assert_array_equal(cpu.patch[0], gpu.patch[0], err_msg="floor patch")
    assert cpu.patch[1:] == gpu.patch[1:]
    for name in ("guard", "collision"):
        np.testing.assert_allclose(getattr(cpu, name), getattr(gpu, name), atol=2e-6, rtol=0, err_msg=name)
    for name in ("points_base", "obstacle_points_base", "confirmed_obstacle_points_base", "floor_points_base",
                 "drop_candidates_base", "crest_caution_base", "clear", "guard_odom_keys", "collision_odom_keys"):
        tol = 0 if name.endswith("_keys") else 2e-6
        np.testing.assert_allclose(cpu.extra[name], gpu.extra[name], atol=tol, rtol=0, err_msg=name)


def run_clip(bag, run, filters, mount, color_tf, unstable, stride, timeline, trace, trajectory, scans, chassis,
             twists=(), *, map_trajectory=None, benchmark=False, compare_cupy=False):
    samples = read_ros2_messages(str(bag), topics=[DINFO, CINFO])
    infos = {}
    for rec in samples:
        msg = rec.ros_msg
        if rec.channel.topic in infos and (list(msg.k), list(msg.d)) != (
                list(infos[rec.channel.topic].k), list(infos[rec.channel.topic].d)):
            raise ValueError("camera calibration changed inside clip")
        infos[rec.channel.topic] = msg
    intr = intrinsics(infos[DINFO])
    vehicle = yaml.safe_load((run / "config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
    radius = vehicle["wheel_radius"]
    stacks = {k: ReplayFilter(m, params, radius, benchmark=benchmark and k == "candidate")
              for k, (m, params) in zip(("baseline", "candidate"), filters)}
    primary = stacks["candidate"]
    cfg = stacks["candidate"].cfg
    if stride is not None:
        cfg.decimation = stride
    if "footprint_half" in vehicle:
        cfg.corridor_half_width = vehicle["footprint_half"][1]
    comparison = None
    if compare_cupy:
        backend = "numpy" if primary.memory.backend.name == "cupy" else "cupy"
        comparison = ReplayFilter(candidate, dict(filters[1][1], depth_backend=backend), radius)
        comparison.cfg.decimation = cfg.decimation
        comparison.cfg.corridor_half_width = cfg.corridor_half_width
        if comparison.memory.backend.name != backend:
            raise RuntimeError("--compare-cupy requires a usable CUDA backend")
    score_escape = None
    if benchmark and "footprint_half" in vehicle:
        _, swept, monitor = command_guard_config()
        dims = np.asarray(vehicle["footprint_half"])
        monitor_half = np.maximum(swept, dims)
        drop_radius = np.linalg.norm(monitor_half)
        headings = (0., np.pi/2, np.pi, -np.pi/2)
        score_escape = primary.timed(choose_heading, "escape_scoring")
    pairs = paired_annotations(bag) if bag.parent.name == "151956_escape" else {}
    counts, observations, frames, all_frames = Counter(), [], [], []
    tilts = []
    previous = None
    eligibility = None
    last_view = None
    for rec in read_ros2_messages(str(bag), topics=[DEPTH]):
        msg = rec.ros_msg
        ts = stamp(msg.header)
        apply_twists(primary.memory.memory, twists, previous, rec.log_time_ns)
        applied, masked, direct = apply_scans(primary.memory.memory, scans, previous, rec.log_time_ns)
        if comparison is not None:
            apply_twists(comparison.memory.memory, twists, previous, rec.log_time_ns)
            apply_scans(comparison.memory.memory, scans, previous, rec.log_time_ns)
        counts["registered_lidar_scans"] += applied
        counts["wheel_echoes_masked"] += masked
        counts["recorded_upright_scans"] += direct
        previous = rec.log_time_ns
        counts["depth_messages"] += 1
        last_bad = int(np.searchsorted(unstable, ts, side="right")) - 1
        common = last_bad < 0 or ts-unstable[last_bad] >= 1e9
        counts["historical_flip_window_frames"] += int(not common)
        body = vehicle_pose(ts, trajectory)
        face = vehicle_pose(ts, chassis)
        fresh = -50_000_000 <= rec.log_time_ns-ts < 350_000_000
        if body is None or face is None or not fresh:
            counts["missing_odom_base_pose"] += int(body is None)
            counts["missing_base_chassis_pose"] += int(face is None)
            counts["stale_native_exposures"] += int(not fresh)
            if timeline[0]:
                frames.append((rec.log_time_ns, None))
                all_frames.append((rec.log_time_ns, None))
            continue
        pose = face @ mount
        tilts.append(np.rad2deg([np.arctan2(body[2,1], body[2,2]), np.arcsin(np.clip(-body[2,0], -1, 1))]))
        if (msg.encoding != "16UC1" or msg.header.frame_id != infos[DINFO].header.frame_id
                or (msg.width, msg.height) != (infos[DINFO].width, infos[DINFO].height)):
            raise ValueError("unexpected source image/calibration")
        dtype = np.dtype(">u2" if msg.is_bigendian else "<u2")
        mm = np.ndarray((msg.height, msg.width), dtype, buffer=msg.data, strides=(msg.step, 2))
        outputs = {k: stack.frame(mm, intr, pose, ts, body)
                   for k, stack in stacks.items() if common or k=="candidate"}
        if comparison is not None:
            comparison.frame(mm, intr, pose, ts, body)
            if {primary.memory.backend.name, comparison.memory.backend.name} != {"numpy", "cupy"}:
                raise RuntimeError("CUDA fell back during --compare-cupy")
            try:
                assert_depth_equivalent(primary.result, comparison.result)
                np.testing.assert_array_equal(sorted(primary.memory.memory.cells), sorted(comparison.memory.memory.cells))
                np.testing.assert_array_equal(sorted(primary.memory.memory.drops), sorted(comparison.memory.memory.drops))
            except AssertionError as exc:
                raise AssertionError(f"CUDA differs in {bag.parent.name} at capture {ts}") from exc
        if score_escape is not None:
            _, laser, fresh_scan = monitor_points(np.empty((0, 3)), body, rec.log_time_ns, scans, monitor)
            if fresh_scan:
                points = np.concatenate((laser, primary.result.guard))
                lips = (primary.evidence[0]["replayed_drop_world"] - body[:2, 3]) @ planar_axes(body)
                score_escape(points, *monitor_half, .04, headings=headings,
                             physical_half=dims, drop_points=lips, drop_radius=drop_radius)
        if timeline[0]:
            frame = FloorObservation.from_frame(ts, rec.log_time_ns, *stacks["candidate"].evidence,
                                               pose[:3, 3], cfg, trace or map_trajectory is not None)
            frame.guard_world = (stacks["candidate"].evidence[0]["replayed_guard_xy"] @
                                 planar_axes(body).T + body[:2,3])
            frame.drop_world = stacks["candidate"].evidence[0]["replayed_drop_world"]
            local = stacks["candidate"].evidence[0]["replayed_collision_xy"]
            frame.guard_xyz = np.column_stack((local,np.full(len(local),cfg.mark_height))) @ body[:3,:3].T + body[:3,3]
            all_frames.append((rec.log_time_ns, frame))
            frames.append((rec.log_time_ns, frame if common else None))
        # Relative to the fixed recorded mount, count optically observable rays
        # expected to hit near floor and returns actually within 2 cm of it.
        rays, counts_mm = candidate.deproject(mm, *intr, 4)  # fixed measurement grid across trials
        if last_view is None or not np.array_equal(last_view,pose):
            last_view = pose
            directions = rays @ pose[:3, :3].T
            height = radius + pose[2, 3]
            t = height / np.maximum(1e-6, -directions[:, 2])
            expected = directions * t[:, None]
            eligibility = ((t >= cfg.min_range) & (expected[:, 0] <= 1.2)
                           & (np.abs(expected[:, 1] + pose[1, 3]) <= cfg.corridor_half_width))
        observed_z = counts_mm[eligibility] * .001
        valid = (observed_z >= cfg.min_range) & (observed_z <= cfg.max_range)
        counts["expected_floor_rays"] += int(eligibility.sum())
        counts["nominal_floor_agreements"] += int(np.count_nonzero(
            valid & (np.abs(height + observed_z * directions[eligibility, 2]) <= .02)))
        if ts in pairs:
            stage = stacks["candidate"].evidence[0]
            outputs["candidate_before_temporal"] = stage["obstacle_points_base"][:, :2]
            outputs["candidate_guard"] = stage["replayed_guard_xy"]
            observations.append(score_labels(mm.astype(np.float32)*.001, intr, pose, color_tf, infos[CINFO], pairs[ts],
                                             outputs, stacks["candidate"].cfg))
    motion = score_motion(frames, timeline, vehicle, trace or map_trajectory is not None, trajectory, scans)
    if (trace or map_trajectory is not None) and motion["available"]:
        rows = motion["frame_trace"] if trace else motion.pop("frame_trace")
        key = "actual_odometry_coverage" if map_trajectory is None else "actual_map_coverage"
        motion[key] = footprint_coverage(run, rows, vehicle["footprint_half"], map_trajectory)
    posture = dict(roll_pitch_deg_min=np.min(tilts, axis=0).round(2).tolist(),
                   roll_pitch_deg_max=np.max(tilts, axis=0).round(2).tolist()) if tilts else {}
    all_motion = score_motion(all_frames,timeline,vehicle,False,trajectory,scans)
    return dict(clip=bag.parent.name, cupy_compared_frames=primary.counts["frames"] if comparison else 0,
                lens_height_m=round(float(radius + mount[2, 3]), 4), **posture,
                **counts, **{k: stack.summary() for k, stack in stacks.items()}, rgb_samples=observations,
                motion_replay=motion,all_capture_motion=all_motion,
                people_command_replay=score_people_commands(all_frames, timeline, scans))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--run", help="limit replay to one archived boot directory name")
    parser.add_argument("--candidate-stride", type=int, choices=range(1, 9),
                        help="override only the candidate's analysis stride for CPU/coverage trials")
    parser.add_argument("--frame-trace", action="store_true",
                        help="include matched command, sweep cells and native height quantiles per frame")
    parser.add_argument("--pose", choices=("odom", "map"), default="odom",
                        help="pose frame for footprint coverage (map uses recorded TF; decisions use odom)")
    parser.add_argument("--depth-backend", choices=("auto", "numpy", "cupy"),
                        help="override the candidate depth backend for replay")
    parser.add_argument("--compare-cupy", action="store_true",
                        help="assert NumPy and CUDA decisions agree on each replayed capture")
    parser.add_argument("--benchmark", action="store_true",
                        help="timeit each candidate capture, its array stages, retained update and escape scoring")
    args = parser.parse_args()
    filters = load_filters()
    if args.depth_backend:
        filters[1][1]["depth_backend"] = args.depth_backend
    report = {"baseline": BASELINE, "candidate_stride": args.candidate_stride, "pose": args.pose,
              "working_source_sha256":production_fingerprint(),"clips": [], "excluded": []}
    for run in sorted(args.runs.glob("*_boot")):
        if args.run and run.name != args.run:
            continue
        clips = sorted((run / "clips").glob("*/*.mcap"))
        clips += sorted((args.runs / "depth_samples").glob(f"{run.name}*/*.mcap"))
        if not clips:
            continue
        pose, color_tf, unstable = calibration(run)
        timeline = read_commands(run)
        twists = []
        trajectory = odometry(run, twists=twists)
        map_trajectory = map_poses(run) if args.pose == "map" else None
        chassis = chassis_poses(run)
        scans = lidar_evidence(run, trajectory)
        for bag in clips:
            if pose is None:
                report["excluded"].append(dict(clip=bag.parent.name, reason="no recorded chassis -> camera TF"))
                continue
            if next(read_ros2_messages(str(bag), topics=[DEPTH]), None) is None:
                continue
            report["clips"].append(run_clip(bag, run, filters, pose, color_tf, unstable,
                                            args.candidate_stride, timeline, args.frame_trace, trajectory, scans, chassis,
                                            twists, map_trajectory=map_trajectory, benchmark=args.benchmark,
                                            compare_cupy=args.compare_cupy))
    if not report["clips"]:
        parser.error("no raw-depth clips with recorded mounting TF under the supplied directory")
    text = json.dumps(report, indent=2)
    if args.output:
        args.output.write_text(text + "\n", encoding="utf8")
    print(text)


if __name__ == "__main__":
    main()
