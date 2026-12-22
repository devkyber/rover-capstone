"""Paired native/Light ESS replay on capture stamps, with an additive-hazard control counterfactual."""
import argparse
from bisect import bisect_right
from collections import Counter
import json
from pathlib import Path
import re
import sys

import numpy as np
import yaml

SRC = Path(__file__).resolve().parents[1] / "ros2_ws" / "src"
sys.path.insert(0, str(SRC / "rover_autonomy"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from rover_autonomy.depth_filter import mark_patch
from rover_autonomy.floor_support import motion_policy
from rover_autonomy.native_depth import native_depth
from d455_depth_agreement import agreement, camera_info, paired_depth, record_static

NATIVE = "/camera/camera/depth/image_rect_raw"
ESS = "/depth/ess/image_rect"
NATIVE_INFO = "/camera/camera/depth/camera_info"
ESS_INFO = "/depth/ess/camera_info"
MARKS = "/depth/ess/obstacles"
PATCH = "/depth/floor_support"
COMMAND = "/cmd_vel/autonomy_selected"
FOOTPRINT = "/local_costmap/published_footprint"


def records(path, topics):
    from mcap_ros2.reader import read_ros2_messages
    def split_number(file):
        split = re.fullmatch(r"(.*?)_(\d+)", file.stem)
        return (split[1], int(split[2])) if split else (file.stem, -1)
    files = [path] if path.is_file() else sorted(path.glob("*.mcap"), key=split_number)
    if not files:
        raise ValueError(f"No MCAP files in {path}")
    for file in files:
        yield from read_ros2_messages(str(file), topics=topics)


def stamp_ns(msg):
    return int(msg.header.stamp.sec)*10**9 + int(msg.header.stamp.nanosec)


def ordered_images(path, topic, requested):
    """Buffer four captures to tolerate DDS receipt reordering, without retaining the run's images."""
    held, last = {}, -1
    for record in records(path, [topic]):
        msg = record.ros_msg
        capture = stamp_ns(msg)
        if capture not in requested or capture <= last:
            continue
        held[capture] = msg
        if len(held) > 4:
            last = min(held)
            yield last, held.pop(last)
    for capture in sorted(held):
        yield capture, held[capture]


def coverage(msg):
    depth, _ = native_depth(bytes(msg.data), msg.width, msg.height, msg.step, msg.encoding, msg.is_bigendian, 0.001)
    return int(np.count_nonzero(np.isfinite(depth) & (depth > 0))), depth.size


def mark_xy(msg):
    ff = {f.name: f for f in msg.fields}
    if any(k not in ff or ff[k].datatype != 7 or ff[k].count != 1 for k in ("x", "y")):
        raise ValueError("Expected a PointCloud2 with float32 x and y")
    shape, strides = (msg.height, msg.width), (msg.row_step, msg.point_step)
    raw = bytes(msg.data)
    if not msg.height * msg.width:
        return np.empty((0, 2))
    return np.column_stack([np.ndarray(shape, dtype=">f4" if msg.is_bigendian else "<f4", buffer=raw,
                                       offset=ff[k].offset, strides=strides).ravel() for k in ("x", "y")])


def compare(native_frames, estimates, marks, patches, commands, footprints, dimensions):
    paired = sorted(native_frames.keys() & estimates.keys())
    counts, decisions = Counter(), Counter()
    command_times = [item[0] for item in commands]
    footprint_times = [item[0] for item in footprints]
    for stamp in paired:
        receipt, (n_valid, n_total) = native_frames[stamp]
        e_valid, e_total = estimates[stamp]
        counts.update(native_valid=n_valid, native_pixels=n_total, ess_valid=e_valid, ess_pixels=e_total)
        if stamp not in marks or stamp not in patches:
            continue
        frame, patch = patches[stamp]
        mark_frame, xy = marks[stamp]
        if mark_frame != frame:
            continue
        counts["geometry_pairs"] += 1
        promoted = mark_patch(patch, xy)
        counts["additional_hazard_cells"] += int(np.sum((patch[0] < 100) & (promoted[0] == 100)))
        i = bisect_right(command_times, receipt) - 1
        if i < 0 or receipt - command_times[i] > 350_000_000:
            continue
        twist = commands[i][1]
        j = bisect_right(footprint_times, receipt) - 1
        size = footprints[j][1] if j >= 0 else dimensions
        a, before = motion_policy(patch, *twist, *size)
        b, after = motion_policy(promoted, *twist, *size)
        decisions[f"{before}_to_{after}"] += 1
        counts["additional_stops"] += int(b == 0 and a > 0)
    return {"native_captures": len(native_frames), "ess_captures": len(estimates), "exact_capture_pairs": len(paired),
            "native_valid_fraction_full_fov": counts["native_valid"]/counts["native_pixels"] if paired else None,
            "ess_valid_fraction_cropped_fov": counts["ess_valid"]/counts["ess_pixels"] if paired else None,
            "exact_geometry_pairs": counts["geometry_pairs"], "additional_hazard_cell_frames": counts["additional_hazard_cells"],
            "paired_commands": sum(decisions.values()), "additional_hypothetical_stops": counts["additional_stops"],
            "command_transitions": dict(decisions)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("native_bag", type=Path, help="Original MCAP bag or directory")
    parser.add_argument("--ess-bag", type=Path, help="Replay output with original sensor stamps; defaults to native_bag")
    args = parser.parse_args()
    native, estimates, marks, patches, commands, footprints = {}, {}, {}, {}, [], []
    native_infos, ess_infos, fixed = {}, {}, {}
    ess_bag = args.ess_bag or args.native_bag
    for rec in records(args.native_bag, [NATIVE, NATIVE_INFO, "/tf_static", PATCH, COMMAND, FOOTPRINT]):
        topic, msg = rec.channel.topic, rec.ros_msg
        if topic == NATIVE:
            native[stamp_ns(msg)] = rec.log_time_ns, coverage(msg)
        elif topic == NATIVE_INFO:
            native_infos[stamp_ns(msg)] = camera_info(msg)
        elif topic == "/tf_static":
            record_static(fixed, msg)
        elif topic == PATCH:
            i = msg.info
            grid = np.asarray(msg.data, dtype=np.int8).reshape(i.height, i.width)
            patches[stamp_ns(msg)] = (msg.header.frame_id, (grid, i.origin.position.x, i.origin.position.y, i.resolution))
        elif topic == COMMAND:
            commands.append((rec.log_time_ns, (msg.linear.x, msg.linear.y, msg.angular.z)))
        elif msg.polygon.points:
            footprints.append((rec.log_time_ns, tuple(max(abs(getattr(p, k)) for p in msg.polygon.points)
                                                       for k in ("x", "y"))))
    result_topics = [ESS, ESS_INFO, MARKS]
    if ess_bag != args.native_bag:
        result_topics.append("/tf_static")
    for rec in records(ess_bag, result_topics):
        msg = rec.ros_msg
        if rec.channel.topic == ESS:
            estimates[stamp_ns(msg)] = coverage(msg)
        elif rec.channel.topic == ESS_INFO:
            ess_infos[stamp_ns(msg)] = camera_info(msg)
        elif rec.channel.topic == "/tf_static":
            record_static(fixed, msg)
        else:
            marks[stamp_ns(msg)] = msg.header.frame_id, mark_xy(msg)
    with (SRC / "rover_drive/config/rover.yaml").open() as stream:
        dimensions = yaml.safe_load(stream)["drive"]["ros__parameters"]["footprint_half"]
    result = compare(native, estimates, marks, patches, sorted(commands), sorted(footprints), dimensions)
    with (SRC / "rover_autonomy/config/depth.yaml").open() as stream:
        depth = yaml.safe_load(stream)["depth_obstacles"]["ros__parameters"]
    paired_stamps = native.keys() & estimates.keys()
    calibrated = {stamp for stamp in paired_stamps if native_infos.get(stamp) and ess_infos.get(stamp)}
    pairs = paired_depth(ordered_images(args.native_bag, NATIVE, calibrated),
                         ordered_images(ess_bag, ESS, calibrated)) if calibrated else ()
    common = agreement(pairs, native_infos, ess_infos, fixed, depth["min_range"], depth["max_range"], depth["depth_scale"])
    missing = len(paired_stamps)-len(calibrated)
    if missing:
        common["skipped_pairs"]["missing_or_invalid_capture_calibration"] = missing
    dropped = len(paired_stamps) - common["calibrated_capture_pairs"] - sum(common["skipped_pairs"].values())
    if dropped:
        common["skipped_pairs"]["capture_outside_reordering_window"] = dropped
    if not paired_stamps:
        common["unavailable_reason"] = "no_equal_capture_stamps"
    elif not common["paired_error_samples"]:
        common["unavailable_reason"] = ("see_skipped_pairs" if not common["calibrated_capture_pairs"]
                                        else "no_joint_valid_depth_in_common_view")
    result["common_view_d4_agreement"] = common
    print(json.dumps(result, indent=2))
    return 0 if result["exact_capture_pairs"] else 2


if __name__ == "__main__":
    sys.exit(main())
