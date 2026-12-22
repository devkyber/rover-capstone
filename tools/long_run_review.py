"""Read-only EXPLORE diagnostics. Run with mcap-ros2-support and numpy.

A topic gap is not a zero command. Plans and commands are recorded outputs,
not predictions of a changed trajectory. Only frontier selection is replayed.
"""
import argparse
from collections import Counter
from dataclasses import astuple
import importlib.util
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def review(path, reference):
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
    candidate = module(ROOT / "ros2_ws/src/rover_autonomy/rover_autonomy/frontier.py", "candidate")
    baseline = module(reference, "baseline") if reference else None
    counts = Counter()
    reasons = Counter()
    status = {}
    start = None
    prev = None
    longest = Counter()
    timings = []
    span = 0.
    first_translation = None
    max_range = 0.
    topics = ["/map", "/plan", "/cmd_vel/nav", "/rover/mission_status"]
    with path.open("rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        for _, channel, message, data in reader.iter_decoded_messages(topics=topics):
            t = message.log_time / 1e9
            if channel.topic == "/rover/mission_status":
                status = json.loads(data.data)
                if status.get("state") != "EXPLORE":
                    prev = None
                    continue
                if start is None:
                    start = t
                counts["status"] += 1
                reasons[status.get("pilot_reason") or "unreported"] += 1
                pose, home = status.get("pose"), status.get("home")
                if pose and home:
                    max_range = max(max_range, math.dist(pose[:2], home[:2]))
                continue
            if status.get("state") != "EXPLORE":
                continue
            if channel.topic == "/map":
                i = data.info
                pose = status.get("pose")
                if not pose or not baseline:
                    continue
                grid = np.array(data.data, np.int8).reshape(i.height, i.width)
                origin = i.origin.position
                # Historical 151147 experiment settings. The archived status
                # lacks the temporary just-reached list, so compare equal inputs.
                args = (grid, i.resolution, (origin.x, origin.y), pose[:2],
                        .45, .3, status.get("blacklist", []))
                elapsed, proposals = {}, {}
                order = (baseline, candidate) if len(timings) % 2 else (candidate, baseline)
                for mod in order:
                    ts = time.perf_counter_ns()
                    proposals[mod] = mod.find_frontiers(*args)
                    elapsed[mod] = (time.perf_counter_ns() - ts) * 1e-6
                timings.append((elapsed[baseline], elapsed[candidate]))
                before, after = proposals[baseline], proposals[candidate]
                radius = math.ceil(args[5] / i.resolution)
                if not np.array_equal(baseline.frontier_mask(grid, clearance_cells=radius),
                                      candidate.frontier_mask(grid, clearance_cells=radius)):
                    counts["changed_mask"] += 1
                counts["maps_compared"] += 1
                counts["maps_with_candidates"] += int(bool(before))
                if ([astuple(q) for q in before] != [astuple(q) for q in after] or
                        (before and astuple(baseline.choose(before)) != astuple(candidate.choose(after)))):
                    counts["changed_shortlist"] += 1
                if not before and candidate.find_frontiers(*args, alternate_min_distance=.5,
                                                            failed_centres=args[-1]):
                    counts["potential_extra_openings"] += 1
            elif channel.topic == "/plan":
                counts["path" if len(data.poses) > 1 else "short_path"] += 1
            elif channel.topic == "/cmd_vel/nav":
                if math.hypot(data.linear.x, data.linear.y) > .001:
                    kind = "translate"
                    if first_translation is None:
                        first_translation = t - start
                else:
                    kind = "rotate" if abs(data.angular.z) > .001 else "zero"
                counts[kind] += 1
                if prev and t - prev[0] > .5:
                    counts["gaps_over_half_second"] += 1
                span = span + t - prev[0] if prev and prev[1] == kind and t - prev[0] <= .5 else 0.
                longest[kind] = max(longest[kind], round(span, 3))
                prev = (t, kind)
    benchmark = {}
    if timings:
        for index, name in enumerate(("reference", "candidate")):
            median, p95 = np.percentile(np.asarray(timings)[:, index], [50, 95])
            benchmark[name] = {"median_ms": float(median), "p95_ms": float(p95)}
    return dict(counts=dict(counts), reasons=dict(reasons), longest_command_s=dict(longest),
                frontier_timing=benchmark,
                first_translation_s=first_translation, max_estimated_range_m=max_range)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mcap", type=Path)
    parser.add_argument("--reference", type=Path, help="trusted 2998556 frontier.py")
    args = parser.parse_args()
    result = review(args.mcap, args.reference)
    print(json.dumps(result, indent=2))
    counters = result["counts"]
    if not counters.get("status") or (args.reference and
            (not counters.get("maps_with_candidates") or counters.get("changed_shortlist")
             or counters.get("changed_mask"))):
        raise SystemExit(1)
