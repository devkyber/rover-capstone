"""Replay recorded exploration watchdog decisions against matched /plan and local odometry."""
import argparse
import json
import math
from pathlib import Path
import sys

from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/rover_autonomy"))
from rover_autonomy.explore_budget import PlannedLeg
from rover_autonomy.frontier_progress import FrontierProgress


def replay(bag):
    plan = pose = odom = target = watch = None
    seq = 0
    windows, predicted_drops = [], []
    count = 0
    selected = ["/rover/mission_status", "/plan", "/rover/decision", "/odometry/local"]
    with bag.open("rb") as file:
        reader = make_reader(file, decoder_factories=[DecoderFactory()])
        origin = reader.get_summary().statistics.message_start_time
        for _, channel, raw, m in reader.iter_decoded_messages(topics=selected):
            t = (raw.log_time - origin) * 1e-9
            if channel.topic in ("/plan", "/odometry/local"):
                s = (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec - origin) * 1e-9
                if channel.topic == "/odometry/local":
                    odom = (s, (m.pose.pose.position.x, m.pose.pose.position.y))
                else:
                    plan = None
                    if (watch is not None and s >= watch.started and m.header.frame_id == "map"
                            and -.05 <= t - s <= PlannedLeg.FRESH_S):
                        plan = PlannedLeg.from_points([(p.pose.position.x, p.pose.position.y) for p in m.poses], s)
                continue
            if channel.topic == "/rover/decision":
                if m.reason == "no progress to frontier" and watch is not None:
                    recorded_goal = (m.goal.pose.position.x, m.goal.pose.position.y)
                    if math.dist(recorded_goal, target) > .02:
                        raise ValueError("goal identity differs between decision and status")
                    windows.append({"goal": target, "goal_start_s": round(watch.started, 2),
                        "actual_timeout_s": round(t, 2), "baseline_elapsed_s": round(t-baseline.since, 2),
                        "candidate_elapsed_s": round(t-watch.since, 2),
                        "candidate_would_drop": first_expiry is not None or t-watch.since > 25.,
                        "valid_path_samples": count, "direct_first_last_m": [round(direct_start, 3), round(d, 3)],
                        "path_first_last_best_m": [round(lengths[0], 3), round(lengths[-1], 3), round(min(lengths), 3)]
                        if lengths else None})
                continue
            status = json.loads(m.data)
            goal = tuple(status["goal"]) if status.get("goal") and status.get("state") == "EXPLORE" else None
            pose = status.get("pose")
            if goal != target:
                target = goal
                watch = plan = None
                if target is not None:
                    seq += 1
                    watch = FrontierProgress(seq, t)
                    baseline = FrontierProgress(seq, t)
                    count, lengths, direct_start, first_expiry = 0, [], None, None
            if watch is None or pose is None:
                continue
            distance = plan.distance(pose, target, t) if plan is not None else math.inf
            if math.isfinite(distance) and plan.stamp > watch.plan_stamp:
                lengths.append(distance)
                count += 1
            local = odom[1] if odom is not None and -.05 <= t-odom[0] <= .5 else None
            d = math.dist(pose[:2], target)
            if direct_start is None:
                direct_start = d
            baseline.update(seq, t, pose, target, None, None, .3)
            elapsed = watch.update(seq, t, pose, target, plan, local, .3)
            if elapsed > 25. and first_expiry is None:
                first_expiry = t
                predicted_drops.append({"goal": target, "t_s": round(t, 2)})
    return {"method": "historical EXPLORE poses up to each recorded timeout; later motion is counterfactual",
            "goal_windows": seq, "predicted_timeouts_at_sampled_ticks": predicted_drops, "recorded_timeouts": windows}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    args.out.write_text(json.dumps(replay(args.bag), indent=2), encoding="utf8")
