"""Score EXPLORE + requested HOME on an already running isolated SimBus.

Do not launch this against a vehicle. Use a dedicated, non-default ROS
domain, localhost only, record:=false and station:=false. The runner never
releases a stop or sends direct wheel or velocity commands.
"""
import argparse
import json
import math
import os
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path as NavPath
from std_msgs.msg import String

from rover_sim.scenario import ARRIVE_DEG, ARRIVE_M, Runner


class DistanceRunner(Runner):
    def __init__(self, args):
        super().__init__(args)
        self.timing = []
        if args.trace:
            self.create_subscription(String, "/rover/estimation_status", self._estimator, 10)

    def _estimator(self, msg):
        if not self.evidence.recording:
            return
        status = json.loads(msg.data)
        counts = status.get("counts", {})
        self.timing.append(dict(t=time.monotonic() - self.t0, imu=counts.get("imu"),
                                gaps=counts.get("gaps"), bias=status.get("gyro_bias"),
                                imu_hz=status.get("imu", {}).get("rate_hz"),
                                rpy=status.get("rpy_deg"), truth=self.truth))

    def _on_truth(self, msg):
        previous = self.evidence.truth_stamp
        deadline = self.evidence.truth_until
        super()._on_truth(msg)
        if self.evidence.recording and time.monotonic() > deadline:
            dt = (self.evidence.truth_stamp - previous) / 1e9
            self.note(f"truth interrupted, source timestamp delta {dt:.3f} s")


def run(r, args):
    if not r.wait_ready():
        raise RuntimeError("missing simulated truth, drive readiness or map")
    if (r.count_publishers("/sim/ground_truth") != 1 or r.count_publishers("/rover/drive_status") != 1
            or sorted(q.node_name for q in r.get_subscriptions_info_by_topic("/rover/mission/command"))
            != ["escape", "mission"]):
        raise RuntimeError("unexpected simulation graph")
    plans, arcs = [], []
    r.create_subscription(NavPath, "/plan", lambda p: plans.append(len(p.poses)), 10)
    r.create_subscription(Twist, "/cmd_vel/nav", lambda v: arcs.append(
        abs(v.linear.x) > .001 and abs(v.angular.z) > .001), 10)
    r.samples = []
    r.t0 = time.monotonic()
    r.evidence.begin()
    r.command(action="explore")
    if not r.spin_for(6, lambda: r.state() == "EXPLORE"):
        raise RuntimeError("EXPLORE never became active")
    ended = r.spin_for(args.outbound, lambda: math.hypot(*r.truth[:2]) >= args.distance or r.state() != "EXPLORE")
    outbound_s = time.monotonic() - r.t0
    reached = ended and math.hypot(*r.truth[:2]) >= args.distance
    outbound_range = math.hypot(*r.truth[:2])
    r.note(f"end of outbound leg at {outbound_range:.2f} m from start")
    requested = r.state() == "EXPLORE"
    if requested:
        r.command(action="home")
    returning = r.spin_for(6, lambda: r.state() == "RETURN")
    finished = returning and r.spin_for(args.inbound, lambda: r.state() in ("DONE", "FAILED"))
    # Observe the settled pose and cumulative contacts, without extending the deadline.
    r.spin_for(1)
    poses = [(t, p[:2]) for t, p, *_ in r.samples]
    error = math.hypot(*r.truth[:2])
    _, yaw_error = r.arrival(0., 0., 0.)
    result = dict(state=r.state(), detail=r.mission.get("detail"), range_reached=reached,
                  return_seen=returning, home_requested=requested, outbound_s=outbound_s, finished_in_time=finished,
                  outbound_range=outbound_range, home_error=error, home_yaw_error_deg=yaw_error,
                  contacts=r.sim.get("contacts"),
                  arc_commands=sum(arcs),
                  first_10cm=next((t for t, p in poses if math.hypot(*p) > .1), None),
                  max_range=max((math.hypot(*p) for _, p in poses), default=0.),
                  truth_distance=sum(math.dist(a[1], b[1]) for a, b in zip(poses, poses[1:])),
                  plans=len(plans), empty=plans.count(0), truth_gaps=sorted(r.evidence.gaps),
                  truth_fresh=r.evidence.ready(time.monotonic()))
    # Compute the more expensive map and pose metrics only after scoring freshness.
    result["simulation"] = r.metrics()
    result["home_position_verified"] = (
        finished and r.state() == "DONE" and result["detail"] == "home reached"
        and error <= args.tolerance and result["truth_fresh"] and not result["truth_gaps"]
        and not r.evidence.saw_contact and result["contacts"] == 0 and any(n > 1 for n in plans))
    result["home_verified"] = bool(result["home_position_verified"] and yaw_error is not None
                                   and yaw_error <= ARRIVE_DEG)
    result["trial_passed"] = bool(reached and result["home_verified"])
    print(json.dumps(result), flush=True)
    if args.trace:
        args.trace.write_text(json.dumps(dict(world=args.world, result=result,
                                             samples=r.samples, estimator=r.timing)), encoding="utf8")
    return result["trial_passed"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", default="lab")
    parser.add_argument("--trace", type=Path, help="save [seconds, truth, odom, map pose] samples")
    parser.add_argument("--distance", type=float, default=1.6)
    parser.add_argument("--outbound", type=float, default=58.)
    parser.add_argument("--inbound", type=float, default=86.)
    parser.add_argument("--tolerance", type=float, default=ARRIVE_M)
    args = parser.parse_args()
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or int(os.environ.get("ROS_DOMAIN_ID", "0")) <= 0:
        parser.error("use a dedicated non-default simulation domain with ROS_LOCALHOST_ONLY=1")
    if not all(math.isfinite(n) and n > 0 for n in (args.distance, args.outbound, args.inbound, args.tolerance)):
        parser.error("trial limits must be positive and finite")
    rclpy.init()
    runner = DistanceRunner(args)
    try:
        passed = run(runner, args)
    finally:
        runner.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(0 if passed else 1)
