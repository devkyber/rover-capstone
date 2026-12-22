"""Profile ROS-free production kernels on repeatable representative workloads."""
import argparse
from array import array
import cProfile
import json
import math
from pathlib import Path
import pstats
from statistics import median
import sys
from threading import Lock
from time import monotonic, perf_counter
from types import SimpleNamespace

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1] / "ros2_ws" / "src"
for package in ("autonomy", "core", "drive", "estimation", "lidar"):
    sys.path.insert(0, str(ROOT / f"rover_{package}"))

from rover_autonomy.escape import choose_heading
from rover_autonomy.explore_budget import ReturnRoutes
from rover_autonomy.frontier_costmap import FrontierCostmap
from rover_autonomy.frontier_tour import observed_footprints
from rover_autonomy.localization_health import LocalizationHealth
from rover_autonomy.moving_obstacles import MovingObstacleTracker
from rover_core.swerve import Twist2D, Wheel, WheelMeasurement
from rover_drive.controller import SwerveDrive, WheelConfig
from rover_estimation.eskf import GRAVITY
from rover_estimation.estimator import Estimator, EstimatorConfig
from rover_estimation.lidar_odometry import Scan
from rover_lidar.scan_geometry import upright


def vehicle():
    return yaml.safe_load((ROOT / "rover_drive/config/rover.yaml").read_text(encoding="utf-8"))[
        "drive"]["ros__parameters"]


def room_scan(x, angles):
    """Shift along one wall in a rectangular room with a crossing foreground."""
    ranges = np.minimum((2.4 - np.sign(np.cos(angles)) * x) / np.abs(np.cos(angles)),
                        1.9 / np.maximum(np.abs(np.sin(angles)), 1e-9))
    ranges[220:232] = 1.2
    return ranges.astype(np.float32)


def estimation(seconds, angles, scans, cfg):
    wheels = [Wheel(name, item["x"], item["y"], item.get("offset", 0.))
              for name, item in cfg["wheels"].items()]
    radius = cfg["wheel_radius"]
    est = Estimator(EstimatorConfig(), wheels, radius)
    for i in range(seconds * 200):
        t = 1. + i / 200
        speed = 0. if i < 300 else .1
        est.add_imu(t, (0.001, 0., 0.), (0., 0., GRAVITY))
        if i % 4 == 0:
            est.add_wheels(t, [WheelMeasurement(w.name, 0., 0., speed / radius) for w in wheels])
            if est.aligned:
                est.base_position()
                est.base_twist()
        if i % 10 == 0:
            est.status()
        if i % 20 == 0 and est.aligned:
            est.add_lidar_scan(Scan(t, scans[i // 20], angles[0], math.tau / len(angles),
                                        .1, 8., (0., 0.), 0.))


def selector(seconds, angles, scans):
    tracker = MovingObstacleTracker()
    for i in range(seconds * 10):
        stamp = 1. + i / 10
        tracker.observe(scans[i], angles[0], math.tau / len(angles), .1, 8., (i*.01, 0., 0.), stamp)
        tracker.predictions(stamp)
        if i % 20 == 0:  # one representative recovery evaluation per two seconds
            points = scans[i][:, None] * np.column_stack((np.cos(angles), np.sin(angles)))
            choose_heading(points, .26, .27, .05)


def mission(seconds):
    grid = np.full((142, 327), -1, np.int8)
    grid[12:130, 18:310] = 0
    grid[12:95, 162:165] = 100
    costs = grid.copy()
    costs[75:85, 120:125] = 100
    position = SimpleNamespace(x=0., y=0.)
    orientation = SimpleNamespace(x=0., y=0., z=0., w=1.)
    info = SimpleNamespace(resolution=.05, width=327, height=142,
                           origin=SimpleNamespace(position=position, orientation=orientation))
    live = FrontierCostmap()
    for i in range(seconds * 2):
        if i % 4 == 0:  # SLAM republishing the same map at 0.5 Hz
            slam = SimpleNamespace(info=info, header=SimpleNamespace(frame_id="map"), data=grid.copy())
            routes = ReturnRoutes(grid, .05, (0., 0.), .24)
            observed_footprints(grid, .05, .38)
        now_ns = (1 + i) * 500_000_000
        if i % 2 == 0:
            sec, nanosec = divmod(now_ns, 1_000_000_000)
            header = SimpleNamespace(frame_id="map", stamp=SimpleNamespace(sec=sec, nanosec=nanosec))
            live.receive(SimpleNamespace(info=info, header=header, data=costs.ravel()), "map", now_ns)
        pose = (3. + i * .012, 4., 0.)
        home = (2., 2.)
        targets = [(5., 4.), (5., 5.), (7., 5.4)]
        routes.distances(pose[:2], targets, "rover", rover=pose, home=home)
        current = live.update(slam, grid, .05, (0., 0.), .24, .38, now_ns)
        current.eligible(pose, targets, home, 50.)


def scan_upright(seconds, angles, scans):
    for i in range(seconds * 10):
        upright(scans[i], scans[i], angles[0], angles[-1],
                math.tau / len(angles), .1, i >= seconds * 5)


def drive(seconds, cfg):
    wheels = [WheelConfig(name=name, **item) for name, item in cfg["wheels"].items()]
    controller = SwerveDrive(wheels, cfg["wheel_radius"], cfg["max_drive_raw"],
                            steer_asymmetric_limits=cfg.get("steer_asymmetric_limits", False))
    steer = controller.zero.copy()
    for i in range(seconds * 50):
        controller.command(Twist2D(.1, .02, .03), i / 50)
        steer, _ = controller.step(steer, inverted=False)


def localization(seconds):
    health = LocalizationHealth()
    for i in range(seconds * 20):
        t = 1. + i / 20
        ns = round(t * 1e9)
        health.tf(t, ns, (1., -.05, .02))
        if i % 2 == 0:
            health.scan(t, ns)
        if i % 4 == 0:
            json.dumps(health.update(t), allow_nan=False)


def idle_station(seconds, cfg):
    from rover_drive.station_autonomy import AutonomyRelay
    from rover_drive.station_link import NAMES, StationLink

    station = StationLink.__new__(StationLink)
    relay = AutonomyRelay.__new__(AutonomyRelay)
    station.autonomy = relay
    station.t0 = monotonic()
    station._status = {"ready": True, "wheel_radius": cfg["wheel_radius"]}
    station._cmd = dict(forward=0., turn=0., side=0., estop=False)
    station._stations, station._events = set(), []
    station._lock = Lock()
    station._inverted = False
    station._wheel_hz = 50.
    station._wheels = SimpleNamespace(wheels=[
        SimpleNamespace(name=name, wheel_rate=1., drive_current=.1, steer=.01) for name in NAMES])
    station._est_stamp = station.t0
    station._est = {"imu": {"ok": True}, "imu_fresh": True, "pose_valid": True, "aligned": True}
    station._nis_hist = {"wheel": [(station.t0, 1.)] * 60}
    station._battery_at = station._video_at = station._recorder_at = -math.inf
    relay.mission = {"state": "EXPLORE", "goal": [1.3, 2.4, 0.]}
    relay.mission_at, relay.sim, relay.sim_at = station.t0, None, -math.inf
    relay._detail_at, relay.map_msg = 0., "map"
    relay._map_pose = lambda: [1.2, 1.3, .2]
    for _ in range(seconds * 50):
        station._publish_telemetry()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=8, help="simulated seconds per workload")
    parser.add_argument("--repeats", type=int, default=5, help="repeats for median active wall time")
    parser.add_argument("--profile", action="store_true", help="also display the cumulative cProfile hotspots")
    parser.add_argument("--station", action="store_true",
                        help="also profile idle Station telemetry callbacks (requires ROS message imports)")
    args = parser.parse_args()
    if min(args.seconds, args.repeats) < 1:
        parser.error("seconds and repeats must be positive")
    angles = np.linspace(-math.pi + .001, math.pi + .001, 720, endpoint=False)
    scans = [room_scan(max(0, i-15)*.01, angles) for i in range(args.seconds * 10)]
    ros_ranges = [array("f", scan) for scan in scans]
    cfg = vehicle()
    jobs = {
        "estimator_node": lambda: estimation(args.seconds, angles, scans, cfg),
        "backup_selector": lambda: selector(args.seconds, angles, scans),
        "mission_node": lambda: mission(args.seconds),
        "scan_upright": lambda: scan_upright(args.seconds, angles, ros_ranges),
        "drive_node": lambda: drive(args.seconds, cfg),
        "localization_health": lambda: localization(args.seconds),
    }
    if args.station:
        jobs["station_link"] = lambda: idle_station(args.seconds, cfg)
    print("Kernel                       ms elapsed   % of nominal window")
    for name, run in jobs.items():
        run()
        timings = []
        for _ in range(args.repeats):
            start = perf_counter()
            run()
            timings.append(perf_counter() - start)
        elapsed = median(timings)
        print(f"{name:24} {elapsed*1000:9.2f} {100*elapsed/args.seconds:15.3f}", flush=True)
        if args.profile:
            profile = cProfile.Profile()
            profile.runcall(run)
            pstats.Stats(profile).strip_dirs().sort_stats("cumulative").print_stats(10)


if __name__ == "__main__":
    main()
