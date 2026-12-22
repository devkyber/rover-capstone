"""Seeded depth-camera trials against the production geometry and braking rules."""
import argparse
import collections
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
for package in ("rover_autonomy", "rover_sim"):
    sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / package))

from rover_autonomy.depth_filter import DepthConfig, deproject
from rover_autonomy.depth_pipeline import DepthPipeline
from rover_autonomy.floor_support import motion_policy
from rover_autonomy.terrain import TerrainConfig, swept_limit
from rover_sim.depth_noise import StereoNoise
from rover_sim.world import World


# Ground truth refers to a physical hazard on the future straight track.
# A hazard can be beyond braking distance at this sample pose.
CASES = {"flat": False, "open_door": False, "shoe": True, "legs": True, "ramp": False,
         "down_ramp": False, "shoe_on_ramp": True, "steep": True, "stairs_up": True,
         "stairs_down": True, "offset_drop": True, "no_floor": False, "camera_loss": False}


def scene(case, rng):
    start = float(rng.uniform(.82, 1.13))
    spec = {"walls": [[3.6, -2, 3.6, 2]], "low": [], "ramps": []}
    if case == "open_door":
        spec["walls"] += [[start, -1.5, start, -.36], [start, .36, start, 1.5]]
    if case == "shoe":
        spec["low"].append([start + .12, float(rng.uniform(-.15, .15)), .24, .108,
                            float(rng.uniform(-13, 13)), float(rng.uniform(.052, .083))])
    if case == "legs":
        spec["people"] = [{"path": [[start, float(rng.uniform(-.04, .04))]], "leg_spacing": .245,
                           "leg_radius": .047}]
    if case in ("ramp", "down_ramp", "steep", "shoe_on_ramp"):
        start = float(rng.uniform(.61, .77))
        grade = rng.uniform(5.8, 8.5) if case != "steep" else rng.uniform(13, 19)
        run = 1.45
        sign = -1 if case == "down_ramp" else 1
        spec["ramps"].append([start + run/2, 0, run, 1.35, 0, 0, sign * run * math.tan(math.radians(grade))])
        if case == "shoe_on_ramp":
            spec["low"].append([start + .42, .10, .23, .105, 5,
                                .075 + .55 * math.tan(math.radians(grade))])
    if case == "stairs_up":
        spec["low"].extend([[start + i*.27 + .134, 0, .268, 1.7, 0, .115 * (i+1)] for i in range(4)])
    if case == "stairs_down":
        start = float(rng.uniform(.92, 1.24))
        spec["drops"] = [[start + 1.45, 0, 2.9, 1.8, 0, .36]]
    if case == "offset_drop":
        start = float(rng.uniform(.83, 1.16))
        side = rng.choice((-1, 1))
        spec["drops"] = [[start + 1.10, side * rng.uniform(.60, .68), 2.2, .86, 0, .62]]
    return World(spec)


def camera(width, height, fx, yaw, pitch):
    # Saved D455 mounting is inverted. Optical +x points chassis left and
    # optical +y points up. +z is forward.
    optical_to_base = np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]])
    c, s = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]) @ np.array(
        [[cp, 0., sp], [0., 1., 0.], [-sp, 0., cp]]) @ optical_to_base
    spec = (fx, fx, (width-1)/2, (height-1)/2)
    optical, _ = deproject(np.zeros((height, width), dtype=np.float32), *spec, 1)
    rays = optical @ rotation.T
    norm = np.linalg.norm(rays, axis=1)
    return spec, rotation, rays / norm[:, None], norm


def observe(case, seed, world, depth, mount, mount_pitch, noise, exposure):
    rng = np.random.default_rng(seed + 81371)
    width, height, focal = 160, 120, 96.0
    spec, rot, rays, norm = camera(width, height, focal, rng.uniform(-.055, .055),
                                  mount_pitch + rng.uniform(-.019, .019))
    origin = np.asarray(mount, dtype=float)
    world_origin = origin + (0, 0, depth.base_height)
    ranges = world.cast3d(world_origin, rays, depth.max_range)
    valid = np.isfinite(ranges)
    xyh = world_origin + rays * np.where(valid, ranges, 0)[:, None]
    # Fixed physical pose/camera per trial. Each exposure has independent stereo noise.
    z = noise.sample(world_origin[2], rays, ranges, norm, depth.min_range, depth.max_range,
                     np.random.default_rng(np.random.SeedSequence([seed, 741, exposure])))
    if case == "no_floor":
        z[np.abs(xyh[:, 2]) <= .012] = 0
    elif case == "camera_loss":
        z.fill(0)
    return z.reshape(height, width), spec, rot, origin


def run_case(case, seed, depth, mount, footprint, mount_pitch, noise):
    world = scene(case, np.random.default_rng(seed))
    pipeline = DepthPipeline(depth)
    timings = []
    for exposure in range(max(pipeline.surfaces.history.maxlen+1, depth.drop_confirm_frames)):
        image, intr, rotation, origin = observe(case, seed, world, depth, mount, mount_pitch, noise, exposure)
        start = time.perf_counter()
        frame = pipeline.update(1+exposure*.1, image, 1., intr, rotation, origin, np.eye(3),
                                np.array([0., 0., depth.base_height]))
        timings.append(1000*(time.perf_counter()-start))
    vx = .20
    braking = TerrainConfig()
    scale, state = motion_policy(frame.patch, vx, 0., 0., *footprint)
    scale *= swept_limit(frame.guard, vx*scale, 0., 0., *footprint, braking, 0.)
    x, y = frame.guard.T
    on_track = (x >= footprint[0]) & (x < braking.terrain_range) & (abs(y) <= footprint[1])
    return {"name": case, "seed": seed, "expected_hazard": CASES[case], "track_hazard": bool(on_track.any()),
            "obstacle_cells": len(frame.obstacles), "drop_lip_cells": len(frame.drops), "motion_evidence": state,
            "command_in_mps": vx, "command_out_mps": round(vx*scale, 4),
            "native_valid_fraction": frame.stats["valid_fraction"], "pipeline_ms": timings}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=32)
    parser.add_argument("--seed-start", type=int, default=0)
    parser.add_argument("--height-mm", type=float)
    parser.add_argument("--pitch-down-deg", type=float, default=0.0)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    data = ROOT / "ros2_ws" / "src"
    depth_params = yaml.safe_load((data / "rover_autonomy/config/depth.yaml").read_text())[
        "depth_obstacles"]["ros__parameters"]
    vehicle = yaml.safe_load((data / "rover_drive/config/rover.yaml").read_text())["drive"]["ros__parameters"]
    depth = DepthConfig(**{k: v for k, v in depth_params.items() if k in vars(DepthConfig())})
    depth.decimation = 1
    depth.base_height = vehicle["wheel_radius"]
    sim = yaml.safe_load((data / "rover_sim/config/sim.yaml").read_text())["sim_world"]["ros__parameters"]
    noise = StereoNoise(sim["depth_fill_dropout"], sim["depth_subpixel"]/(sim["depth_focal_full_px"]*sim["depth_baseline"]),
                        sim["depth_grazing_dropout"], sim["depth_grazing_mirror"], sim["depth_grazing_deg"],
                        sim["depth_mirror_depth"])
    depth.corridor_half_width = vehicle["footprint_half"][1]
    mount = depth_params["mount_xyz"].copy()
    if args.height_mm is not None:
        mount[2] = args.height_mm / 1000.0 - depth.base_height
    records = [run_case(case, seed, depth, mount, vehicle["footprint_half"],
                        math.radians(args.pitch_down_deg), noise)
               for case in CASES for seed in range(args.seed_start, args.seed_start + args.seeds)]
    summary = {}
    for case, expected in CASES.items():
        selected = [row for row in records if row["name"] == case]
        summary[case] = {"expected_hazard": expected, "marked_trials": sum(row["track_hazard"] for row in selected),
                         "matched": sum(row["track_hazard"] == expected for row in selected),
                         "motion": dict(collections.Counter(row["motion_evidence"] for row in selected))}
    times = [ms for row in records for ms in row["pipeline_ms"]]
    result = {"cases": summary, "trials": len(records), "frames": len(times), "seed_start": args.seed_start,
              "p95_pipeline_ms": float(np.percentile(times, 95)),
              "mount_mm": [1000*v for v in mount], "pitch_down_deg": args.pitch_down_deg,
              "records": records}
    args.out.write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k != "records"}, indent=2))


if __name__ == "__main__":
    main()
