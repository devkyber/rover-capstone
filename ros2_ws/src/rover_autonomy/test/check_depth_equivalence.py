# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "mcap-ros2-support", "PyYAML", "lz4", "zstandard"]
# ///
"""Compare the shipped native core with the Python pipeline, optionally on raw MCAP."""
import argparse
from bisect import bisect_right
from dataclasses import asdict, fields
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import perf_counter

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))

import numpy as np
from rover_autonomy.depth_filter import DepthConfig
from rover_autonomy.depth_pipeline import DepthPipeline
from rover_autonomy.native_depth import native_depth


def matrix(rotation, translation):
    return np.column_stack((rotation, translation))


def pose_fields(pose):
    return [*pose[:, :3].ravel(), *pose[:, 3]]


def cloud(values, dims=2, dtype=float):
    return np.asarray(values, dtype=dtype).reshape(-1, dims)


class Comparison:
    def __init__(self, executable, folder, cfg, frames, footprint, backend):
        self.cpp, self.folder, self.backend = executable, folder, backend
        self.pipeline = DepthPipeline(cfg, obstacle_frames=frames, footprint_half=footprint)
        self.events = [f"{frames} {footprint[0]} {footprint[1]}"]
        self.events += [f"{name} {int(value) if isinstance(value, bool) else value}"
                        for name, value in asdict(cfg).items()]
        self.expected = []
        self.python_ms = []

    def scan(self, stamp, ranges, angle, step, minimum, maximum, rotation, translation):
        self.pipeline.memory.clear_scan(stamp, ranges, angle, step, minimum, maximum, rotation, translation)
        self.events.append(" ".join(map(str, ["scan", stamp, angle, step, minimum, maximum, len(ranges),
                                              *pose_fields(matrix(rotation, translation)), *ranges])))

    def yaw(self, stamp, rate):
        self.pipeline.memory.twist_yaw.add(stamp, rate)
        self.events.append(f"yaw {stamp} {'nan' if rate is None else rate}")

    def reset(self):
        self.pipeline.reset_confirmation()
        self.events.append("reset")

    def frame(self, stamp, data, width, height, step, encoding, big_endian, scale, intr, camera, body, laser):
        path = self.folder / f"{len(self.expected):04}.raw"
        path.write_bytes(bytes(data))
        self.events.append(" ".join(map(str, [
            "frame", stamp, width, height, step, int(encoding == "32FC1"), int(big_endian),
            scale, *intr, int(laser is not None), json.dumps(str(path)),
            *pose_fields(camera), *pose_fields(body), *(pose_fields(laser) if laser is not None else []),
        ])))
        raw, scale = native_depth(data, width, height, step, encoding, big_endian, scale)
        start = perf_counter()
        r = self.pipeline.update(stamp, raw, scale, intr, camera[:, :3], camera[:, 3],
                                 body[:, :3], body[:, 3],
                                 laser_pose=None if laser is None else (laser[:, :3], laser[:, 3]))
        self.python_ms.append((perf_counter() - start) * 1000.)
        e, memory = r.extra, self.pipeline.memory
        keys = e["guard_odom_keys"]
        grid, x, y, _ = r.patch
        self.expected.append({
            "stamp": stamp, "patch": [grid.shape[1], grid.shape[0], x, y, *grid.ravel()],
            "counts": [len(e["points_base"]), len(e["raw_elevated_points_base"]), len(e["ambiguous_crossings"])],
            "plane": cloud(e["reference_plane"], 3),
            "fit": cloud([] if e["floor_plane"] is None else e["floor_plane"], 3),
            "obstacles": r.obstacles, "drops": r.drops, "low_marks": r.low_marks, "floor": r.floor,
            "clear": e["clear"], "obstacle_points": e["obstacle_points_base"],
            "floor_points": e["floor_points_base"], "lips": e["drop_candidates_base"],
            "crests": e["crest_caution_base"], "guard": r.guard, "guard_keys": keys,
            "collision": r.collision, "collision_keys": e["collision_odom_keys"],
            "objects": memory.snapshot(), "drop_lips": memory.drop_snapshot(),
            "caution": self.pipeline.elevation.caution(self.pipeline.cfg),
            "candidates": cloud(list(memory.reobserve_candidates(keys, stamp)), dtype=int),
        })

    def finish(self):
        inputs = self.folder / "events.txt"
        inputs.write_text("\n".join(self.events), encoding="ascii")
        outputs = subprocess.check_output([str(self.cpp), str(inputs), self.backend], text=True)
        samples = []
        current = {}
        for line in outputs.splitlines():
            name, *data = line.split()
            if name == "end":
                samples.append(current)
                current = {}
            else:
                current[name] = data
        assert len(samples) == len(self.expected) > 0
        timings = []
        problems = {}
        for result, expected in zip(samples, self.expected):
            stamp, backend, elapsed = result["frame"]
            assert backend == self.backend, f"requested {self.backend}, measured {backend}"
            assert float(stamp) == expected["stamp"]
            timings.append(float(elapsed))
            # Native retention is checked by depth_vacancy: the Python reference
            # intentionally retains the 461aead policy for baseline comparisons.
            memory_outputs = {"guard", "guard_keys", "collision", "collision_keys",
                              "objects", "drop_lips", "candidates"}
            for name in expected.keys() - {"stamp"} - memory_outputs:
                try:
                    self.compare(name, result, expected)
                except AssertionError as error:
                    previous = problems.get(name)
                    problems[name] = (1, f"{stamp}: {error}") if previous is None else (1+previous[0], previous[1])
        if problems:
            raise AssertionError("\n".join(f"{name} differs on {count} frames, first {details}"
                                           for name, (count, details) in sorted(problems.items())))
        def quantiles(values):
            return np.round(np.percentile(values, [50, 95]), 3).tolist()

        print(f"{len(samples)} {backend} frames, pipeline p50/p95 ms "
              f"native {quantiles(timings)}, Python {quantiles(self.python_ms)}", flush=True)
        return samples

    @staticmethod
    def compare(name, result, expected):
        discrete = ("counts", "guard_keys", "collision_keys", "candidates")
        values = np.asarray(expected[name])
        actual = np.asarray(result[name], dtype=int if name in discrete else float).reshape(-1)
        assert actual.size == values.size, f"{actual.size} scalars vs {values.size}"
        actual = actual.reshape(values.shape)
        if name in ("obstacle_points", "floor_points", "plane", "fit", "clear", "patch", "counts"):
            np.testing.assert_allclose(actual, values, atol=2e-6, rtol=0)
            return
        if name in ("guard", "collision"):
            keys = cloud(result[name + "_keys"], dtype=int)
            expected_keys = cloud(expected[name + "_keys"], dtype=int)
            actual = actual[np.lexsort(keys.T)]
            values = values[np.lexsort(expected_keys.T)]
        else:
            # Nominally constant pixel rows can differ by a float32 ULP.
            actual = actual[np.lexsort(actual.round(5).T)]
            values = values[np.lexsort(values.round(5).T)]
        np.testing.assert_allclose(actual, values, atol=2e-6, rtol=0)


def synthetic_objects(executable, backend, *, z16_inverted=False):
    # Native optical rays through a level floor and a low material face. An
    # empty exposure interrupts confirmation. Use a padded big-endian view.
    width, height, focal = 320, 240, 200.
    cx, cy = (width-1)/2, (height-1)/2
    v, u = np.mgrid[:height, :width]
    cfg = DepthConfig(decimation=2)
    optical = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0.]])
    origin = np.array([.213, .002, .004])
    body = matrix(np.eye(3), [.003, .017, .1])
    camera = matrix(optical, origin)
    laser = matrix(np.eye(3), [0., 0., .09])
    down = (v-cy)/focal
    depth = np.zeros_like(down)
    np.divide(cfg.base_height+origin[2], down, out=depth, where=down>0)
    depth[(depth<cfg.min_range) | (depth>cfg.max_range)] = 0.
    face_z = .653
    face = depth.copy()
    above = cfg.base_height+origin[2]-face_z*down
    height_m = .05 if z16_inverted else .085
    face[(abs(face_z*(cx-u)/focal-.013)<.041) & (above>=0.) & (above<height_m)] = face_z
    if z16_inverted:
        # Lose some stride-aligned returns as in unfiltered native Z16.
        face[1::4, 1::4] = 0.
        camera[:, :2] *= -1
    empty = np.zeros_like(face)
    with TemporaryDirectory() as folder:
        batch = Comparison(executable, Path(folder), cfg, 3, (.26,.27), backend)
        for i, image in enumerate([face]*4+[empty]+[depth]*3+[face]*3):
            if i == 8:
                batch.reset()
            if z16_inverted:
                pixels = np.rint(1000 * image[::-1, ::-1]).astype("<u2")
                encoding, big_endian, scale = "16UC1", False, .001
            else:
                pixels = np.pad(image, ((0,0),(0,1))).astype(">f4")
                encoding, big_endian, scale = "32FC1", True, 1.
            batch.frame(1.+i/15., pixels.tobytes(), width, height, pixels.strides[0], encoding,
                        big_endian, scale, (focal, focal, cx, cy), camera, body, laser)
        samples = batch.finish()
        assert samples[3]["obstacles"] and samples[3]["guard"]
        assert samples[3]["collision"] and samples[3]["low_marks"] and samples[3]["objects"]
        assert not samples[4]["obstacles"] and samples[4]["guard"]
        assert not samples[4]["collision"] and samples[4]["objects"]
        assert not samples[7]["objects"]
        assert not samples[9]["obstacles"] and samples[10]["obstacles"]


def synthetic_lips(executable, backend):
    width, height, focal = 640, 480, 400.
    cx, cy = (width-1)/2, (height-1)/2
    v, _ = np.mgrid[:height, :width]
    cfg = DepthConfig(decimation=2)
    origin = np.array([.213, .002, .005])
    down = (v-cy)/focal
    floor = np.divide(.105, down, out=np.full_like(down, np.inf), where=down>0)
    floor = np.where((floor >= cfg.min_range) & (floor <= cfg.max_range), floor, 0.)
    wall = 1.3
    depression = wall*down-.105
    lip = np.where((floor > 0.) & (floor <= .55), floor,
                   np.where((floor > .55) & (depression >= .013) & (depression <= .18), wall, 0.))
    # Rotate the image and full camera transform together. The body and the
    # hazard products stay upright when the optical head is upside down.
    optical = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0.]])
    body = matrix(np.eye(3), [.003, .017, .1])
    camera = matrix(optical, origin)
    with TemporaryDirectory() as folder:
        batch = Comparison(executable, Path(folder), cfg, 3, (.26,.27), backend)
        for i, image in enumerate([lip]*4 + [floor]*4):
            stripe = image[::-1, ::-1].astype("<f4")
            batch.frame(1.+i/15., stripe.tobytes(), width, height, width*4, "32FC1",
                        False, 1., (focal, focal, cx, cy), camera, body, None)
        samples = batch.finish()
        assert samples[0]["lips"] and not samples[0]["drops"]
        assert samples[2]["drops"] and samples[2]["drop_lips"]
        assert not samples[4]["drops"] and samples[4]["drop_lips"]
        assert not samples[-1]["drop_lips"]


def recorded(executable, backend, run, command_gate):
    import yaml
    sys.path.insert(0, str(PACKAGE.parents[2] / "tools"))
    import replay_d455 as replay

    params = yaml.safe_load((PACKAGE/"config/depth.yaml").read_text(encoding="utf8"))[
        "depth_obstacles"]["ros__parameters"]
    vehicle = yaml.safe_load((run/"config/rover.yaml").read_text(encoding="utf8"))["drive"]["ros__parameters"]
    footprint = vehicle["footprint_half"]
    params.update(base_height=vehicle["wheel_radius"], corridor_half_width=footprint[1])
    cfg = DepthConfig(**{f.name: params[f.name] for f in fields(DepthConfig) if f.name in params})
    twists = []
    trajectory = replay.odometry(run, twists=twists)
    chassis = replay.chassis_poses(run)
    mount, _, _ = replay.calibration(run)
    assert mount is not None, f"no recorded camera mount for {run.name}"
    laser = None
    for rec in replay.read_ros2_messages(str(next((run/"bag").glob("*.mcap"))), topics=["/tf_static"]):
        for tf in rec.ros_msg.transforms:
            if (tf.header.frame_id, tf.child_frame_id) == ("chassis_link", "laser"):
                laser = replay.transform(tf.transform)
    scan_times, scans = replay.lidar_evidence(run, trajectory)
    commands = replay.read_commands(run) if command_gate else None
    clips = sorted((run/"clips").glob("*/*.mcap"))
    assert clips, f"no clips in {run}"
    total = paired = translating = 0
    for bag in clips:
        infos = list(replay.read_ros2_messages(str(bag), topics=[replay.DINFO]))
        if not infos:
            continue
        first = infos[0].ros_msg
        intr = replay.intrinsics(first)
        assert all(replay.intrinsics(rec.ros_msg) == intr for rec in infos)
        previous = None
        captures = []
        print(f"{run.name}/{bag.parent.name}", flush=True)
        with TemporaryDirectory() as folder:
            batch = Comparison(executable, Path(folder), cfg, params["obstacle_confirm_frames"], footprint, backend)
            for rec in replay.read_ros2_messages(str(bag), topics=[replay.DEPTH]):
                msg, arrival = rec.ros_msg, rec.log_time_ns
                start = arrival-350_000_000 if previous is None else previous
                lo = bisect_right(twists, start, key=lambda sample: sample[0])
                hi = bisect_right(twists, arrival, key=lambda sample: sample[0])
                for _, ts, rate in twists[lo:hi]:
                    batch.yaw(ts, rate)
                if previous is not None:
                    for scan in scans[bisect_right(scan_times,previous):bisect_right(scan_times,arrival)]:
                        batch.scan(*scan[:8])
                previous = arrival
                ts = replay.stamp(msg.header)
                face, body = replay.vehicle_pose(ts, chassis), replay.vehicle_pose(ts, trajectory)
                if face is None or body is None or not -50_000_000 <= arrival-ts < 350_000_000:
                    captures.append((arrival, ts, None))
                    continue
                assert (msg.width, msg.height, msg.header.frame_id) == (first.width, first.height, first.header.frame_id)
                batch.frame(ts/1e9, msg.data, msg.width, msg.height, msg.step, msg.encoding, msg.is_bigendian,
                            params["depth_scale"] if msg.encoding == "16UC1" else 1., intr,
                            (face@mount)[:3], body[:3], None if laser is None else (face@laser)[:3])
                captures.append((arrival, ts, body))
            if not batch.expected:
                print(f"Skipped {len(captures)} captures without fresh, matched odometry and chassis TF",
                      flush=True)
                continue
            output = iter(batch.finish())
        frames = []
        for arrival, ts, body in captures:
            if body is None:
                frames.append((arrival, None))
                continue
            r = next(output)
            total += 1
            if command_gate:
                w, h, x, y = map(float, r["patch"][:4])
                patch = (np.asarray(r["patch"][4:], dtype=np.int8).reshape(int(h),int(w)), x, y, .10)
                guard, collision = cloud(r["guard"]), cloud(r["collision"])
                observation = replay.FloorObservation(
                    ts, arrival, patch, cloud(r["obstacles"]), cloud(r["drops"]), patch, patch,
                    int(r["counts"][2]), bool(len(guard)),
                    guard@replay.planar_axes(body).T+body[:2,3],
                    np.column_stack((collision,np.full(len(collision),cfg.mark_height)))@body[:3,:3].T+body[:3,3],
                    cloud(r["drop_lips"]))
                frames.append((arrival, observation))
        if command_gate:
            report = replay.score_motion(frames, commands, vehicle, False, trajectory, (scan_times, scans))
            assert report["available"], report
            cadence = report["command_cadence"]
            checks = ("translation_patch_or_guard_stops", "translation_extra_guard_slows",
                      "monitor_depth_extra_stops", "monitor_depth_extra_slows")
            assert all(cadence[k] == 0 for k in checks), cadence
            paired += cadence["paired"]
            translating += cadence["translating"]
    assert total > 0
    if command_gate:
        assert translating > 0
        print(f"{paired} paired commands, {translating} translating, 0/0 added stops/slows")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cpp", required=True, type=Path)
    parser.add_argument("--backend", choices=("cpu", "cuda"), default="cpu")
    parser.add_argument("--run", action="append", type=Path, default=[])
    parser.add_argument("--command-gate", action="store_true")
    args = parser.parse_args()
    executable = args.cpp.resolve()
    synthetic_objects(executable, args.backend)
    synthetic_objects(executable, args.backend, z16_inverted=True)
    synthetic_lips(executable, args.backend)
    for run in args.run:
        recorded(executable, args.backend, run, args.command_gate)


if __name__ == "__main__":
    main()
