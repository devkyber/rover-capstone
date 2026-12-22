"""Feed native geometry and tracking the same inputs as the selector's Python reference."""
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

src = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(src / "rover_autonomy"), str(src / "rover_core")]
from rover_core.swerve import Twist2D, Wheel, limit_twist
from rover_autonomy.backup import backup_grid_clear, measured_reverse
from rover_autonomy.escape import (choose_heading, drop_free_distance, free_distance, lethal_points,
                                   mapped_free_distance, nearest_free)
from rover_autonomy.floor_support import motion_policy
from rover_autonomy.moving_obstacles import MovingObstacleTracker
from rover_autonomy.reobservation import CameraView, memory_blockers, plan_view, projected_blockers
from rover_autonomy.terrain import TerrainConfig, drop_motion_limit, swept_limit, wheel_swept_limit


def xy(points):
    return np.asarray(points, dtype=float).reshape(-1, 2)


def encoded(points):
    return (len(points), *map(float, points.flat))


class Fixture:
    def __init__(self):
        self.lines = []
        self.expected = []
        self.people = MovingObstacleTracker()
        self.cfg = TerrainConfig()

    def add(self, *args):
        self.lines.append(" ".join(map(str, args)))

    def slide(self, cloud, drop=(), mapped=(), h=math.pi):
        cloud, drop, mapped = map(xy, (cloud, drop, mapped))
        half, physical, margin, map_margin, limit = (.24, .28), (.21, .26), .04, .08, .35
        self.add("slide", h, *half, *physical, margin, map_margin, limit,
                 *encoded(cloud), *encoded(drop), *encoded(mapped))
        best = choose_heading(cloud, *half, margin, physical_half=physical, drop_points=drop,
                              drop_radius=math.hypot(*half), map_points=mapped, map_margin=map_margin)
        self.expected.append([
            free_distance(cloud, h, *half, margin, limit, physical_half=physical),
            free_distance(cloud, h, *half, margin, limit),
            drop_free_distance(drop, h, math.hypot(*half), limit),
            mapped_free_distance(mapped, h, *half, map_margin, limit),
            *(best if best is not None else ["none"]),
        ])

    def backup(self, cloud, drops=(), mapped=(), *, surround=True, fresh=True):
        cloud, drops, mapped = map(xy, (cloud, drops, mapped))
        half, margin, map_margin, distance = (.24, .28), .04, .08, .25
        self.add("backup", int(surround), int(fresh), *half, margin, distance, map_margin,
                 *encoded(cloud), *encoded(drops), *encoded(mapped))
        self.expected.append([int(measured_reverse(cloud, surround, fresh, *half, margin, distance,
                                                   drop_points=drops, map_points=mapped, map_margin=map_margin))])

    def floor(self, grid, v, strict=False, half=(.21, .26), age=.13, origin=(.14, -.6, .1)):
        x, y, res = origin
        h, w = grid.shape
        self.add("floor", *v, *half, age, int(strict), w, h, x, y, res, *grid.flat)
        scale, state = motion_policy((grid, x, y, res) if grid.size else None,
                                    *v, *half, require_floor=strict, observation_age=age)
        self.expected.append([scale, ("unknown", "clear", "crest", "hazard", "stationary", "invalid").index(state)])

    def backup_grid(self, grid, heading, distance, clear):
        pose, half, margin, res, origin = (0., 0., 0.), (.21, .26), .04, .05, (-2., -2.)
        result = backup_grid_clear(grid, res, origin, pose, heading, distance, half, margin)
        assert result is clear, (heading, distance, result, clear)
        self.add("backup_grid", *pose, heading, distance, *half, margin,
                 *grid.shape[::-1], *origin, res, *grid.flat)
        self.expected.append([-1 if clear is None else int(clear)])

    def guard(self, cloud, drops, v, age, wheels, half=(.24, .28)):
        self.add("guard", *v, *half, age, len(wheels),
                 *(a for w in wheels for a in (w.x, w.y, w.offset, w.steer_min, w.steer_max)),
                 *encoded(cloud), *encoded(drops))
        limited = limit_twist(Twist2D(*v), wheels)
        self.expected.append([
            limited.vx, limited.vy, limited.wz,
            swept_limit(cloud, *v, *half, self.cfg, age),
            wheel_swept_limit(cloud, *v, wheels, self.cfg, age),
            drop_motion_limit(drops, *v, math.hypot(*half), self.cfg, 0.),
        ])

    def scan(self, time, ranges, pose):
        start, increment, low, high = -math.pi, math.tau / len(ranges), .05, 8.
        self.add("scan", time, start, increment, low, high, *pose, len(ranges), *ranges)
        updated = self.people.observe(ranges, start, increment, low, high, pose, time)
        predictions = self.people.predictions(time)
        self.expected.append([int(updated), *(a for p in predictions for a in (
            *p.start, *p.velocity, p.radius, p.valid_for, int(p.confirmed)))])

    def confirm(self, points, time):
        points = xy(points)
        self.add("confirm", time, *encoded(points))
        self.people.confirm(points, time)

    def view(self, cloud, candidates, laser, stationary=True):
        cloud, candidates, laser = map(xy, (cloud, candidates, laser))
        camera = CameraView((.13, 0.), 0., .18, .62)
        half, margin, voxel = np.array((.21, .26)), .04, .05
        self.add("view", *camera.origin, camera.yaw, camera.near, camera.half_tangent, *half, margin, voxel,
                 int(stationary), *encoded(cloud), *encoded(candidates), *encoded(laser))
        targets = memory_blockers(cloud, candidates, (0., 0., 0.), laser, half, margin, voxel, (.2, 0.))
        all_points = np.vstack((laser, cloud, targets))
        plan = plan_view(targets, all_points, camera, half, margin, np.deg2rad(np.arange(0, 360, 15)),
                         allow_stationary=stationary)
        self.expected.append([len(targets), *([plan.heading, plan.distance, plan.yaw] if plan else ["none"])])

    def arc(self, grid, path, cloud, candidates, laser):
        start, origin, res = (.025, .025, 0.), (-1., -1.), .05
        half, swept, voxel = (.30, .23), (.35, .28), .05
        path, cloud, candidates, laser = map(xy, (path, cloud, candidates, laser))
        h, w = grid.shape
        self.add("arc", 0., *start, *half, *swept, voxel, w, h, *origin, res, *grid.flat,
                 *encoded(path), *encoded(cloud), *encoded(candidates), *encoded(laser))
        targets = projected_blockers(path, 0., np.array(start), grid, np.array(origin), res, half,
                                     swept, cloud, candidates, laser, voxel)
        self.expected.append(["none"] if targets is None else [len(targets), *targets.flat])

    def map(self, grid, pose, radius):
        h, w = grid.shape
        origin, res = (-1., -.75), .05
        self.add("map", *pose, radius, w, h, *origin, res, *grid.flat)
        path = nearest_free(grid, res, origin, pose)
        lethal = lethal_points(grid, res, origin, pose, radius)
        self.expected.append([*(path or ("none",)), *lethal.flat])

    def verify(self, executable):
        proc = subprocess.run([str(Path(executable).resolve())], input="\n".join(self.lines), text=True,
                              capture_output=True, check=True)
        output = [line.split() for line in proc.stdout.splitlines()]
        assert len(output) == len(self.expected), (len(output), len(self.expected))
        for i, (got, want) in enumerate(zip(output, self.expected)):
            assert len(got) == len(want), (i, got, want)
            for a, b in zip(got, want):
                match = a == b if isinstance(b, str) else math.isclose(float(a), b, abs_tol=1e-9, rel_tol=1e-9)
                assert match, (i, got, want)
        return len(output)


def fixture():
    f = Fixture()
    f.slide([])
    f.slide([(-.56, 0.), (1., 1.)])
    f.slide([(-.225, 0.), (1., 1.)])
    f.slide([(-.225, 0.), (1., 1.)], h=0.)
    f.slide([(.08, .30), (.13, .30), (.17, .30), (.8, 1.)], h=0.)
    f.slide([(1., 1.)], drop=[(-.43, .06)], mapped=[(-.48, .01)])
    f.slide([(1., 1.)], mapped=[(-.30, 0.)])
    f.backup([(1., 1.)])
    f.backup([(1., 1.)], drops=[(-.43, .06)])
    f.backup([(1., 1.)], mapped=[(-.49, 0.)])
    f.backup([(-.49, 0.), (1., 1.)])
    f.backup([(1., 1.)], fresh=False)
    f.backup([(1., 1.)], surround=False)
    grid = np.zeros((80, 80), np.int8)
    grid[40, 43] = 100
    for heading, distance, clear in ((math.pi, .03, True), (math.pi/2, .03, True),
                                     (0., .03, False), (0., .5, False)):
        f.backup_grid(grid, heading, distance, clear)
    grid[40, 37] = 100  # a separating point cannot excuse another deepening overlap
    f.backup_grid(grid, math.pi, .03, False)
    grid.fill(0)
    grid[40, 30] = 100  # new occupancy in the swept footprint
    f.backup_grid(grid, math.pi, .3, False)
    grid.fill(0)
    grid[40, 34] = -1
    f.backup_grid(grid, math.pi, .3, None)
    rng = np.random.default_rng(21)
    wheels = [Wheel(str(i), x, y, .10, lo, hi)
              for i, (x, y, lo, hi) in enumerate((
                  (.14, .12, -.26, 1.67), (.14, -.12, -1.67, .26),
                  (-.14, .12, -1.67, .26), (-.14, -.12, -.26, 1.67)))]
    for _ in range(100):
        cloud = rng.uniform(-1., 1., (20, 2))
        drops = rng.uniform(-1., 1., (2, 2))
        f.slide(cloud, drops, rng.uniform(-1., 1., (3, 2)), rng.uniform(-math.pi, math.pi))
        f.guard(cloud, drops, rng.uniform(-.45, .45, 3), .12, wheels)
    for v in ((.3, 0., 0.), (.25, .04, .12), (.23, -.03, -.10), (0., 0., .5), (-.2, 0., 0.)):
        for tag in (0, -1, 50, 100):
            grid = np.zeros((12, 10), np.int8)
            grid[4:7, 2:5] = tag
            f.floor(grid, v, strict=True)
            f.floor(grid, v)
    f.floor(np.empty((0, 0)), (.3, 0., 0.), strict=True)
    # A compact cluster moves across previously visible space. Three clear
    # beams in the old and new captures establish bidirectional vacancy.
    for i in range(11):
        t = 10. + .2 * i
        ranges = np.full(720, 5., dtype=np.float32)
        if i < 7:
            centre = 292 + 7 * i
            ranges[centre - 2:centre + 3] = 1.2
        f.scan(t, ranges, (0., 0., 0.))
        if i == 4:
            bearing = -math.pi + (292 + 7 * i) * math.tau / len(ranges)
            f.confirm([(1.2 * math.cos(bearing), 1.2 * math.sin(bearing))], t)
    assert any(len(out) > 1 for out in f.expected[-11:])
    laser = [(2., 0.), (-2., 0.), (0., 2.), (0., -2.)]
    f.view([(.30, .01)], [(.30, .01)], laser)
    f.view([(.24, .02)], [(.24, .02)], laser)
    f.view([(.24, .02)], [(.24, .02)], laser + [(.20, .02)])
    f.view([(.24, .02), (.25, -.06)], [(.24, .02)], laser, stationary=False)
    grid = np.zeros((50, 50), np.int8)
    arc = [(.075, .025), (.125, .025)]
    target = [(.425, .025)]
    f.arc(grid, arc, target, target, [(1., 1.)])
    grid[20, 28] = 100
    f.arc(grid, arc, target, target, [(1., 1.)])
    f.arc(grid, arc, target, target, [(.40, -.12)])
    grid[20, 29] = 100
    f.arc(grid, arc, target, target, [(1., 1.)])
    grid.fill(-1)
    grid[10:13, 10:13] = 99
    grid[11, 10] = 100
    grid[12, 10] = 100
    f.map(grid, (-.44, -.18, .32), .3)
    grid[11, 14] = 0
    f.map(grid, (-.44, -.18, .32), .3)
    return f


if __name__ == "__main__":
    executable = sys.argv[1]
    print(f"Recovery parity passed for {fixture().verify(executable)} geometry and tracking results")
    if len(sys.argv) > 2:
        # Forward the remaining CLI to the repository's replay. The wrappers
        # compare the actual policy inputs while leaving its report untouched.
        assert sys.argv[2] == "--replay"
        sys.path.insert(0, str(src.parents[1] / "tools"))
        import replay_d455

        recorded = Fixture()
        empty = xy([])

        def floor(patch, vx, vy, wz, hx, hy, *, braking=None, observation_age=0.):
            assert braking is None or braking == recorded.cfg
            grid, *origin = patch if patch is not None else (np.empty((0, 0)), 0., 0., .1)
            recorded.floor(grid, (vx, vy, wz), half=(hx, hy), age=observation_age, origin=origin)
            return motion_policy(patch, vx, vy, wz, hx, hy, braking=braking, observation_age=observation_age)

        def guard(points, vx, vy, wz, hx, hy, cfg, age):
            assert cfg == recorded.cfg
            recorded.guard(points, empty, (vx, vy, wz), age, (), half=(hx, hy))
            return swept_limit(points, vx, vy, wz, hx, hy, cfg, age)

        def drop(points, vx, vy, wz, radius, cfg, age):
            assert cfg == recorded.cfg and age == 0.
            recorded.guard(empty, points, (vx, vy, wz), age, (), half=(radius, 0.))
            return drop_motion_limit(points, vx, vy, wz, radius, cfg, age)

        replay_d455.motion_policy = floor
        replay_d455.swept_limit = guard
        replay_d455.drop_motion_limit = drop
        sys.argv = [str(replay_d455.__file__), *sys.argv[3:]]
        replay_d455.main()
        assert recorded.expected, "replay had no policy inputs"
        print(f"Recovery parity passed for {recorded.verify(executable)} recorded D455 policy inputs")
