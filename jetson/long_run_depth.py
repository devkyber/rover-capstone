"""Observe already deprojected exposures after the installed live guard publishes."""
import json
import math
from pathlib import Path
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from rover_autonomy.depth_obstacles import DepthObstacles, transform_arrays
from rover_autonomy.terrain import Ramp, Terrain, TerrainConfig, TerrainObserver
from long_run_terrain import TerrainHistory, sparse_descent, broad_riser


class FieldDepth(DepthObstacles):
    def __init__(self):
        super().__init__()
        if not self.cfg.mark_drops or self.odom_frame != "odom":
            raise RuntimeError("terrain observation requires drop detection and odom")
        self.tracker = TerrainObserver(TerrainConfig())
        self.history = TerrainHistory()
        self.report = self.create_publisher(String, "/rover/terrain", 1)
        self.keepout = self.create_publisher(String, "/rover/terrain_edges",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.points = None
        process = self.pipeline.update

        def capture_points(*args, **kwargs):
            result = process(*args, **kwargs)
            self.points = result.extra["points_base"]
            self.drops = result.drops
            return result

        self.pipeline.update = capture_points

    def _process_capture(self, capture, camera_tf, odom_tf):
        self.points = None
        before = self.frames
        super()._process_capture(capture, camera_tf, odom_tf)
        if self.frames == before or self.points is None or odom_tf is None:
            return
        stamp = self.stamp.nanoseconds*1.e-9
        if stamp <= self.history.time:
            return
        _, eye = transform_arrays(camera_tf)
        rotation, position = transform_arrays(odom_tf)
        if stamp-self.history.time > .45:
            self.tracker.last_ramp = None
        terrain, _, _ = self.tracker.update(self.points, eye, self.cfg.base_height, (rotation, position))
        pose = (*position[:2], math.atan2(rotation[1, 0], rotation[0, 0]))
        measured = (terrain.kind == "drop" and any(
            abs(x-terrain.hazard_x) < .15 and abs(y) <= self.tracker.cfg.terrain_half_width
            for x, y in self.drops))
        if terrain.kind in ("obstacle", "drop", "ramp", "unobserved", "clear"):
            # Same gravity alignment as TerrainObserver, without modifying
            # the input, original guard, drop lips or costmap marks.
            c, s = math.cos(pose[2]), math.sin(pose[2])
            level = self.points @ (rotation.T @ [[c,-s,0.],[s,c,0.],[0.,0.,1.]])
            face = broad_riser(level, self.cfg.base_height, self.tracker.cfg)
            if face is not None and terrain.kind != "drop":
                terrain = Terrain("riser", terrain.floor_observed, face)
            elif terrain.kind == "drop" and not measured and not len(self.drops):
                fit = sparse_descent(level, self.cfg.base_height, self.tracker.cfg)
                if fit is not None:
                    terrain = Terrain("ramp", True, ramp=Ramp(*fit))
        state, changed = self.history.update(stamp, terrain, pose, self.tracker.cfg,
                                             measured_drop=measured)
        self.report.publish(String(data=json.dumps(state, allow_nan=False)))
        if changed:
            self.keepout.publish(String(data=json.dumps(self.history.snapshot(), allow_nan=False)))
        self.stats["field_terrain"] = terrain.status()


if __name__ == "__main__":
    if Path(sys.argv[1]).name != "depth_obstacles":
        raise RuntimeError("unexpected depth executable")
    sys.argv.pop(1)
    rclpy.init()
    node = FieldDepth()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
