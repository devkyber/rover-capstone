"""Autonomy part of the Station link: map, path, mission state, mission commands.

Owned by station_link (same WebSocket, port 8000). Everything here is
optional: without SLAM/Nav2/mission nodes the fields stay empty and the
Station hides its MAP panel.

rover -> station
  telemetry["nav"]   every telemetry message: map pose; mission summary and sim
                     truth at most 4 times a second (the page keeps the last)
  {"type": "map"}    on change (<= 1 Hz): occupancy grid, 1 byte per cell, base64
                     0 unknown, 1 free, 2 occupied, 3 uncertain
  {"type": "plan"}   on change (<= 2 Hz): Nav2 global path, map frame
  {"type": "world"}  once per connection in simulation: true walls (start frame)
station -> rover
  {"type": "mission", "action": ...}  -> /rover/mission/command (mission_node format)
"""
import base64
import json
import math
import time

import numpy as np
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from rover_core.mission_command import normalize_mission_command

MAX_CELLS = 360_000          # larger maps are sent at a coarser resolution


def encode_grid(data, width, height, resolution, max_cells=MAX_CELLS):
    """OccupancyGrid data -> (bytes, width, height, resolution) with 0/1/2/3 codes."""
    g = np.asarray(data, dtype=np.int16).reshape(height, width)
    step = 1
    while (width // step) * (height // step) > max_cells:
        step += 1
    if step > 1:
        h, w = (height // step) * step, (width // step) * step
        blocks = g[:h, :w].reshape(h // step, step, w // step, step)
        occ = (blocks >= 65).any(axis=(1, 3))
        free = ((blocks >= 0) & (blocks <= 25)).any(axis=(1, 3))
        known = (blocks >= 0).any(axis=(1, 3))
        code = np.where(occ, 2, np.where(free, 1, np.where(known, 3, 0)))
    else:
        code = np.where(g < 0, 0, np.where(g <= 25, 1, np.where(g >= 65, 2, 3)))
    code = code.astype(np.uint8)
    return code.tobytes(), code.shape[1], code.shape[0], resolution * step


class AutonomyRelay:
    def __init__(self, node, broadcast, map_frame="map", base_frame="base_link", *, shared_tf=None):
        self.node = node
        self.broadcast = broadcast                    # callable(text)
        self.map_frame, self.base_frame = map_frame, base_frame
        self.tf = Buffer() if shared_tf is None else shared_tf
        self.tf_listener = TransformListener(self.tf, node) if shared_tf is None else None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        node.create_subscription(Path, "/plan", self._on_plan, 10)
        node.create_subscription(String, "/rover/mission_status", self._on_mission, 10)
        node.create_subscription(String, "/sim/status", self._on_sim, 10)
        node.create_subscription(String, "/sim/world", self._on_world, latched)
        self.pub_cmd = node.create_publisher(String, "/rover/mission/command", 10)
        self.map_msg = None          # encoded JSON text of the newest map
        self.map_dirty = False
        self.map_info = None
        self.plan_msg = None
        self.plan_dirty = False
        self._plan_sent = 0.0
        self.mission = None
        self.mission_at = -1e9
        self.sim = None
        self.sim_at = -1e9
        self.world_msg = None
        self._pose = None
        self._pose_at = 0.0
        self._detail_at = 0.0
        node.create_timer(1.0, self._push_map)
        node.create_timer(0.5, self._push_plan)

    # ── ROS inputs ────────────────────────────────────────────────────
    def _on_map(self, m):
        raw, w, h, res = encode_grid(m.data, m.info.width, m.info.height, m.info.resolution)
        o = m.info.origin.position
        self.map_info = (w, h, res, o.x, o.y)
        self.map_msg = json.dumps({"type": "map", "w": w, "h": h, "res": res,
                                   "origin": [o.x, o.y],
                                   "data": base64.b64encode(raw).decode("ascii")},
                                  separators=(",", ":"))
        self.map_dirty = True

    def _on_plan(self, m):
        count = len(m.poses)
        step = max(1, count // 150)
        samples = m.poses[::step]
        if count and (count - 1) % step:
            samples.append(m.poses[-1])
        points = [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)] for p in samples]
        self.plan_msg = json.dumps({"type": "plan", "points": points},
                                   separators=(",", ":"))
        self.plan_dirty = True

    def _on_mission(self, m):
        try:
            status = json.loads(m.data)
            if isinstance(status, dict) and isinstance(status.get("state"), str):
                self.mission = status
                self.mission_at = time.monotonic()
        except ValueError:
            pass

    def _on_sim(self, m):
        try:
            self.sim = json.loads(m.data)
            self.sim_at = time.monotonic()
        except ValueError:
            pass

    def _on_world(self, m):
        try:
            w = json.loads(m.data)
        except ValueError:
            return
        self.world_msg = json.dumps({"type": "world", "name": w.get("name"), "segments": w.get("segments", [])},
                                    separators=(",", ":"))

    # ── outputs ───────────────────────────────────────────────────────
    def _push_map(self):
        if self.map_dirty and self.map_msg:
            self.map_dirty = False
            self.broadcast(self.map_msg)

    def _push_plan(self):
        if self.plan_dirty and self.plan_msg:
            self.plan_dirty = False
            self.broadcast(self.plan_msg)

    def on_connect(self, send):
        for text in (self.world_msg, self.map_msg, self.plan_msg):
            if text:
                send(text)

    def _map_pose(self):
        now = time.monotonic()
        if now - self._pose_at < 0.1:             # plot pose at up to 10 Hz
            return self._pose
        self._pose_at = now
        try:
            t = self.tf.lookup_transform(self.map_frame, self.base_frame, Time(), timeout=Duration(seconds=0.0))
        except TransformException:
            self._pose = None
            return None
        tr = t.transform
        q = tr.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self._pose = [round(tr.translation.x, 3), round(tr.translation.y, 3), round(yaw, 4)]
        return self._pose

    def telemetry_fields(self):
        now = time.monotonic()
        mission = self.mission if now - self.mission_at < 3.0 else None
        sim = self.sim if now - self.sim_at < 3.0 else None
        pose = self._map_pose()
        if mission is None and pose is None and sim is None and self.map_msg is None:
            return None
        nav = {"pose": pose, "map": self.map_msg is not None}
        if now - self._detail_at < 0.25:
            return nav
        self._detail_at = now
        nav["mission"] = None
        nav["sim"] = None
        if mission:
            nav["mission"] = {k: mission.get(k) for k in (
                "state", "detail", "goal", "waypoints", "index", "loop", "frontiers", "home",
                "drive_ready", "estop", "pilot_reason", "depth_movers", "scan_age_s",
                "nav_ready", "free_m2", "battery_rtb", "elapsed_s", "reached", "failed", "events", "blacklist")}
        if sim:
            nav["sim"] = {k: sim.get(k) for k in ("world", "truth", "contacts", "in_contact",
                                                    "distance", "min_clearance", "people")}
        return nav

    # ── commands ──────────────────────────────────────────────────────
    def handle(self, msg):
        """Returns an operator event text, or None if the message was ignored."""
        cmd = normalize_mission_command(msg, max_patrol_points=50)
        if cmd is None or cmd["action"] == "save_map":
            return None
        action = cmd["action"]
        # Both the selector and the pilot consume this command. Suppress
        # duplicates before publishing, only with a recent 5 Hz heartbeat.
        if (action == "explore" and self.mission and self.mission.get("state") == "EXPLORE"
                and 0 <= time.monotonic() - self.mission_at < .5):
            return "MISSION EXPLORE already active"
        if action in ("goto", "patrol"):
            grid = self.map_info
            if grid is None:
                return f"MISSION {action.upper()} rejected: waiting for the SLAM map"
            w, h, res, ox, oy = grid
            points = [(cmd["x"], cmd["y"])] if action == "goto" else cmd["points"]
            for x, y in points:
                if not (ox <= x < ox + w * res and oy <= y < oy + h * res):
                    return f"MISSION {action.upper()} rejected: ({x:.2f}, {y:.2f}) outside the current SLAM map"
        self.pub_cmd.publish(String(data=json.dumps(cmd)))
        return f"MISSION {action.upper()}" + (f" ({cmd['x']:.2f}, {cmd['y']:.2f})" if action == "goto" else
                                             f" {len(cmd['points'])} points" if action == "patrol" else "")
