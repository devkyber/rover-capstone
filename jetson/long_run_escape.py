"""Run the original long-run recovery tick on the installed vehicle I/O.

The launch prefix supplies the installed executable and its ROS arguments.
Use the staged source under a distinct namespace, leaving the installed
rover_autonomy imports of the depth, drop and swept-footprint guards intact.
"""
from dataclasses import replace
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import yaml
import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from rover_interfaces.msg import FlipState, WheelStates
from long_run_flip import FlipReview
from rover_autonomy.terrain import (TerrainRelease, drop_motion_limit, forward_limit,
                                    swept_limit, wheel_swept_limit, SWEEP_PADDING_M)
from rover_autonomy.escape_node import scale_twist
from long_run_terrain import LiftEvidence, speed_scale
from long_run_blockage import Refusal, at_boundary, local_cells, straight_bound, tracking_straight, rear_approach
from geometry_msgs.msg import Point32, PointStamped, PolygonStamped, Twist
from rover_core.swerve import Twist2D, limit_twist, reachable
from rover_drive.bringup import config_path
from rover_autonomy.escape import drop_free_distance, free_distance, mapped_free_distance
from rover_autonomy.escape_node import CARDINAL_HEADINGS, Escape as VehicleIO
from src.rover_autonomy.rover_autonomy.escape import choose_heading
from src.rover_autonomy.rover_autonomy.escape_node import Escape as LongRun
from src.rover_autonomy.rover_autonomy.escape import fresh_directions, shorter_slide
from long_run_footprint import monitor_shape, receding_constraints, tangent_shape, wheel_envelope
from long_run_footprint import mapped_slide_distance, slide_constraints, turn_preview
from long_run_envelope import (diagonal_command, outline, rounded_room, steering_envelope,
                               CrabBlend, other_exits, path_bearing, prefer_progress,
                               prefer_new_lane, retry_after_abort, side_opening, toward_route, turn_rank)


class FieldEscape(VehicleIO):
    # Use exactly the same timestamped 2D costmap inverse in the field.
    # VehicleIO's footprint callback dispatches through this method.
    _update_footprint = LongRun._update_footprint

    def _shape(self):
        if not hasattr(self, '_corner_cut'):
            self._corner_cut = self.declare_parameter("swept_corner_cut", 0.).value
            config = yaml.safe_load(config_path().read_text())["drive"]["ros__parameters"]
            self._straight_wheels = straight_bound(config)
            self._pivots = wheel_envelope(config)
            self._sweep = steering_envelope(config, self._pivots) if self._corner_cut > 0. and self.steer_wheels else None
        if self._corner_cut > 0. and self.steer_wheels:
            half, vertices = tangent_shape((self.half_len, self.half_wid),
                                           (self.swept_len, self.swept_wid), self._pivots)
            return half, self._corner_cut, vertices
        return monitor_shape((self.half_len, self.half_wid),
                             (self.swept_len, self.swept_wid), self._corner_cut)

    def _publish_collision_footprint(self):
        msg = PolygonStamped()
        msg.header.frame_id = self.base
        msg.header.stamp = self.get_clock().now().to_msg()
        vertices = self._shape()[2]
        if self._sweep:
            vertices = outline((self.half_len, self.half_wid), self._sweep)
        msg.polygon.points = [Point32(x=float(x), y=float(y)) for x, y in vertices]
        self.collision_footprint.publish(msg)

    def _slide_limits(self, points, mapped, heading, margin, distance):
        half, cut, vertices = self._shape()
        # A point farther than the circumscribed radius plus travel
        # and margin cannot reach the footprint on this slide.
        p = np.asarray(points, float).reshape(-1, 2)
        if not len(p) or not np.isfinite(p).all() or not np.isfinite(mapped).all():
            return 0., 0.
        near = p[np.linalg.norm(p, axis=1) <= math.hypot(*half)+distance+self.margin]
        if self._sweep and self.axis_motion and heading in CARDINAL_HEADINGS:
            body = self.half_len, self.half_wid
            # Use the actual union for clearance, retaining the larger
            # convex shape as an early warning for turn preferences.
            measured = free_distance(p, heading, *body, self.margin, distance,
                                     physical_half=self._physical_half())
            # No steering excursion for a pure longitudinal departure
            # with four measured AND commanded angles inside the proven
            # straight bound. A stale sample restores the full turn sweep.
            straight = (self._leaving and abs(math.sin(heading)) < 1.e-9
                        and time.monotonic() < self._straight_until
                        and body[0] >= self.nominal_half[0]-1e-6
                        and body[1] >= self.nominal_half[1]-1e-6)
            if len(near) and not straight:
                measured = min(measured, rounded_room(
                    near, heading, self._sweep, self.margin, distance,
                    wheel_radius=max(w[2] for w in self._pivots)))
            # Each cell already represents an area. Account for its full
            # radius once, with the live scan margin enforced above.
            cell_radius = max(0., margin-self.margin)
            box = monitor_shape(body, body, 0.)[2]
            room = min(mapped_slide_distance(mapped, heading, box, cell_radius, distance),
                       rounded_room(mapped, heading, self._sweep, cell_radius, distance, cells=True))
            return measured, room
        if cut and self.steer_wheels:
            live = slide_constraints(near, heading, vertices)
            cell_radius = max(0., margin-self.margin)
            room = mapped_slide_distance(mapped, heading, vertices, margin, distance, cell_radius)
            # Keep the independent physical box and the full cell radius.
            room = min(room, mapped_free_distance(mapped, heading, *self._physical_half(),
                                                  cell_radius, distance))
        else:
            live = receding_constraints(near, heading, vertices)
            cells = receding_constraints(mapped, heading, vertices, margin)
            room = mapped_free_distance(cells, heading, *half, margin, distance)
        # A nonempty scan made entirely of receding corners is distinct
        # from an unavailable scan. The latter still permits no motion.
        measured = (distance if not len(live) else
                    free_distance(live, heading, *half, self.margin, distance,
                                  physical_half=self._physical_half()))
        if measured < distance and len(live) < len(near):
            # Preserve continuous-wall support from the full ordered scan.
            measured = max(measured, free_distance(p, heading, *half, self.margin, distance,
                                                   physical_half=self._physical_half()))
        return measured, room

    def __init__(self):
        super().__init__()
        self.terrain_report = None
        self.terrain_edges = np.empty((0, 2))
        self.risers = np.empty((0, 2))
        self.release_speed = TerrainRelease()
        self.lift = LiftEvidence()
        self.displaced = False
        self.review = FlipReview()
        self.arrival = self.arrival_pose = None
        self.arrival_until = self.park_until = self.quiet_until = -math.inf
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.lift_pub = self.create_publisher(Bool, "/rover/pose_invalid", durable)
        self.review_pub = self.create_publisher(String, "/rover/flip_review", durable)
        self.create_subscription(FlipState, "/rover/flip_state", self._face, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/mpu/data_raw", self._imu, qos_profile_sensor_data)
        self.create_subscription(WheelStates, "/rover/wheel_states", self._wheels, qos_profile_sensor_data)
        self.create_subscription(String, "/rover/terrain", self._terrain, 1)
        self.create_subscription(String, "/rover/terrain_edges", self._edges, durable)
        self.refusal = Refusal()
        self._rear_request = Refusal()
        self._map_pose = None
        self._rear_turn = -math.inf
        self._straight_until = -math.inf
        self._local = None
        self._leaving = False
        self._last_notice = -math.inf
        self._last_hold_log = -math.inf
        self._guard_since = self._guard_last = None
        self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self._on_local,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.last_slide = None
        self._completed_slide = None
        self._failed_strokes = []
        self._last_stationary_scan = self._prior_scan = None
        self._crab = CrabBlend()
        self._preview_scan = None
        self._proposal = self._braking = self._preview_goal = None
        self._no_exit = False
        self._target_bearing = None
        self._held_since = self._held_last = None
        self._carrot = None
        self.create_subscription(PointStamped, "/lookahead_point", self._on_carrot, 1)
        self.near_home_until = -math.inf
        # Leave room for tracking overshoot at the physical stops. Project
        # the twist against inset endpoints so crab still has a valid edge.
        margin = math.radians(2)
        self.command_wheels = [
            replace(w, steer_min=min(0., w.steer_min + margin),
                    steer_max=max(0., w.steer_max - margin)) for w in self.steer_wheels]

    def _on_drive(self, msg):
        super()._on_drive(msg)
        self._straight_until = -math.inf
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        self.park_until = (time.monotonic()+.85 if status.get("estop") is True
                           and (status.get("wheel_write") or {}).get("moving") is False else -math.inf)
        if tracking_straight(status, self._straight_wheels):
            write = status.get("wheel_write")
            stamp = write.get("stamp_ns") if isinstance(write, dict) else None
            if type(stamp) is int:
                age = (self.get_clock().now().nanoseconds-stamp)*1.e-9
                if -.05 <= age < self.sensor_timeout:
                    self._straight_until = time.monotonic()+self.sensor_timeout-max(0.,age)

    def _on_mission(self, msg):
        previous = self.goal
        super()._on_mission(msg)
        if self.mission_state == "DONE":
            report = json.loads(msg.data)
            self.arrival = report.get("goto_arrival")
            self.arrival_pose = report.get("review_pose")
            self.arrival_until = time.monotonic()+1.4
        else:
            self.arrival = None
        if not self.goal_active:
            self._completed_slide = None
        if previous != self.goal or not self.goal_active:
            self._crab.reset()
            self.refusal.reset()
            self._rear_request.reset()
            self._rear_turn = -math.inf
            if self._leaving and self.escaping:
                self._end("blocked start goal changed")
            self._carrot = self._held_since = self._held_last = None
            self._guard_since = self._guard_last = None
        self._target_bearing = None
        self._map_pose = None
        if self.mission_state in ("GOTO", "EXPLORE", "RETURN") and self.goal_active:
            status = json.loads(msg.data)
            pose, target = status.get("pose"), status.get("goal")
            if (isinstance(pose, list) and len(pose) >= 3 and isinstance(target, list)
                    and len(target) >= 2 and all(type(v) in (int, float) and math.isfinite(v)
                                              for v in pose[:3]+target[:2])):
                self._map_pose = pose
                self._target_bearing = math.atan2(target[1]-pose[1], target[0]-pose[0])-pose[2]
        self.near_home_until = -math.inf
        if self.mission_state == "RETURN":
            status = json.loads(msg.data)
            pose, home = status.get("pose"), status.get("home")
            if (isinstance(pose, list) and isinstance(home, list) and len(pose) >= 2 and len(home) >= 2
                    and all(type(v) in (int, float) for v in pose[:2] + home[:2])
                    and math.dist(pose[:2], home[:2]) < .25):
                self.near_home_until = time.monotonic() + self.mission_timeout

    def _limited(self, msg):
        t = limit_twist(Twist2D(msg.linear.x, msg.linear.y, msg.angular.z), self.command_wheels)
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = t.vx, t.vy, t.wz
        # Leave braking room for final yaw without changing approach speed.
        if (self.mission_state == "RETURN" and time.monotonic() < self.near_home_until
                and not t.vx and not t.vy):
            cmd.angular.z = max(-.32, min(.32, t.wz))
        return cmd

    def _on_carrot(self, msg):
        self._carrot = None
        if msg.header.frame_id == self.base and self.goal_active:
            now = time.monotonic()
            until = self._expiry(msg.header.stamp, min(.2, self.sensor_timeout), now)
            if until > now:
                self._carrot = until, msg.point.x, msg.point.y
                if math.hypot(msg.point.x, msg.point.y) >= .18 and not self.escaping:
                    self.refusal.request(now, self.odom_pose)
                    if self.mission_state in ("GOTO", "EXPLORE") and rear_approach(
                            self._carrot[1:],self.goal,self._map_pose):
                        self._rear_request.request(now,self.odom_pose)
                    else:
                        self._rear_request.reset()

    def _on_local(self, msg):
        now = time.monotonic()
        expiry = self._expiry(msg.header.stamp, .95, now)
        i = msg.info
        if (msg.header.frame_id != self.odom_frame or expiry <= now or
                i.width*i.height != len(msg.data) or i.origin.orientation.w != 1.):
            self._local = None
            return
        self._local = (expiry, np.asarray(msg.data, np.int8).reshape(i.height,i.width),
                       i.resolution, (i.origin.position.x,i.origin.position.y))

    def _nearby(self, now):
        if not self._local or now >= self._local[0] or self.odom_pose is None:
            return None
        _, grid, res, origin = self._local
        return local_cells(grid, res, origin, self.odom_pose,
                           math.hypot(*self._monitor_half())+self.distance+self.margin)

    def _try_rear_progress(self, now):
        # Do not interrupt a progressing turn. A stale command, goal,
        # local map, scan, guard or operator override precludes this action.
        if (self.mission_state not in ("GOTO", "EXPLORE") or not self.goal_active or self.escaping
                or not self.axis_motion or not self.command_wheels
                or not self._rear_request.ready(now) or now-self._rear_turn>.25
                or not self._carrot or now>=self._carrot[0]
                or not rear_approach(self._carrot[1:],self.goal,self._map_pose)
                or self.odom_speed>=.01 or abs(self.odom_wz)>=.03
                or self._blocked(now) or not self.surround_observed
                or now>=min(self.recovery_scan_until,self.depth_until,self.costmap_until)
                or now<self.final_request_until or now-self.last_end<.6
                or not self._unvetoed(math.pi)):
            return
        self._leaving = True
        path = self._choose_slide((math.pi,))
        if path is None or path[1]<.05:
            self._leaving = False
            return
        length = min(.16,path[1]-.01)
        self.escaping = now,math.pi,length,self.pos
        self._rear_request.reset()
        self._event(f"rear path: sliding {length:.2f} m toward 180 deg")

    def _start_refused(self, now):
        self._leaving = False
        if (not self.goal_active or self.mission_state not in ("EXPLORE","GOTO","RETURN")
                or not self.refusal.ready(now) or now < self.final_request_until
                or now >= self.costmap_until or now >= self.depth_until
                or now < self.near_home_until):
            return False
        cells = self._nearby(now)
        if not at_boundary(cells, (self.half_len,self.half_wid), self._local[2] if self._local else 0.):
            return False
        self._leaving = True
        if now-self._last_notice >= .8:
            self._event("blocked start: local footprint occupied")
            self._last_notice = now
        return True

    def _departure_room(self, now, heading, travel):
        if not self._leaving:
            return travel
        cells = self._nearby(now)
        if cells is None or now >= self.depth_until:
            return 0.
        radius = self._local[2]/math.sqrt(2)
        body = self.half_len,self.half_wid
        # No new intersection, no closing on an existing boundary cell.
        # Full mechanical, floor and live scan checks apply independently.
        box = monitor_shape(body, body, 0.)[2]
        room = mapped_slide_distance(cells, heading, box, radius, travel)
        if self._sweep:
            room = min(room, rounded_room(cells, heading, self._sweep, radius, travel, cells=True))
        return room

    def _forward_requested(self, msg):
        now = time.monotonic()
        if msg.linear.x or msg.linear.y or msg.angular.z:
            self.refusal.motion = now
        if msg.linear.x or msg.linear.y:
            self._rear_request.reset()
            self._rear_turn = -math.inf
        elif abs(msg.angular.z)>.05:
            self._rear_turn = now
        checked = False
        if (self._carrot and now < self._carrot[0] and self.axis_motion and self.command_wheels
                and self.mission_state in ("GOTO", "EXPLORE", "RETURN") and self.goal_active
                and now >= max(self.near_home_until, self.final_request_until)
                and not self.escaping and not msg.linear.y and self.surround_observed
                and now < self.recovery_scan_until and not self._blocked(now)):
            candidate = diagonal_command(msg.linear.x, msg.angular.z, *self._carrot[1:])
            if candidate is not None:
                if not reachable(Twist2D(*candidate), self.command_wheels):
                    # Fade out the crab component at the steering endpoint
                    # instead of switching the entire lateral command off.
                    lo, hi = 0., 1.
                    for _ in range(7):
                        mid = (lo+hi)/2
                        test = diagonal_command(msg.linear.x, msg.angular.z, *self._carrot[1:], mid)
                        if reachable(Twist2D(*test), self.command_wheels):
                            lo, candidate = mid, test
                        else:
                            hi = mid
                vx, vy, wz = candidate
                checked = reachable(Twist2D(*candidate), self.command_wheels)
                if checked and self._crab.accept(now, vy):
                    # Check extra travel before the velocity smoother. The
                    # monitored twist and all final guards remain downstream.
                    travel = max(self.distance, msg.linear.x*1.2)
                    grid, cells, margin = self._recovery_costmap(now, travel)
                    if grid is not None and min(self._slide_limits(
                            self._recovery_points(now), cells, math.atan2(vy, vx),
                            margin, travel)) >= travel:
                        msg = Twist()
                        msg.linear.x, msg.linear.y, msg.angular.z = candidate
                    else:
                        self._crab.reset()
        if not checked:
            self._crab.reset()
        super()._forward_requested(msg)

    def _on_monitored(self, msg):
        super()._on_monitored(msg)
        now = time.monotonic()
        if (self.escaping or not self.forwarding_motion or msg.linear.x or msg.linear.y
                or msg.angular.z or self.want_since is None or now >= self.nav_until):
            self._held_since = self._held_last = None
        else:
            if self._held_last is None or now-self._held_last > self.sensor_timeout:
                self._held_since = now
            self._held_last = now

    def _tick(self):
        now = time.monotonic()
        self._update_scan(now)
        # Keep a single independent observation for ranking only. A new
        # scan can make a blocked lane look open for just one cycle.
        if (self.goal_active and self.odom_pose is not None and not self.escaping
                and self.surround_observed and now < self.recovery_scan_until
                and self.odom_speed < .01 and abs(self.odom_wz) < .03):
            last = self._last_stationary_scan
            if last is None or last[0] != self.recovery_scan_until:
                self._prior_scan = last
                self._last_stationary_scan = (self.recovery_scan_until, now, tuple(self.odom_pose),
                                              self._recovery_points(now))
        else:
            self._last_stationary_scan = self._prior_scan = None
        if not self.displaced and (self.arrival or self.review.pending):
            sample = self.points if now < self.recovery_scan_until else None
            result = self.review.sample(
                now, self.arrival, self.estopped and now < self.park_until,
                now < self.quiet_until, self.arrival_pose if now < self.arrival_until else None,
                self.recovery_scan_until, sample)
            if result == "invalid":
                self._relocated()
            elif result == "verified":
                self.lift = LiftEvidence()
                self._review_status("verified")
        self._register_people_scan(now)
        if now >= self.final_request_until and self.final_request_until != -math.inf:
            self._clear_final_request()
        # The old tick reads surround_observed and scan_until. Preserve
        # the installed shorter recovery deadline without affecting Nav2.
        if not self.escaping:
            self._leaving = False
        if self._blocked(now) or not self.goal_active:
            self.refusal.reset()
            self._rear_request.reset()
        observed = self.surround_observed
        wedged, cooldown = self.wedged_s, self.cooldown
        try:
            if self.mission_state in ("GOTO", "EXPLORE", "RETURN") and self.goal_active:
                self.cooldown = min(cooldown, 2.)
                if retry_after_abort(self._failed_strokes, now, self.odom_pose):
                    # A failed stroke resets want_since. Bound the time to
                    # check a different exit while still requiring fresh intent.
                    self.wedged_s = min(wedged, 1.)
                if (self._held_last is not None and now-self._held_last < self.sensor_timeout
                        and now-self._held_since >= .6):
                    self.wedged_s = min(self.wedged_s, .8)
                if self._guard_stalled(now):
                    # Stops upstream of the collision monitor never appear
                    # in _on_monitored. Re-evaluate a different exit early.
                    self.wedged_s = min(self.wedged_s, .7)
            self.surround_observed = observed and now < self.recovery_scan_until
            self._no_exit = False
            self._try_rear_progress(now)
            LongRun._tick(self)
            if not self.escaping:
                self._leaving = False
            if self._no_exit:
                # A search that sent no motion can retry after this scan
                # expires. Keep the original cooldown for actual slides.
                self.last_end -= max(0., self.cooldown-self.sensor_timeout)
        finally:
            self.surround_observed = observed
            self.wedged_s, self.cooldown = wedged, cooldown

    def _choose_slide(self, headings, preview=None):
        # Apply the same bounds used at dispatch to each candidate before
        # ranking. A blocked best scan direction must not mask another exit.
        now = time.monotonic()
        half = self._monitor_half()
        grid, mapped, margin = self._recovery_costmap(now, self.distance)
        points = self._recovery_points(now)
        drops = self._points_in_base(self.drop_points)

        if self._leaving and (grid is None or preview is not None):
            return None
        short = []

        def available(heading, scan_free):
            if not self._unvetoed(heading):
                return 0.
            distance = min(scan_free, self.distance)
            measured, room = self._slide_limits(points, mapped, heading, margin, distance)
            distance = min(distance, measured, room, self._departure_room(now, heading, distance),
                           drop_free_distance(drops, heading, math.hypot(*half), distance))
            if distance < .03:
                # The original search discards even a useful positioning
                # move when the map clips a longer measured opening.
                # Require two sensor deadlines at the reduced slide speed.
                if (preview is None and self._sweep and grid is not None and self.axis_motion
                        and measured >= .03 and distance >= self.speed*self.sensor_timeout):
                    short.append((heading, distance))
                return 0.
            # Keep the original score when all checks allow the requested slide.
            return scan_free if distance >= min(scan_free, self.distance) else distance

        def pick(options):
            # Filter before available() so short strokes cannot reintroduce
            # a recently failed heading via their secondary candidate list.
            options = other_exits(options, self._failed_strokes, now, self.odom_pose, fallback=True)
            return choose_heading(self.points, self.half_len, self.half_wid, self.margin,
                                  headings=options, slide_limit=available)

        yaw = self.odom_pose[2] if self.odom_pose is not None else None
        options = fresh_directions(headings, self.last_slide, now, self.goal, self.pos, yaw)
        options = other_exits(options, self._failed_strokes, now, self.odom_pose)
        if preview is None and not self._leaving:
            # Only a preference. pick(headings) below still checks a sole
            # return path and the same map, drop, wheel and monitor limits.
            options = prefer_new_lane(options, getattr(self, "_completed_slide", None), now, self.odom_pose)
            prior = getattr(self, "_prior_scan", None)
            if (prior and self.odom_pose is not None and len(options) > 1
                    and 0. < now-prior[1] <= self.sensor_timeout
                    and math.dist(prior[2][:2], self.odom_pose[:2]) < .01
                    and abs(math.remainder(prior[2][2]-self.odom_pose[2], math.tau)) < .025):
                # Prefer a useful opening seen twice. Never substitute the
                # older observation for the current scan or wait for another.
                travel = min(.10, self.distance)
                stable = tuple(h for h in options if self._slide_limits(
                    prior[3], np.empty((0, 2)), h, margin, travel)[0] >= travel)
                if stable and len(stable) < len(options):
                    checked = pick(stable)
                    if checked and checked[1] >= travel:
                        options = stable
        if preview is not None:
            if grid is None:
                return None
            best = None
            for h in options:
                path = pick((h,))
                if not path:
                    continue
                maximum = min(self.distance, path[1])
                for fraction in (1., .75, .5, .25):
                    travel = maximum*fraction
                    if travel < max(.03, self.margin):
                        continue
                    clearance = preview(h, travel)
                    if clearance is None:
                        continue
                    bearing = self._target_bearing
                    progress = 0. if bearing is None else travel*math.cos(h-bearing)
                    score = turn_rank(clearance, travel, self.margin, progress)
                    if best is None or score > best[0]:
                        best = score, h, travel
            return best[1:] if best else None
        # Prefer a different checked direction after a return to the same
        # spot. Keep the original option if it is the only usable exit.
        path = pick(options)
        if self._leaving and self._target_bearing is not None and path:
            # Prefer the route direction over a reverse tie. Compare actual
            # usable travel, not distant scan returns beyond this slide.
            toward = [h for h in options if math.cos(h-self._target_bearing) > .5]
            direct = pick(toward) if toward else None
            if direct and direct[1] >= min(self.distance, path[1]):
                path = direct
        if (self._target_bearing is not None and self.axis_motion and path
                and math.cos(path[0]-self._target_bearing) < -.7):
            # A lateral route with useful travel beats backing straight
            # away from the waypoint. Keep reverse as a checked fallback.
            lateral = [h for h in options if abs(math.cos(h-self._target_bearing)) < .7]
            side = pick(lateral) if lateral else None
            if side and side[1] >= self.distance/2:
                path = side
        if (path and self.axis_motion and self.mission_state in ("EXPLORE", "GOTO", "RETURN")
                and self._target_bearing is not None and grid is not None):
            bearing = path_bearing(self._target_bearing, self._carrot, now)
            path = toward_route(path, options, bearing, self.distance, pick)
        if options and not self._leaving and self._target_bearing is not None and self.axis_motion and self.command_wheels:
            # Use the steering solution itself, never a nominal diagonal
            # that the vehicle would project onto a different line.
            a = path_bearing(self._target_bearing, self._carrot, now)
            t = limit_twist(Twist2D(math.cos(a), math.sin(a), 0.), self.command_wheels)
            h = math.atan2(t.vy, t.vx)
            if (grid is not None and math.hypot(t.vx, t.vy) > .5
                    and min(abs(math.remainder(h-k, math.tau)) for k in CARDINAL_HEADINGS) > .03
                    and any(abs(math.remainder(h-k, math.tau)) < .3 for k in options)):
                # A shorter checked oblique exit can still make more progress
                # than a full sideways stroke. Also try one smaller angle if
                # the outside wheel would run out of space on the first line.
                axis = min(options, key=lambda k: abs(math.remainder(h-k, math.tau)))
                for angle in (h, axis + .5*math.remainder(h-axis, math.tau)):
                    twist = Twist2D(self.speed*math.cos(angle), self.speed*math.sin(angle), 0.)
                    if not reachable(twist, self.command_wheels):
                        continue
                    diagonal = pick((angle,))
                    if prefer_progress(path, diagonal, a, self.distance):
                        path = diagonal
                        break
        if (not self._leaving and self.axis_motion and grid is not None
                and self._target_bearing is not None and self._guard_stalled(now)):
            bearing = path_bearing(self._target_bearing, self._carrot, now)
            side = side_opening(points, half, self.margin, options, pick, self.distance, bearing)
            if side is not None:
                path = side
        # Try every fresh exit, including short and oblique ones, before
        # reopening a previous exit. A changed goal alone is not movement.
        if path is None and not short and options is not headings:
            path = pick(headings)
        if path is None and short:
            path = max(short, key=lambda pair: pair[1])
        if path and self._sweep and path[1] < self.distance:
            # Stop one slow control tick before the computed boundary.
            # Otherwise a recomputed limit differs by floating point noise
            # and shorter_slide repeatedly cancels the last few centimetres.
            path = path[0], path[1] - self.speed*.5*.1
        self._no_exit = path is None
        return path

    def _preempt_turn(self, msg):
        now = time.monotonic()
        if (self.mission_state not in ("EXPLORE", "GOTO", "RETURN") or not self.goal_active or self.escaping
                or now < max(self.near_home_until, self.final_request_until)
                or (self.mission_state != "EXPLORE" and (
                    self._map_pose is None or math.dist(self._map_pose[:2], self.goal[:2]) < .5))
                or not self.axis_motion or not self.surround_observed or self._blocked(now)
                or now >= self.recovery_scan_until or now-self.last_end < min(self.cooldown, 2.)
                or msg.linear.x or msg.linear.y or not msg.angular.z):
            self._proposal = None
            return False
        if self._preview_scan == self.recovery_scan_until:
            return False
        self._preview_scan = self.recovery_scan_until
        # Look ahead in the commanded direction, even during ramp-up.
        arc = math.copysign(min(math.pi/4, max(math.pi/9, abs(msg.angular.z)*1.2)), msg.angular.z)
        preview = turn_preview(self._recovery_points(now), self._shape()[2], arc,
                               self.distance, self.margin)
        path = self._choose_slide(CARDINAL_HEADINGS, preview) if preview else None
        previous = self._proposal
        self._proposal = None
        if not path:
            return False
        heading, distance = path
        key = (self.goal, heading, math.copysign(1., arc))
        if previous is None or previous[0] != key or now-previous[1] > self.sensor_timeout:
            self._proposal = key, now
            return False
        self._preview_goal = (self.mission_state, self.goal)
        self._braking = self.recovery_scan_until, arc
        self.escaping = (now, heading, distance, self.pos)
        self._event(f"turn clearance: braking before {math.degrees(heading):.0f} deg slide")
        return True

    def _end(self, reason):
        if self._leaving:
            self._rear_request.reset()
            self.refusal.reset()
            self._leaving = False
        self._braking = self._proposal = self._preview_goal = None
        retry = (self.escaping is not None and self.mission_state in ("GOTO", "EXPLORE", "RETURN")
                 and reason in ("obstacle in remaining slide", "collision monitor veto",
                                "measured obstacle in remaining slide", "drop in remaining slide",
                                "mapped obstacle in remaining slide"))
        # A timed-out stroke with no translation is also a poor next
        # choice. Keep its original cooldown and the sole-exit fallback.
        if (retry or (self.escaping and reason == "timeout")) and self.odom_pose is not None:
            _, heading, _, start = self.escaping
            if math.dist(start, self.pos) < .05:
                self._failed_strokes = self._failed_strokes[-5:] + [
                    (time.monotonic(), tuple(start), self.odom_pose[2]+heading)]
        if self.escaping and self.odom_pose is not None and reason in (
                "distance reached", "timeout", "measured obstacle in remaining slide", "drop in remaining slide",
                "mapped obstacle in remaining slide", "obstacle in remaining slide"):
            _, heading, _, start = self.escaping
            self.last_slide = (time.monotonic(), self.goal, start, self.odom_pose[2] + heading)
            if reason == "distance reached" and math.dist(start, self.pos) >= .06:
                self._completed_slide = time.monotonic(), tuple(start)
        super()._end(reason)
        if retry:
            self.last_end -= max(0., min(self.cooldown, 2.)-.6)

    def _wheels(self, msg):
        stamp = msg.header.stamp
        self.lift.wheels(stamp.sec+stamp.nanosec*1.e-9, [w.wheel_rate for w in msg.wheels])
        self.quiet_until = time.monotonic()+.18 if self.lift.still else -math.inf

    def _review_status(self, phase):
        self.review_pub.publish(String(data=json.dumps({"arrival":self.arrival, "phase":phase})))

    def _face(self, msg):
        now = time.monotonic()
        confirmed = msg.face_confirmed and -.05 <= now-msg.face_stamp_ns*1.e-9 <= .5
        self.review.observe_face(now, msg.state, msg.inverted, msg.up_z, confirmed)
        if (not self.displaced and self.review.tilt_at == now and self.arrival
                and self.estopped and now < min(self.arrival_until, self.park_until)):
            self._review_lift(now)

    def _review_lift(self, now):
        if self.review.pending:
            return True
        if self.review.suspect(now, self.arrival, self.estopped and
                               now < min(self.arrival_until, self.park_until)):
            self._review_status("pending")
            return True
        return False

    def _relocated(self):
        self.displaced = True
        self.lift_pub.publish(Bool(data=True))
        super()._send(Twist(), recovery=True)
        self.get_logger().warning("Possible manual relocation, reset mapping before navigation")

    def _imu(self, msg):
        stamp = msg.header.stamp
        w = msg.angular_velocity
        if (not self.displaced and self.lift.update(stamp.sec+stamp.nanosec*1.e-9, w.x, w.y)
                and not self._review_lift(time.monotonic())):
            self._relocated()

    def _terrain(self, msg):
        value = json.loads(msg.data)
        if self.terrain_report is None or value['t'] > self.terrain_report['t']:
            self.terrain_report = value

    def _edges(self, msg):
        data = json.loads(msg.data)
        if isinstance(data, list):  # untyped v12 snapshots stay conservative
            data = {"edges": data, "risers": []}
        self.terrain_edges = np.asarray(data["edges"], float).reshape(-1, 2)
        self.risers = np.asarray(data["risers"], float).reshape(-1, 2)

    def _face_limit(self, local, twist, half, age):
        # A positive face cannot be crossed. Use the installed chassis and
        # wheel braking sweeps, including turning, at the current odometry.
        cfg = self.terrain_cfg
        factor = min(swept_limit(local, *twist, *half, cfg, age),
                     wheel_swept_limit(local, *twist, self.steer_wheels, cfg, age))
        speed = math.hypot(*twist[:2])
        if not speed or not factor:
            return factor
        u, v = twist[0]/speed, twist[1]/speed
        along, across = (local @ np.array([[u, -v], [v, u]])).T
        # Project the rectangle onto the commanded travel axes. A point
        # outside this strip can still be caught by the curved sweeps above.
        width = abs(v)*half[0] + abs(u)*half[1]
        length = abs(u)*half[0] + abs(v)*half[1]
        near = (along > 0.) & (abs(across) <= width + SWEEP_PADDING_M)
        if near.any():
            distance = float(np.min(along[near]))
            factor = min(factor, forward_limit("riser", distance, length, length, cfg, age)/speed)
        return factor

    def _terrain_command(self, msg):
        if self.displaced or self.odom_pose is None or time.monotonic() >= self.odom_until:
            return Twist()
        now = self.get_clock().now().nanoseconds*1.e-9
        twist = msg.linear.x, msg.linear.y, msg.angular.z
        half = self._monitor_half()
        cfg = self.terrain_cfg
        def cap(kind, distance, age):
            return forward_limit(kind, distance, half[0], half[0], cfg, age)
        factor = speed_scale(self.terrain_report, now, twist, cfg, cap, self.release_speed)
        if factor <= 0:
            return Twist()
        live = np.asarray(self.terrain_report['live'])
        is_face = self.terrain_report["kind"] == "riser"
        for edges, face, age in ((self.terrain_edges, False, 0.), (self.risers, True, 0.),
                                 (live, is_face, max(0., now-self.terrain_report["t"]))):
            if len(edges):
                local = self._points_in_base(edges)
                if face:
                    factor = min(factor, self._face_limit(local, twist, half, age))
                    continue
                radius = math.hypot(*half)
                factor = min(factor, drop_motion_limit(local, *twist, radius, cfg, 0.))
                # Re-evaluate the stand-off at the current pose, even if
                # the last image preceded the turn or the edge is now aft.
                speed = math.hypot(*twist[:2])
                if speed:
                    u, v = twist[0]/speed, twist[1]/speed
                    along, across = (local @ np.array([[u, -v], [v, u]])).T
                    near = (along > 0.) & (abs(across) <= radius)
                    if near.any():
                        distance = float(np.min(along[near]))
                        safe = forward_limit("drop", distance, radius, radius, cfg, 0.)
                        factor = min(factor, safe/speed)
        return scale_twist(msg, factor) if factor < 1. else msg

    def _guard_stalled(self, now):
        return (self._guard_last is not None and 0. <= now-self._guard_last < self.sensor_timeout
                and now-self._guard_since >= .6
                and self.mission_state in ("EXPLORE", "GOTO", "RETURN")
                and now >= max(self.near_home_until, self.final_request_until))

    def _send(self, msg, recovery=False):
        if not recovery and self._preempt_turn(msg):
            super()._send(Twist(), recovery=True)
            return
        if recovery and self.escaping and (msg.linear.x or msg.linear.y):
            began, heading, distance, start = self.escaping
            remaining = distance - math.dist(self.pos, start)
            now = time.monotonic()
            half = self._monitor_half()
            if self._preview_goal is not None and (not self.goal_active
                    or self._preview_goal != (self.mission_state, self.goal)
                    or now < max(self.near_home_until, self.final_request_until)):
                self._end("navigation target changed")
                return
            if self._braking is not None:
                scan, arc = self._braking
                if scan == self.recovery_scan_until or abs(self.odom_wz) >= .03 or self.odom_speed >= .01:
                    super()._send(Twist(), recovery=True)
                    return
                preview = turn_preview(self._recovery_points(now), self._shape()[2], arc,
                                       self.distance, self.margin)
                if not preview or preview(heading, remaining) is None:
                    self._end("turn clearance changed during braking")
                    return
                self._braking = None
                self._event(f"turn clearance: sliding {remaining:.2f} m toward {math.degrees(heading):.0f} deg")
            if not self._unvetoed(heading) or now >= self.recovery_scan_until:
                self._end("monitor veto or expired scan")
                return
            grid, mapped, margin = self._recovery_costmap(now, remaining)
            if (self._leaving or self._preview_goal is not None) and grid is None:
                self._end("turn clearance map unavailable")
                return
            measured, room = self._slide_limits(self._recovery_points(now), mapped, heading, margin, remaining)
            room = min(room, self._departure_room(now, heading, remaining))
            drop = drop_free_distance(self._points_in_base(self.drop_points), heading,
                                      math.hypot(*half), remaining)
            allowed = shorter_slide(remaining, room, measured, drop)
            if not allowed:
                # Report the binding limit, not just the first reduced one.
                limits = {"drop": drop, "measured obstacle": measured, "mapped obstacle": room}
                reason = min(limits, key=limits.get)
                self._end(reason + " in remaining slide")
                self.get_logger().info(f"slide limits (m): {limits}, remaining={remaining:.3f}")
                return
            if allowed < remaining:
                self.escaping = (began, heading, distance - remaining + allowed, start)
            if allowed < .03:
                msg.linear.x *= .5
                msg.linear.y *= .5
            msg, reason = self._apply_floor_policy(msg, now)
            if reason:
                self._end(reason)
                return
        terrain_cmd = self._terrain_command(msg)
        super()._send(terrain_cmd, recovery=recovery)
        # Distinguish a rejected movement from an intentional stop or a
        # missing terrain observation. Never accelerate a stale-data retry.
        if (not recovery and not self.forwarding_motion
                and (math.hypot(terrain_cmd.linear.x, terrain_cmd.linear.y) >= .02
                     or abs(terrain_cmd.angular.z) >= .1)):
            now = time.monotonic()
            if self._guard_last is None or now-self._guard_last >= self.sensor_timeout:
                self._guard_since = now
            self._guard_last = now
        else:
            self._guard_since = self._guard_last = None
        # Observe the real output after publishing. Do not replay a stateful
        # guard or emit escape events that would alter the mission timers.
        if not self.forwarding_motion and (msg.linear.x or msg.linear.y or msg.angular.z):
            now = time.monotonic()
            if now - self._last_hold_log >= 1.:
                self._last_hold_log = now
                stage = ("depth/wheel/drop guard" if terrain_cmd.linear.x or terrain_cmd.linear.y
                         or terrain_cmd.angular.z else "terrain/pose")
                report = self.terrain_report or {}
                self.get_logger().info(
                    f"motion held at {stage}: recovery={recovery}, "
                    f"request=({msg.linear.x:.3f},{msg.linear.y:.3f},{msg.angular.z:.3f}), "
                    f"terrain={report.get('kind')} stamp={report.get('t')}, "
                    f"edges={len(self.terrain_edges)} risers={len(self.risers)} "
                    f"displaced={self.displaced} odom_fresh={now < self.odom_until}")


if __name__ == "__main__":
    if Path(sys.argv[1]).name != "escape":
        raise RuntimeError("unexpected selector executable")
    sys.argv.pop(1)
    rclpy.init()
    node = FieldEscape()
    node.get_logger().info("Long-run recovery active (2998556), installed vehicle I/O")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # Humble can interrupt take_message during launch SIGINT teardown.
        # Never swallow a live subscription or control failure.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
