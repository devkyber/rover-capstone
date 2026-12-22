"""Mission tree leaves and their per-mission state transitions."""
import math
import time
from dataclasses import replace
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from rover_core.swerve import Twist2D

from .exploration_localization import (RETREAT_MIN_M, RETREAT_MAX_M, RETREAT_TIMEOUT_S,
                                       known_free_fraction, prefer_mapped)
from .explore_budget import (GainWindow, ReturnRoutes, TravelledReturn, attempted_frontiers,
                             remember_attempt, travel_budget, trip_costs)
from .alternate_viewpoint import alternatives, still_visible_goal
from .frontier import choose, connected_free, find_frontiers, interior_viewpoints
from .frontier_gain import remaining_gain_m2
from .frontier_tour import ClusterTour, observed_footprints
from .localization_health import REPORT_TIMEOUT_S
from .mission_recovery import RetraceAlternatives
from .mission_state import ACTIVE, PRECISION_MISSIONS
from .mission_tree import MissionTree
from .final_approach import ApproachConfig, pose_error


POINT_MISSIONS = ("GOTO", "PATROL", "RETURN")
WAYPOINT_ATTEMPTS = 3
HOME_BREADCRUMB_RADIUS_M = .08


def _retire_reobservation(mission):
    for key in ("staging", "frontier_reobservation"):
        staging = (mission or {}).get(key)
        if staging:
            staging["active"] = False


class MissionPolicy:
    last_target = None
    FRONTIER_BLOCKAGE_GRACE_S = 3.

    def _create_mission_tree(self, xml, library):
        conditions = {
            "IsCommand": lambda: self.bt.event == "command",
            "IsDriveReport": lambda: self.bt.event == "drive",
            "IsEstopReport": lambda: self.bt.event == "estop",
            "IsPrecisionTick": lambda: self.bt.event == "precision",
            "IsMissionTick": lambda: self.bt.event == "tick",
            "IsActive": lambda: self.state in ACTIVE,
            "IsPaused": lambda: self.state == "PAUSED",
            "IsPatrol": lambda: self.state == "PATROL",
            "HasRetrace": lambda: self.retrace is not None,
            "ShouldStartRetrace": lambda: self.retrace is None and self.state in ACTIVE
            and self.bt.flip_action == "retrace",
            "CanRunRetrace": lambda: self.state == "RETURN" and not self.bt.resume_pending,
            "RetraceSucceeded": lambda: self.bt.retrace_status == GoalStatus.STATUS_SUCCEEDED,
            "MissingBreadcrumbPath": lambda: self.retrace["cursor"] < 0,
            "RetraceRetriesExhausted": lambda: self._retrace_variant() is None,
            "UseExplorationHealth": lambda: self.state == "EXPLORE" and not self.bt.flip_context,
            "CancelForLocalization": lambda: self.bt.localization_action == "cancel",
            "ConsumeForLocalization": lambda: self.bt.localization_action == "consume",
            "CanTryRetreat": lambda: self.bt.localization_action == "try_retreat",
            "IsRetreating": lambda: self.bt.localization_action == "returning",
            "CanRecoverNavigation": lambda: not self.bt.recovering and self.state in ACTIVE,
            "IsPrecisionMission": lambda: self.state in PRECISION_MISSIONS,
            "CheckActiveProgress": lambda: self.state in ACTIVE and not (self.bt.recovering or self.bt.final)
            and self.result is None,
            "CanExplore": lambda: self.state == "EXPLORE" and not self.bt.recovering,
            "CanRunWaypoints": lambda: self.state in POINT_MISSIONS and not (self.bt.recovering or self.bt.final),
            "HasMapPose": lambda: self.bt.pose is not None,
            "NoTerminalResult": lambda: self.result is None,
            "FrontierSucceeded": lambda: self.bt.frontier_status == GoalStatus.STATUS_SUCCEEDED,
            "WaypointSucceeded": lambda: self.bt.waypoint_status == GoalStatus.STATUS_SUCCEEDED,
            "WaypointRetriesExhausted": lambda: self.mission["fails"] >= WAYPOINT_ATTEMPTS,
            "ReachedEndOfWaypoints": lambda: self.state in POINT_MISSIONS
            and self.mission["index"] >= len(self.mission["points"]),
            "PatrolReachedNone": lambda: self.state == "PATROL" and not self.mission.get("reached_in_loop"),
            "PatrolLoops": lambda: self.state == "PATROL" and bool(self.mission.get("loop")),
            "NeedsWaypoint": lambda: self.state in POINT_MISSIONS and self.goal is None,
        }
        for name, action in {
            "IsCancel": "cancel", "IsSaveMap": "save_map", "IsPause": "pause", "IsResume": "resume",
            "IsHome": "home", "IsExploreCommand": "explore", "IsPatrolCommand": "patrol", "IsGotoCommand": "goto",
        }.items():
            conditions[name] = lambda action=action: self.bt.command["action"] == action
        actions = {
            "CancelMission": self._cancel_mission,
            "SaveMap": lambda: self._save_map(str(self.bt.command.get("name") or "map")),
            "PauseMission": self._pause_operator,
            "ResumeMission": self._resume_operator,
            "ReturnHome": lambda: self._go_home("operator request"),
            "StartExplore": lambda: self._start("EXPLORE", {}, "explore: map until no frontier is left, then return home"),
            "StartPatrol": self._start_patrol,
            "StartGoto": self._start_goto,
            "CheckDriveReport": self._check_drive_report,
            "PauseForEstop": lambda: self._pause_motion("operator E-STOP", cause="estop"),
            "DriveFinalApproach": self._drive_final_approach,
            "CheckDriveAvailability": self._check_drive_availability,
            "RefreshMapPose": self._refresh_map_pose,
            "CheckBatteryReturn": lambda: self._check_battery(),
            "ObserveFlipLocalization": self._observe_flip_localization,
            "BeginRetraceHome": self._begin_retrace_home,
            "ResumeAfterRetrace": self._resume_after_retrace,
            "PrepareBreadcrumbPath": self._prepare_breadcrumb_path,
            "CheckRetraceProgress": self._check_retrace_progress,
            "TakeRetraceResult": self._take_retrace_result,
            "CompleteRetrace": self._complete_retrace,
            "RecordRetraceFailure": self._record_retrace_failure,
            "FailMissingBreadcrumbs": lambda: self._fail_retrace("retrace home unavailable: no driven path from home"),
            "FailBlockedRetrace": lambda: self._fail_retrace(
                "retrace home: driven path and its lateral, back-off and older-breadcrumb alternatives failed here"),
            "FollowDrivenPath": self._follow_breadcrumbs,
            "AssessExplorationHealth": self._assess_exploration_health,
            "RequestNavCancel": lambda: self._request_navigation_cancel(),
            "DrainLocalizationGoal": self._drain_localization_goal,
            "SendLocalizationRetreat": lambda: self._try_localization_retreat(self.bt.pose),
            "ReportLocalizationRetreat": self._report_localization_retreat,
            "ConfirmLandingReference": self._confirm_landing_reference,
            "RecoverNavigation": self._recover_navigation_leaf,
            "AdvanceFinalApproach": self._final_approach_leaf,
            "CheckStall": lambda: self._check_stall(),
            "CheckFrontierProgress": lambda: self._check_explore_goal(),
            "PrepareFrontierSearch": self._prepare_frontier_search,
            "TakeFrontierResult": self._take_frontier_result,
            "RecordFrontierReached": self._frontier_reached,
            "RetryFrontierEarlyAbort": self._retry_frontier_early_abort,
            "RecordFrontierFailure": self._frontier_failed,
            "SelectFrontier": lambda: self._run_explore(),
            "ReportMissingMapPose": self._report_missing_map_pose,
            "TakeWaypointResult": self._take_waypoint_result,
            "RecordWaypointReached": self._waypoint_reached,
            "RetryEarlyAbort": self._retry_early_abort,
            "RecordWaypointFailure": self._waypoint_failed,
            "FailPointMission": self._fail_point_mission,
            "SkipWaypoint": self._skip_waypoint,
            "FailPatrol": self._fail_patrol,
            "RestartPatrol": self._restart_patrol,
            "CompletePointMission": self._complete_point_mission,
            "SendWaypoint": self._send_waypoint,
            "PublishMissionStatus": self._publish_mission_status,
        }

        def run_leaf(node_id, name):
            if node_id in conditions:
                return conditions[node_id]()
            self.bt_node = name
            try:
                return actions[node_id]() is not False
            finally:
                self.bt_node = None

        return MissionTree(xml, library, conditions, actions, run_leaf)

    def _run_tree(self, event, command=None):
        # The single-threaded ROS executor serializes timer and subscription ticks.
        self.bt = SimpleNamespace(event=event, command=command, now=time.monotonic(),
                                  recovering=False, final=False)
        try:
            if not self.mission_tree.tick():
                raise RuntimeError(f"Mission tree did not handle {event}")
        finally:
            self.bt = None

    def _check_drive_availability(self):
        now = self.bt.now
        if now >= self.drive_until:
            self._pause_motion("drive unavailable")
        elif (self.state == "PAUSED"
              and self.auto_resume.due(now, True, self.estop or self.drive_estop)
              and self._resume("drive ready again: mission resumed")):
            self.auto_resume.resumed(now)
            self.decide("resume", "drive ready again")

    def _check_drive_report(self):
        if self.battery_critical:
            text = "battery critical, autonomy cut off: drive to a charger by teleop"
            if self.state == "PAUSED" and self.auto_resume.cause in ("drive", "drive_manual"):
                self.auto_resume.paused("battery")
                self.detail = text + ": mission paused, press RESUME after charging"
                self.event(self.detail)
            self._pause_motion(text, cause="battery")
        elif self.bt.now >= self.drive_until:
            self._pause_motion("drive E-STOP" if self.drive_estop else "drive unavailable",
                               cause="estop" if self.drive_estop else "drive")

    def _refresh_map_pose(self):
        self.bt.pose = pose = self._lookup_pose()
        if pose is not None:
            self.pose = pose
            if self.home is None:
                self.home = pose
                self.event(f"home set at ({pose[0]:.2f}, {pose[1]:.2f})")

    def _cancel_mission(self):
        self._cancel_goal()
        self.retrace = None
        self.state, self.mission, self.goal = "IDLE", None, None
        self.auto_resume.clear()
        self.detail = "cancelled by the operator"
        self.event("mission cancelled")
        self.decide("cancel", "operator")

    def _pause_operator(self):
        self.paused_from = self.state
        self.auto_resume.paused("operator")
        self._cancel_goal()
        self.state = "PAUSED"
        self.detail = "paused by the operator"
        self.event("mission paused")
        self.decide("pause", "operator")

    def _resume_operator(self):
        if self._resume("mission resumed"):
            self.auto_resume.clear()
            self.decide("resume", "operator")

    def _start_patrol(self):
        command = self.bt.command
        points = [[x, y, None] for x, y in command["points"]]
        loop = bool(command.get("loop", True))
        self._start("PATROL", {"points": points, "loop": loop},
                    f"patrol {len(points)} waypoints" + (" (loop)" if loop else ""))

    def _start_goto(self):
        command = self.bt.command
        x, y = command["x"], command["y"]
        self._start("GOTO", {"points": [[x, y, command.get("yaw")]], "loop": False}, f"go to ({x:.2f}, {y:.2f})")

    def _recover_navigation_leaf(self):
        self.bt.recovering = self._recover_navigation()

    def _final_approach_leaf(self):
        self.bt.final = self._advance_final_approach(self.bt.pose, self.bt.now, self.bt.recovering)

    def _report_missing_map_pose(self):
        self.detail = "explore: awaiting map pose for the next decision"

    def _publish_mission_status(self):
        self._publish_localization_speed()
        self._publish_status()
        self._checkpoint()

    def _settled_arrival(self, pose, target, stamp, fresh, memory):
        """True: arrived; None: settling; False: unconfirmed/outside tolerances.

        Map missions and odometry HOME use the same tolerances in their own
        frames. Advancing observations are required; stale/repeated TF cannot
        manufacture the settle interval.
        """
        cfg = self.final_controller.config if self.final_controller else ApproachConfig()
        if (not fresh or pose is None or not all(map(math.isfinite, pose))
                or not all(math.isfinite(v) for v in target if v is not None)):
            memory.clear()
            return False
        yaw = target[2] if target[2] is not None else (pose[2] if pose else 0.)
        error = pose_error(pose, (*target[:2], yaw))
        xy_tolerance = min(cfg.xy_tolerance_m, cfg.home_xy_tolerance_m) if self.state == "RETURN" else cfg.xy_tolerance_m
        if (math.hypot(*error[:2]) > xy_tolerance
                or abs(error[2]) > math.radians(cfg.yaw_tolerance_deg)):
            memory.clear()
            return False
        last = memory.get("last")
        if last is not None and not 0 <= stamp - last <= self.navigation_recovery.max_age:
            memory.clear()
        memory.setdefault("since", stamp)
        memory["last"] = stamp
        return True if stamp - memory["since"] >= round(cfg.settle_s * 1e9) else None

    def _take_waypoint_result(self):
        completed_goal = self.goal
        status = self._take_result()
        if status is None:
            return False
        staging = self.mission.get("staging")
        if staging and staging["active"]:
            staging["active"] = False
            self.event("reobservation move finished: retrying the requested waypoint"
                       if status == GoalStatus.STATUS_SUCCEEDED else
                       "reobservation move failed: retrying the requested waypoint")
            return False
        if status == GoalStatus.STATUS_SUCCEEDED and self.state in PRECISION_MISSIONS:
            target = self.mission["points"][self.mission["index"]]
            pose = self.bt.pose
            # Nav2's endpoint allowance is a planning tolerance, not arrival.
            # Check the ORIGINAL waypoint, even after intermediate/refinement legs.
            arrival = self._settled_arrival(pose, target, self.pose_stamp_ns, self._fresh_final_pose(pose),
                                            self.mission.setdefault("arrival", {}))
            if arrival is False:
                status = GoalStatus.STATUS_ABORTED
                self.event("Nav2 success outside fresh mission arrival tolerances: replanning")
            elif arrival is None:
                self.goal = completed_goal
                self.result = (self.goal_seq, status, self.result_time)
                return False
        self.bt.waypoint_status = status
        return True

    def _waypoint_reached(self):
        mission = self.mission
        self.goals_reached += 1
        self.event(f"reached waypoint {mission['index'] + 1}/{len(mission['points'])}")
        mission["index"] += 1
        mission["fails"] = 0
        mission.pop("staging", None)
        mission.pop("arrival", None)
        mission.pop("dispatch_wait", None)
        mission["reached_in_loop"] = mission.get("reached_in_loop", 0) + 1
        self.goal_retry.reset()

    def _retry_early_abort(self):
        if self.goal_retry.failed(self.goal_sent_at, self.result_time):
            return False
        index, status = self.mission["index"], self.bt.waypoint_status
        self.event(f"waypoint {index + 1}: Nav2 aborted at once (status {status}), "
                   "not counted, retrying after a back-off")
        self.decide("retry", "immediate Nav2 abort", inputs={"index": index, "status": status})
        return True

    def _waypoint_failed(self):
        mission, status = self.mission, self.bt.waypoint_status
        self.goals_failed += 1
        mission["fails"] = attempts = mission.get("fails", 0) + 1
        self.event(f"waypoint {mission['index'] + 1} failed (status {status}), try {attempts}")
        if attempts < WAYPOINT_ATTEMPTS:
            self.decide("retry", "waypoint failed", inputs={"index": mission["index"], "status": status,
                                                            "attempts": attempts})

    def _fail_point_mission(self, reason=None):
        if self.state == "RETURN" and self.breadcrumbs.points:
            self._begin_retrace_home(reason or "map-based home failed")
            if reason is not None and self._prepare_breadcrumb_path() and self.retrace["cursor"] >= 0:
                self._follow_breadcrumbs()
            return
        what = "home" if self.state == "RETURN" else "the goal"
        self.state, self.mission, self.goal = "FAILED", None, None
        self.detail = (f"could not reach {what}: {reason}" if reason else
                       f"could not reach {what} after {WAYPOINT_ATTEMPTS} tries: drive manually or send a new goal")
        self.event(self.detail)
        self.decide("fail", reason or f"goal failed {WAYPOINT_ATTEMPTS} times")

    def _skip_waypoint(self):
        mission = self.mission
        self.decide("skip", f"waypoint failed {WAYPOINT_ATTEMPTS} times", inputs={"index": mission["index"]})
        mission["skipped_in_loop"] = mission.get("skipped_in_loop", 0) + 1
        self.goal_retry.reset()
        mission["index"] += 1
        mission["fails"] = 0
        mission.pop("staging", None)

    def _fail_patrol(self):
        self.state, self.mission, self.goal = "FAILED", None, None
        self.detail = "patrol failed: no waypoint reached in a whole loop"
        self.event(self.detail)
        self.decide("fail", self.detail)

    def _restart_patrol(self):
        self.mission["index"] = self.mission["reached_in_loop"] = 0

    def _complete_point_mission(self):
        done = self.state
        self.state, self.mission = "DONE", None
        self.detail = {"RETURN": "home reached", "GOTO": "goal reached"}.get(done, "patrol finished")
        if self.battery_rtb:
            self.detail = "home reached on low battery: charge before the next mission"
        self.event(self.detail)
        self.decide("done", self.detail)

    def _send_waypoint(self):
        if self.retrace is not None:
            return  # The waypoint result just changed the route to odometry.
        mission = self.mission
        x, y, yaw = target = mission["points"][mission["index"]]
        if self._try_reobservation(target):
            return
        if self._send(x, y, yaw):
            self.final_phase = "nav"
            self.detail = (f"{self.state.lower()}: waypoint {mission['index'] + 1}/{len(mission['points'])}"
                           f" ({x:.2f}, {y:.2f})")
        else:
            # An intermediate can finish at the edge of today's map. Look
            # from reachable floor now, rather than waiting out the stall timer.
            self._try_reobservation(target, dispatch_blocked=True)

    def _try_reobservation(self, target, *, dispatch_blocked=False):
        attempts = self.mission.get("fails", 0)
        if ((not attempts and not dispatch_blocked) or not self.retreat_tree
                or self.map is None or self.bt.pose is None):
            return False
        if self.pending_actions:
            return False
        staging = self.mission.setdefault("staging", {"retry": 0, "tried": [], "active": False})
        if staging["retry"] == attempts and not dispatch_blocked:
            return False
        grid, resolution, origin = self._grid()
        stage = self.navigation_obstacles.reobservation_pose(
            self.map, grid, resolution, origin, self.frontier_clearance, self.frontier_footprint_radius,
            self.get_clock().now().nanoseconds, self.bt.pose, target, staging["tried"])
        if stage is None:
            staging["retry"] = attempts
            if (dispatch_blocked and getattr(self, "dispatch_exhausted", False)
                    and self.state in ("GOTO", "RETURN")
                    and self._fresh_final_pose(self.bt.pose)
                    and self.navigation_obstacles.reobservation_ready(
                        self.map, grid, resolution, origin, self.get_clock().now().nanoseconds)):
                # A fresh, exhausted search is conclusive; waiting for the
                # motion stall timeout cannot reveal another standing pose.
                self.goals_failed += 1
                self._fail_point_mission("checked map approaches and reobservation viewpoints exhausted")
                return True
            return False
        # The navigation action may still be unavailable. Recheck the fresh
        # grid when it can accept this leg.
        if not self._send(*stage, behavior_tree=self.retreat_tree):
            return True
        staging.update(retry=attempts, active=True)
        staging["tried"].append(stage[:2])
        self.final_phase = "normal"
        self.detail = f"reobserving from ({stage[0]:.2f}, {stage[1]:.2f}) before waypoint retry"
        self.event(self.detail)
        self.decide("reobserve", "waypoint retry from observed floor", goal=stage,
                    inputs={"waypoint": target, "attempts": attempts})
        return True

    def _pause_motion(self, reason, cause="drive"):
        if self.state in ACTIVE:
            self.paused_from = self.state
            self.auto_resume.paused(cause)
            self._cancel_goal()
            self.state = "PAUSED"
            self.detail = reason + ": mission paused, press RESUME when the drive is ready"
            self.event(self.detail)
            self.decide("stop", reason)

    def _can_start(self):
        if getattr(self, "battery_critical", False):
            self.detail = "battery critical: charge or swap the pack before starting or resuming"
            self.event(self.detail)
            return False
        if self.estop or time.monotonic() >= self.drive_until:
            self.detail = "release E-STOP and wait for a ready drive before starting or resuming"
            self.event(self.detail)
            return False
        return True

    def _resume(self, text):
        if not self._can_start():
            return False
        self.state = self.paused_from or "IDLE"
        MissionPolicy._select_final_config(self, self.state == "RETURN")
        self.goal = None            # resend on the next tick
        _retire_reobservation(self.mission)
        self.gain_history = GainWindow()
        self.unpriced_route = None
        self.return_trail = TravelledReturn()
        self.event(f"{text} ({self.state})")
        return True

    def _start(self, state, mission, text):
        if not self._can_start():
            return
        self._cancel_goal()
        MissionPolicy._select_final_config(self, state == "RETURN")
        self.retrace = None
        self.final_phase = "nav"
        self.state, self.mission, self.goal = state, dict(mission, index=0), None
        self.auto_resume.clear()
        self.goal_retry.reset()                  # each mission leg gets its own grace window
        self.return_budget = {}
        if state == "EXPLORE":
            self.blacklist, self.frontier_visits, self.reached = [], [], []
            self.used_alternates = {}
            self.active_alternate = self.alternate_cache_key = None
            self.gain_history = GainWindow()
            self.return_trail = TravelledReturn()
            self.unpriced_route = self.last_target = None
            self.no_frontier_ticks = 0
            self.localization.phase = "frontier"
            self.localization.remember(None)
        self.started = time.monotonic()
        self.battery_rtb = False if state != "RETURN" else self.battery_rtb
        self.detail = text
        self.event(text)
        self.decide("start", text, inputs=mission)

    def _go_home(self, reason, inputs=None):
        if not self._can_start():
            return False
        if getattr(self, "retrace", None) is not None and self.state == "RETURN":
            self.retrace["resume"] = None
            self.decide("go", f"return home: {reason}", goal=self.home, inputs=inputs)
            return True
        if self.home is None:
            self.detail = "home unknown (no map pose yet)"
            return False
        MissionPolicy._select_final_config(self, True)
        hx, hy, hyaw = self.home
        self._cancel_goal()
        self.retrace = None
        self.final_phase = "nav"
        self.state, self.mission, self.goal = "RETURN", {"points": [[hx, hy, hyaw]], "loop": False, "index": 0}, None
        self.goal_retry.reset()                  # home is a new leg: fresh grace window
        self.detail = f"returning home: {reason}"
        self.event(self.detail)
        self.decide("go", f"return home: {reason}", goal=self.home, inputs=inputs)
        return True

    def _select_final_config(self, home):
        controller = getattr(self, "final_controller", None)
        if controller is not None:
            point = getattr(self, "final_point_config", None) or controller.config
            self.final_point_config = point
            controller.config = (replace(point, xy_tolerance_m=min(point.xy_tolerance_m, point.home_xy_tolerance_m))
                                 if home else point)

    def _send(self, x, y, yaw, *, behavior_tree=""):
        self.dispatch_exhausted = False
        now = time.monotonic()
        if self.state not in ACTIVE:
            return False
        if self.flip_wait.waiting(now, self.pose_stamp_ns):
            self.detail = "waiting for post-flip localization"
            return False
        if not self.nav.server_is_ready():
            self.detail = "waiting for Nav2 (navigate_to_pose)"
            return False
        if self.pending_actions:
            return False
        if not self.goal_retry.ready(now):
            self.detail = "Nav2 aborted the last goal at once: waiting before the next one"
            return False
        return self._send_nav_goal(x, y, yaw, behavior_tree=behavior_tree)

    def _recover_navigation(self):
        """Keep the same leg through a sensor outage, including its retry count."""
        recovery = self.navigation_recovery
        if self.goal is None or recovery.scan_stamp is None:
            return False
        stamp, correction = self._map_correction()
        ready = recovery.update(self.get_clock().now().nanoseconds, self.pose_stamp_ns, stamp, correction)
        if not recovery.interrupted:
            return False
        self.detail = "navigation interrupted: waiting for fresh scans and a consistent map pose"
        if self.state in PRECISION_MISSIONS and self.final_phase in ("handoff", "pose", "fallback"):
            return not ready  # the handoff owns cancellation and any reissue
        if not ready:
            return True
        if self.result is None:
            # Wait for the terminal result before sending a goal to the
            # same action server. Preemption can keep the old Nav2 BT alive.
            self._request_navigation_cancel()
            return True
        if self.result[1] == GoalStatus.STATUS_SUCCEEDED:
            return False
        staging = (self.mission or {}).get("staging")
        tree = self.retreat_tree if staging and staging["active"] else ""
        if self._send(*(getattr(self, "nav_destination", None) or self.goal), behavior_tree=tree):
            self.detail = "navigation recovered: reissued the interrupted goal"
            self.event(self.detail)
            self.decide("recover", "scan and map pose recovered", goal=self.goal)
        return True

    def _advance_final_approach(self, pose, now, recovering):
        """Select precision before cancelling Nav2; retain UUID ownership until terminal.

        The command selector gives fresh precision input priority over Nav2,
        including Nav2's cancellation zero. No new action overlaps this UUID.
        """
        if (self.final_controller is None or self.goal is None or self.final_phase == "normal"
                or getattr(self, "nav_intermediate", False)):
            return False
        if self.final_phase == "pose":
            return True
        if self.final_phase == "fallback":
            if not recovering and self._send(*self.goal):
                self.final_phase = "arrival"
                self.detail = "Nav2 driving to the mission arrival tolerance"
                self.decide("recover", "final approach handed back to Nav2", goal=self.goal)
            return True
        cfg = self.final_controller.config
        fresh = (self._final_observation()[2] if self.retrace is not None else self._fresh_final_pose(pose))
        near = (not recovering and fresh
                and math.dist(pose[:2], self.goal[:2]) <= cfg.radius_m)
        status = self.result[1] if self.result is not None else None
        if self.final_phase in ("nav", "arrival"):
            # After fallback let Nav2 drive until both mission tolerances are
            # met, then use the same terminal-action and settle handshake.
            if (not near or (status is not None and status != GoalStatus.STATUS_SUCCEEDED)
                    or (status is None and self.goal_handle is None)
                    or (self.final_phase == "arrival"
                        and not self.final_controller.within_tolerance(pose, self.goal))):
                return False
            self.final_deadline = now + cfg.timeout_s
            if status is None:
                self.final_phase = "handoff"
                self.final_controller.reset()
                self.final_timer.reset()
                self._drive_final_approach()
                self._request_navigation_cancel()
                self.decide("handoff", "precision selected before Nav2 cancellation", goal=self.goal)
                return True
        elif status is None:
            # Precision keeps driving while this UUID's cancellation settles.
            return now < self.final_deadline
        if status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED):
            if self.final_phase == "handoff":
                self._stop_final_approach("normal")
            else:
                self.final_phase = "normal"
            return False
        if not near or now >= self.final_deadline:
            phase = "normal" if status == GoalStatus.STATUS_SUCCEEDED else "fallback"
            if self.final_phase == "handoff":
                self._stop_final_approach(phase)
            else:
                self.final_phase = phase
            if self.final_phase == "fallback":
                self.result = None
            return self.final_phase == "fallback"
        self.result = None
        prepared = self.final_phase == "handoff"
        self.final_phase = "pose"
        if not prepared:
            self.final_controller.reset()
            self.final_timer.reset()
        self._drive_final_approach()
        self.detail = "precise final approach"
        self.event(self.detail)
        self.decide("handoff", self.detail, goal=self.goal)
        return True

    def _final_observation(self):
        """Select the mission's frame once for handover, control and arrival."""
        route = getattr(self, "retrace", None)
        if route is not None:
            # Retrace exists because map localization is unavailable. Its
            # final correction must use continuous odometry, including yaw.
            clock = self.get_clock().now()
            poses = self._breadcrumb_poses(clock, None, False)
            stamp, pose = poses[:2] if poses is not None else (0, None)
            scan = self.navigation_recovery.scan_stamp
            fresh = (pose is not None and all(map(math.isfinite, pose))
                     and 0 <= clock.nanoseconds - stamp <= self.navigation_recovery.max_age
                     and scan is not None and 0 <= clock.nanoseconds - scan <= self.navigation_recovery.max_age)
            target, memory = self.breadcrumbs.points[0].odom, route.setdefault("arrival", {})
        else:
            pose = self._lookup_pose(timeout=0.0)
            stamp = self.pose_stamp_ns
            fresh = (self._fresh_final_pose(pose)
                     and not (self.navigation_recovery.interrupted and not self.navigation_recovery.confirmed))
            target = self.mission["points"][self.mission["index"]]
            memory = self.mission.setdefault("arrival", {})
        return pose, stamp, fresh, target, memory

    def _drive_final_approach(self):
        if (self.state not in PRECISION_MISSIONS or self.goal is None or self.final_controller is None
                or self.final_phase not in ("nav", "arrival", "handoff", "pose")
                or getattr(self, "nav_intermediate", False)
                or (self.retrace is not None and self.retrace.get("cursor") is None)):
            return
        now = time.monotonic()
        pose, stamp, fresh, target, memory = self._final_observation()
        if (self.final_phase in ("nav", "arrival")
                or (self.final_phase == "handoff" and self.result is not None)):
            self._advance_final_approach(pose, now, not fresh)
            return
        route = self.retrace
        if not self._can_start() or now >= self.final_deadline:
            self._stop_final_approach("normal" if route is not None else "fallback")
            if route is not None:
                self.result = (self.goal_seq, GoalStatus.STATUS_ABORTED, now)
            self.event("precise final approach unavailable or timed out")
            return
        was_settling = self.final_controller.settled_since is not None
        if not fresh:
            self.final_controller.reset()
            memory.clear()
            self._publish_final_twist(Twist2D())
            if was_settling:
                self._publish_status()
            return
        if math.dist(pose[:2], self.goal[:2]) > self.final_controller.config.radius_m:
            self._stop_final_approach("normal" if route is not None else "fallback")
            if route is not None:
                self.result = (self.goal_seq, GoalStatus.STATUS_ABORTED, now)
            self.event("pose left the final approach region: returning control to Nav2")
            return
        arrival = self._settled_arrival(pose, target, stamp, True, memory)
        twist, settled = self.final_controller.step(pose, self.goal, stamp * 1e-9)
        if settled and arrival is True and not self.pending_actions:
            self._stop_final_approach("normal")
            self.result = (self.goal_seq, GoalStatus.STATUS_SUCCEEDED, now)
            self.event("precise goal tolerances met")
        else:
            self._publish_final_twist(twist)
            if was_settling != (self.final_controller.settled_since is not None):
                self._publish_status()

    def _assess_exploration_health(self):
        pose, now = self.bt.pose, self.bt.now
        stamp = self.get_clock().now()
        policy = self.localization
        state, observed = policy.status(stamp.nanoseconds * 1e-9)
        self.localization_state = state
        fresh_pose = (pose is not None and self.pose_stamp_ns is not None
                      and 0 <= stamp.nanoseconds - self.pose_stamp_ns <= self.navigation_recovery.max_age)
        if (state == "ok" and fresh_pose and self.map is not None and policy.phase == "frontier"):
            grid, res, origin = self._grid()
            fits = known_free_fraction(grid, res, origin, pose[:2], self.frontier_footprint_radius) == 1.
            policy.remember(pose if fits else None)
        else:
            policy.remember(None)

        old_phase = policy.phase
        timed_out = (old_phase == "retreat" and self.goal_sent_at is not None
                     and now - self.goal_sent_at >= RETREAT_TIMEOUT_S)
        self.bt.localization_action = action = policy.step(
            state, fresh_pose and observed == "ok" and not timed_out, self.goal is not None, self.result is not None)
        if action == "explore":
            return False
        if old_phase == "frontier":
            self.event("localization lost: suspending frontier exploration")
            self.decide("recover", "localization lost", goal=self.goal)
        self.frontiers = []
        self.no_frontier_ticks = 0
        self.detail = "explore: waiting for reliable localization"
        self.bt.recovering = True
        return True

    def _drain_localization_goal(self):
        self._take_result()
        self.active_alternate = None
        self.goal_retry.reset()

    def _report_localization_retreat(self):
        self.detail = "explore: returning toward last known-good pose"

    def _try_localization_retreat(self, pose):
        policy = self.localization
        anchor = policy.anchor
        if (not self.retreat_tree or self.map is None or anchor is None
                or not RETREAT_MIN_M <= math.dist(pose[:2], anchor[:2]) <= RETREAT_MAX_M):
            policy.phase = "wait"
            return
        grid, res, origin = self._grid()
        if not all(known_free_fraction(grid, res, origin, xy, self.frontier_footprint_radius) == 1.
                   for xy in (pose[:2], anchor[:2])):
            policy.phase = "wait"
            return
        if self._send(*anchor, behavior_tree=self.retreat_tree):
            policy.phase = "retreat"
            self.detail = "explore: returning toward last known-good pose"
            self.decide("go", "localization retreat", goal=self.goal)

    def _observe_flip_localization(self):
        clock = self.get_clock().now()
        inverted = self.inverted_since is not None
        turning = self.flip_wait.landing.unsettled
        self.bt.flip_context = inverted or turning or self.bt.now < self.flip_wait.deadline
        inverted_ok, reason = False, "inverted_health_missing"
        if inverted and self.inverted_health is not None:
            stamp, report = self.inverted_health
            if (0 <= clock.nanoseconds * 1e-9 - stamp <= REPORT_TIMEOUT_S
                    and isinstance(report, dict) and report.get("landing_stamp_ns") == self.inverted_since):
                inverted_ok, reason = report.get("state") == "ok", report.get("reason") or reason
                if (self.rejected_native_landing == self.inverted_since
                        and reason in ("inverted_slam_fit", "inverted_still_near_fit")):
                    inverted_ok, reason = False, "inverted_native_pose_rejected"
        healthy = (inverted_ok if inverted else
                   not turning and self.localization.status(clock.nanoseconds * 1e-9) == ("ok", "ok"))
        if getattr(self, "home_unconfirmed", False):
            healthy, reason = False, "restart_map_fit_unconfirmed"
        if inverted or turning:
            self.localization_state = "ok" if inverted_ok else None
        poses = self._breadcrumb_poses(clock, self.bt.pose, healthy)
        if self.retrace is None and poses is not None:
            at_home = (self.home is not None and self.bt.pose is not None
                       and math.dist(self.home[:2], self.bt.pose[:2]) <= HOME_BREADCRUMB_RADIUS_M)
            drove = (not (self.estop or self.drive_estop or turning) and self.bt.now < self.drive_until
                     and self.wheel_motion is not False)
            if (not self.breadcrumbs.points and at_home) or (self.breadcrumbs.points and drove):
                self.breadcrumbs.record(*poses)
        self.bt.retrace_poses, self.bt.flip_reason = poses, reason
        self.bt.flip_action = self.inverted_return.step(
            self.bt.now, inverted, healthy, self.inverted_deadline, self.retrace is not None)
        if getattr(self, "home_unconfirmed", False):
            self.bt.flip_action = "retrace"

    def _begin_retrace_home(self, reason=None):
        reason = self.bt.flip_reason if reason is None else reason
        MissionPolicy._select_final_config(self, True)
        self.retrace = {"resume": None if self.state == "RETURN" else self.state,
                        "cursor": None, "failures": 0, "alternatives": RetraceAlternatives()}
        if self.final_phase in ("handoff", "pose", "fallback"):
            self._cancel_goal()
        self.state = "RETURN"
        self.detail = "retrace home: " + reason
        self.event(self.detail)
        self.decide("retrace", reason, inputs={"landing_stamp_ns": self.inverted_since})

    def _resume_after_retrace(self):
        self.bt.resume_pending = False
        route, poses = self.retrace, self.bt.retrace_poses
        if self.state == "PAUSED":
            return False
        cursor = route["cursor"]
        if (poses is not None and cursor is not None and cursor >= 0 and self.goal is not None
                and self.bt.now < self.drive_until and self.wheel_motion is not False):
            route["cursor"] = self.breadcrumbs.recent_cursor(cursor, poses[1])
        if (self.bt.flip_action != "resume" or not route["resume"] or self.battery_rtb
                or self.battery_critical or self.estop or self.drive_estop or self.bt.now >= self.drive_until
                or poses is None or poses[2] is None):
            return False
        if self.final_phase in ("handoff", "pose"):
            self._cancel_goal()  # release the local controller, not a Nav2 action
        if self.goal is not None and self.result is None:
            self._request_navigation_cancel()
            self.bt.resume_pending = True
            return False
        self._take_result()
        cursor = route["cursor"]
        if cursor is not None and cursor >= 0:
            self.breadcrumbs.resume_at(cursor, *poses)
        self.state, self.retrace = route["resume"], None
        MissionPolicy._select_final_config(self, self.state == "RETURN")
        _retire_reobservation(self.mission)
        self.localization.phase = "frontier"
        self.goal_retry.reset()
        self.final_phase = "nav"
        self.active_alternate = self.last_target = None
        self.no_frontier_ticks = 0
        self.detail = "localization recovered: resuming mission"
        self.event(self.detail)
        self.decide("resume", self.detail)
        return True

    def _prepare_breadcrumb_path(self):
        route, poses = self.retrace, self.bt.retrace_poses
        if route["cursor"] is None:
            if self.goal is not None and self.result is None:
                self._request_navigation_cancel()
                return False
            self._take_result()
            if self.pending_actions or poses is None:
                return False
            saved_cursor = route.pop("saved_cursor", None)
            route["cursor"] = (self.breadcrumbs.recent_cursor(saved_cursor, poses[1])
                               if type(saved_cursor) is int and 0 <= saved_cursor < len(self.breadcrumbs.points)
                               else self.breadcrumbs.begin())
            if route["cursor"] >= 0:
                tip = self.breadcrumbs.points[route["cursor"]].odom
                limit = self.breadcrumbs.max_gap if route["cursor"] else HOME_BREADCRUMB_RADIUS_M
                if math.dist(tip[:2], poses[1][:2]) > limit:
                    route["cursor"] = -1
        return True

    def _check_retrace_progress(self):
        # Retrace bypasses NavigateMission, including its map-frame stall check.
        # Its local controller has a separate deadline during HOME refinement.
        if self.result is None and self.final_phase not in ("handoff", "pose"):
            self._check_stall()

    def _take_retrace_result(self):
        completed_goal = self.goal
        status = self._take_result()
        if status == GoalStatus.STATUS_SUCCEEDED:
            poses = self.bt.retrace_poses
            fresh = poses is not None and 0 <= self.get_clock().now().nanoseconds - poses[0] <= self.navigation_recovery.max_age
            target = self.breadcrumbs.points[0].odom if self.breadcrumbs.points else (math.inf, math.inf, 0.)
            arrival = self._settled_arrival(poses[1] if poses else None, target,
                                            poses[0] if poses else 0, fresh, self.retrace.setdefault("arrival", {}))
            if arrival is False:
                if (fresh and self.final_controller is not None and not self.pending_actions
                        and poses is not None and all(map(math.isfinite, poses[1]))
                        and math.dist(poses[1][:2], target[:2]) <= self.final_controller.config.radius_m):
                    # A loose FollowPath success at HOME needs pose refinement,
                    # not a lateral escape from the place we meant to reach.
                    self.goal = target
                    self.final_phase = "pose"
                    self.final_deadline = time.monotonic() + self.final_controller.config.timeout_s
                    self.final_controller.reset()
                    self.final_timer.reset()
                    self._drive_final_approach()
                    self.event("retrace at HOME: refining the original odometry pose")
                    return False
                status = GoalStatus.STATUS_ABORTED
                self.event("retrace success short of settled HOME: trying the next driven-path alternative")
            elif arrival is None:
                self.goal = completed_goal
                self.result = (self.goal_seq, status, self.result_time)
                return False
        self.bt.retrace_status = status
        return status is not None

    def _complete_retrace(self):
        self.retrace["cursor"] = 0
        self.state, self.detail = "DONE", "home reached via retrace"
        self.event(self.detail)
        self.decide("done", self.detail)

    def _retrace_pose(self):
        poses = getattr(self.bt, "retrace_poses", None)
        return poses[1] if poses is not None else None

    def _retrace_variant(self):
        if self.final_phase == "pose":
            return "driven"  # the local HOME refinement owns this tick
        cursor = self.retrace["cursor"]
        return self.retrace["alternatives"].next(self._retrace_pose(), cursor is not None and cursor >= 1)

    def _record_retrace_failure(self):
        self.retrace["failures"] += 1
        self.retrace["alternatives"].failed(self._retrace_pose())
        following = self._retrace_variant()
        if following is not None:
            # Not the same path from the same place: the next variant differs
            # until the rover has moved away from where this one failed.
            self.decide("retry", "retrace path failed", inputs={
                "status": self.bt.retrace_status, "attempts": self.retrace["failures"], "next": following})

    def _fail_retrace(self, reason):
        self.state, self.detail = "FAILED", reason
        self.decide("fail", reason, inputs={"attempts": self.retrace["failures"],
                                            "status": getattr(self.bt, "retrace_status", None)})

    def _follow_breadcrumbs(self):
        if self.goal is None and not self.pending_actions and self.bt.retrace_poses is not None:
            cursor = self.retrace["cursor"]
            variant = self._retrace_variant() or "driven"
            older = self.breadcrumbs.reverse_path(cursor - 1) if variant == "older" else None
            points = RetraceAlternatives.path(variant, self.breadcrumbs.reverse_path(cursor), older,
                                              self.bt.retrace_poses[1])
            # Alternatives change the approach, never the original HOME. In
            # particular, a short path must not leave its endpoint offset.
            points[-1] = self.breadcrumbs.points[0].odom
            if self._send_breadcrumb_path(points):
                self.retrace["alternatives"].started(variant)
                self.detail = ("retrace home: following driven path" if variant == "driven"
                               else f"retrace home: driven path blocked, trying {variant.replace('_', ' ')} route")
                start_gap = math.dist(self.bt.retrace_poses[1][:2], points[0][:2])
                self.decide("follow_path", self.detail, inputs={"frame": self.odom_frame, "variant": variant,
                            "from_stamp_ns": self.breadcrumbs.points[cursor].stamp_ns,
                            "to_stamp_ns": self.breadcrumbs.points[0].stamp_ns, "poses": len(points),
                            "start_gap_m": start_gap})

    def _restore(self, record):
        """Continue the mission a previous process of this launch was running."""
        if record is None:
            return
        now = time.monotonic()
        if record.get("home"):
            self.home = tuple(float(v) for v in record["home"])
        self.battery_rtb = bool(record.get("battery_rtb"))
        self.goals_reached, self.goals_failed = int(record.get("reached", 0)), int(record.get("failed", 0))
        self.blacklist = [[x, y, now + left, n] for x, y, left, n in record.get("blacklist", [])]
        if record.get("breadcrumbs") is not None:
            self.breadcrumbs.restore(record["breadcrumbs"])
        if record.get("pending_actions"):
            self._restore_actions(record["pending_actions"])
        state, mission = record.get("state"), record.get("mission")
        if record.get("breadcrumb_return"):
            route = record.get("retrace")
            if state in ("DONE", "FAILED"):
                self.state = state
                self.detail = "home reached via retrace" if state == "DONE" else "retrace failed before mission restart"
                return
            if not isinstance(route, dict) or not self.breadcrumbs.points:
                if not record.get("home"):
                    self.state, self.detail = "FAILED", "mission restarted: breadcrumb route and home unavailable"
                    return
                # Older checkpoints retained HOME without the driven trail.
                # Resume ordinary checked navigation to that original HOME;
                # never reconstruct an odometry route from a map-frame point.
                self.retrace = None
                mission = {"points": [list(self.home)], "loop": False, "index": 0}
            else:
                self.retrace = {"resume": route.get("resume"), "cursor": None,
                                "saved_cursor": route.get("cursor"),
                                "failures": route.get("failures", 0), "alternatives": RetraceAlternatives()}
                self.retrace["alternatives"].restore(route.get("alternatives", {}))
                # Rejoin the persisted driven trail using a fresh odometry sample.
                # Never revive the old process's arrival/settling observation.
                mission = mission if isinstance(mission, dict) else {}
            state = "PAUSED" if state == "PAUSED" else "RETURN"
        target = state if state in ACTIVE else record.get("paused_from") if state == "PAUSED" else None
        if target in ACTIVE and isinstance(mission, dict):
            cause = "drive" if state in ACTIVE else record.get("pause_cause") or "operator"
            self.state, self.paused_from, self.mission, self.goal = "PAUSED", target, mission, None
            self.auto_resume.paused(cause, now)
            if isinstance(record.get("elapsed_s"), (int, float)):
                self.started = now - record["elapsed_s"]
            self.detail = (f"mission node restarted: {target} continues once the drive is ready"
                           if self.auto_resume.cause == "drive" else
                           f"mission node restarted while paused ({target}): press RESUME")
        self.event(f"checkpoint restored: {state}" + (f", home ({self.home[0]:.2f}, {self.home[1]:.2f})"
                                                       if self.home else ""))

    def _check_battery(self):
        if (self.battery_rtb or (self.state == "RETURN" and getattr(self, "retrace", None) is None)
                or time.monotonic() >= self.battery_until):
            return
        b = self.battery or {}
        cell, soc = b.get("cell_v"), b.get("soc")
        low_voltage = type(cell) in (int, float) and math.isfinite(cell) and cell < self.low_cell_v
        low_charge = type(soc) in (int, float) and 0 <= soc < self.low_soc
        if low_voltage or low_charge:
            reason = f"low battery ({cell} V/cell)" if low_voltage else f"low battery ({soc:.0%} charge)"
            self.battery_rtb = self._go_home(reason, inputs={"battery": b})

    def _check_stall(self):
        now = time.monotonic()
        if self.goal is None:
            owner = self.retrace if self.retrace is not None else self.mission
            if self.state in POINT_MISSIONS and owner is not None:
                started = owner.setdefault("dispatch_wait", now)
                if now - started >= self.stall_s:
                    owner.pop("dispatch_wait", None)
                    if self.retrace is not None:
                        self._fail_retrace("retrace dispatch made no progress")
                        return
                    self.goal_sent_at = started
                    self.result = (self.goal_seq, GoalStatus.STATUS_ABORTED, now)
                    self.event("waypoint dispatch made no progress: counting a failed attempt")
            return
        if self.mission is not None:
            self.mission.pop("dispatch_wait", None)
        pose = self._retrace_pose() if self.retrace is not None else self.pose
        if pose is None and self.retrace is None:
            return
        t0, p0 = self.progress
        if pose is not None and (p0 is None or math.dist(pose[:2], p0[:2]) > 0.15):
            self.progress = (now, pose)
            return
        if now - t0 >= self.stall_s:
            self.event(f"no progress for {self.stall_s:.0f} s: goal dropped")
            self.decide("recover", "stalled", goal=self.goal)
            self._cancel_goal()
            self.result = (self.goal_seq, GoalStatus.STATUS_ABORTED, time.monotonic())

    def _check_explore_goal(self):
        """Check arrival and wall-clock progress using direct or confirmed route distance."""
        if self.goal is None or self.pose is None:
            return
        now = time.monotonic()
        d = math.hypot(self.goal[0] - self.pose[0], self.goal[1] - self.pose[1])
        # An alternate needs Nav2 to confirm its camera heading. Its progress
        # deadline still applies during the terminal turn.
        observation = (self.mission or {}).get("frontier_reobservation")
        if (d <= self.explore_reach and self.active_alternate is None and self.frontier_selection == "legacy"
                and not (observation and observation["active"])):
            # Its cells may not be mapped yet; skip it for a while so it is not chosen again at once.
            self.reached = [r for r in self.reached if r[2] > now] + [[self.goal[0], self.goal[1], now + 30.0]]
            self._cancel_goal()
            self.result = (self.goal_seq, GoalStatus.STATUS_SUCCEEDED, time.monotonic())
            return
        odom = (self._progress_odom() if self.nav_plan is not None
                and self.nav_plan.stamp > self.frontier_progress.plan_stamp else None)
        elapsed = self.frontier_progress.update(self.goal_seq, now, self.pose, self.goal, self.nav_plan, odom,
                                                self.explore_progress_m)
        if elapsed > self.explore_progress_s:
            self.event(f"frontier ({self.goal[0]:.1f}, {self.goal[1]:.1f}) no closer in "
                       f"{self.explore_progress_s:.0f} s: dropped")
            self.decide("recover", "no progress to frontier", goal=self.goal)
            self._cancel_goal()
            self.result = (self.goal_seq, GoalStatus.STATUS_ABORTED, time.monotonic())

    def _routes_for(self, grid, res, origin):
        if self.routes_map is not self.map:
            self.routes = ReturnRoutes(grid, res, origin, self.frontier_clearance,
                                       blind_radius=self.frontier_footprint_radius)
            self.routes_map = self.map
        return self.routes

    def _budget_frontiers(self, frontiers, grid, res, origin, now, live=None):
        battery = self.battery if now < self.battery_until else None
        available, source = travel_budget(battery, self.low_soc, self.low_cell_v,
                                          self.range_per_soc, self.range_per_volt)
        self.return_budget = {"source": source, "available_m": available}
        if available is None or self.home is None:
            self.unpriced_route = None
            return frontiers
        routes = self._routes_for(grid, res, origin)
        trip = trip_costs(routes, self.home, self.pose, frontiers, self.goal,
                          self.detour_factor, self.return_trail, now, self.nav_plan)
        self.return_budget["home_path_m"] = round(trip.home_m, 2) if math.isfinite(trip.home_m) else None
        self.return_budget["home_path_source"] = trip.home_source
        if math.isfinite(trip.home_m) and self.detour_factor * trip.home_m >= available:
            self.battery_rtb = self._go_home("battery range reserved for the home path", inputs=self.return_budget)
            return []
        if live is not None:
            live_home = live.routes.distances(self.home[:2], [self.pose[:2]], "home", rover=self.pose, home=self.home)[0]
            self.return_budget["live_home_path_m"] = round(live_home, 2) if math.isfinite(live_home) else None
            if math.isfinite(live_home) and self.detour_factor * live_home >= available:
                self.battery_rtb = self._go_home("battery range reserved for the current costmap home path",
                                                 inputs=self.return_budget)
                return []
        eligible = [f for f, cost in zip(frontiers, trip.required_m) if cost <= available]
        finite = [v for v in trip.required_m if math.isfinite(v)]
        if finite:
            self.return_budget["shortest_round_trip_m"] = round(min(finite), 2)
        if trip.active_goal_m is not None and trip.active_goal_m > available and (
                math.isfinite(trip.active_goal_m) or eligible):
            self._defer_frontier("frontier round trip exceeds battery range" if math.isfinite(trip.active_goal_m)
                                 else "active frontier route can no longer be priced")
        if frontiers and not eligible and trip.active_goal_m is not None and trip.active_goal_m <= available:
            self.unpriced_route = None
            self.detail = "explore: following the budgeted active goal"
            return None
        unpriced_active = self.goal is not None and trip.active_goal_m == math.inf
        missing_home = not math.isfinite(trip.home_m)
        if missing_home or unpriced_active:
            route = "home" if missing_home else "frontier"
            if self.unpriced_route is None or self.unpriced_route[0] != route:
                self.unpriced_route = route, now
            self.detail = ("explore: waiting for a mapped return route" if missing_home
                           else "explore: checking the active frontier route")
            if now - self.unpriced_route[1] >= self.route_grace:
                if missing_home:
                    self._go_home("no mapped return route to budget", inputs=self.return_budget)
                else:
                    self._defer_frontier("active frontier route can no longer be priced")
            return None
        self.unpriced_route = None
        if finite and not eligible:
            self.battery_rtb = self._go_home("frontier round trips exceed battery range", inputs=self.return_budget)
        return eligible

    def _prepare_frontier_search(self):
        if self.map is None or self.pose is None:
            self.detail = "explore: waiting for the first map"
            return False
        g, res, origin = self._grid()
        touring = self.frontier_selection == "cluster_tour"
        live = (self.navigation_obstacles.update(self.map, g, res, origin, self.frontier_clearance,
                                                 self.frontier_footprint_radius, self.get_clock().now().nanoseconds,
                                                 view_radius=self.frontier_view_radius)
                if touring else None)
        self.bt.frontier_search = g, res, origin, touring, live
        if touring:
            self._observe_frontier_blockage(g, res, origin, live)
        return True

    def _observe_frontier_blockage(self, grid, resolution, origin, live):
        """Compare routes before live filtering, independently of action ownership."""
        routes = self._routes_for(grid, resolution, origin)
        reachable = routes.reachable_viewpoints(self.pose)
        if (getattr(self, "frontier_static_map", None) is not self.map
                or getattr(self, "frontier_static_reachable", None) is not reachable):
            component = connected_free(grid, resolution, origin, self.pose[:2])
            if component is None:
                seed = routes.stood_cell(self.pose)
                if seed is not None:
                    component = connected_free(grid, resolution, origin, seed)
            self.frontier_static_map, self.frontier_static_reachable = self.map, reachable
            self.frontier_static_tour = (ClusterTour(
                grid, resolution, origin, self.pose, self.frontier_min_length, self.frontier_clearance,
                component, observed_footprints(grid, resolution, self.frontier_view_radius) & reachable)
                if component is not None and reachable is not None else None)
        tour = self.frontier_static_tour
        targets = [(f.x, f.y) for f in tour.frontiers] if tour else []
        blocked = ([xy for xy, ok in zip(targets, self._live_frontier_eligibility(live, targets, routes)) if not ok]
                   if live is not None else [])
        if blocked:
            # This state survives results, cancellation and viewpoint exhaustion.
            # A second publication alone cannot turn a one-second person into
            # permanent exhaustion: require three seconds of fresh evidence.
            record = self.mission.setdefault("frontier_blockage", {})
            previous = record.get("routes", [])
            evidence = []
            for xy in blocked:
                route = next((r for r in previous if tuple(r["target"]) == xy), None)
                if route is None:
                    route = {"target": xy, "since": time.monotonic(),
                             "first_stamp": self.navigation_obstacles.stamp}
                route["stamp"] = self.navigation_obstacles.stamp
                evidence.append(route)
            # A newly blocked route gets its own grace even if a different
            # route was already obstructed. Vacancy retires only its evidence.
            record["routes"] = evidence
            transient = [r for r in evidence if self._transient_frontier_route(r)]
            xy = min((r["target"] for r in transient or evidence), key=lambda xy: math.dist(xy, self.pose[:2]))
            record["goal"] = (*xy, tour.views[tuple(xy)].yaw)
        elif (not targets or self.navigation_obstacles.reobservation_ready(
                self.map, grid, resolution, origin, self.get_clock().now().nanoseconds)):
            self.mission.pop("frontier_blockage", None)

    def _frontier_blockage_transient(self):
        record = (self.mission or {}).get("frontier_blockage")
        return bool(record and any(self._transient_frontier_route(r) for r in record["routes"]))

    def _transient_frontier_route(self, route):
        return (time.monotonic() - route["since"] < self.FRONTIER_BLOCKAGE_GRACE_S
                or route["stamp"] - route["first_stamp"] < self.FRONTIER_BLOCKAGE_GRACE_S * 1e9)

    def _live_frontier_eligibility(self, live, targets, routes):
        # Search runs before _budget_frontiers, including on the first tick.
        # Use the same battery owner so return-only route loss is visible then.
        battery = self.battery if time.monotonic() < self.battery_until else None
        available, _ = travel_budget(battery, self.low_soc, self.low_cell_v,
                                     self.range_per_soc, self.range_per_volt)
        return live.eligible(self.pose, targets, self.home, available, self.detour_factor,
                             routes, self.return_trail.metres)

    def _take_frontier_result(self):
        g, res, origin, _, live = self.bt.frontier_search
        status = self._take_result()
        observation = (self.mission or {}).get("frontier_reobservation")
        if observation and observation["active"]:
            if status is not None:
                observation["active"] = False
                self.goal_retry.reset()
            self.bt.frontier_status = None
            return False  # a standing-pose move is not a visit to the frontier
        # A temporary costmap obstruction releases a goal without using
        # a permanent retry attempt. Completed actions remain visits.
        pending = self.goal[:2] if self.goal is not None else (self.last_target if status is not None else None)
        if live and pending is not None and status != GoalStatus.STATUS_SUCCEEDED:
            routes = self._routes_for(g, res, origin)
            if (not self._live_frontier_eligibility(live, [pending], routes)[0]
                    and math.isfinite(routes.distances(
                        self.pose[:2], [pending], "rover", rover=self.pose)[0])):
                self._defer_frontier("frontier blocked on the live costmap")
                status = None
        self.bt.frontier_status = status
        return status is not None

    def _frontier_reached(self):
        remember_attempt(self.frontier_visits, self.last_target)
        self.goal_retry.reset()
        self.goals_reached += 1
        if self.frontier_selection == "cluster_tour" and self.last_target is not None:
            now = time.monotonic()
            self.reached = [r for r in self.reached if r[2] > now]
            self.reached.append([*self.last_target, now + 30.])

    def _retry_frontier_early_abort(self):
        if self.goal_retry.failed(self.goal_sent_at, self.result_time):
            return False
        if self.active_alternate is not None:
            self.used_alternates.pop(self.active_alternate.failed, None)
            self.alternate_cache_key = None
        reason = "frontier goal aborted at once by Nav2"
        self.event(reason + ": not counted, retrying after a back-off")
        self.decide("retry", reason, inputs={"status": self.bt.frontier_status, "target": self.last_target})
        return True

    def _frontier_failed(self):
        remember_attempt(self.frontier_visits, self.last_target)
        self.goals_failed += 1
        if self.last_target is not None and self.active_alternate is None:
            self._blacklist(self.last_target)

    def _run_explore(self):
        g, res, origin, touring, live = self.bt.frontier_search
        observation = (self.mission or {}).get("frontier_reobservation")
        if observation and observation["active"] and self.goal is not None:
            return  # keep moving on checked floor while the blocked view changes
        if self.bt.frontier_status is not None or self.goal is None:
            self.active_alternate = None
        now = time.monotonic()
        j, i = (math.floor((v - o) / res) for v, o in zip(self.pose[:2], origin))
        component = self.reach_component
        if self.reach_map is not self.map:
            self.frontier_viewpoints = (observed_footprints(g, res, self.frontier_view_radius)
                                        if touring else interior_viewpoints(g, res, self.frontier_clearance + .06))
            # A changed map can invalidate a dispatched standing pose even
            # when a nearby safe candidate would ordinarily preserve hysteresis.
            if touring and self.goal is not None:
                col, row = (math.floor((p-o)/res) for p,o in zip(self.goal[:2], origin))
                if not (0 <= row < g.shape[0] and 0 <= col < g.shape[1] and self.frontier_viewpoints[row, col]):
                    self._defer_frontier("frontier footprint no longer fits the observed map")
        if self.reach_map is not self.map or component is None or not (
                0 <= i < g.shape[0] and 0 <= j < g.shape[1] and component[i, j]):
            component = connected_free(g, res, origin, self.pose[:2])
            if component is None and touring:
                seed = self._routes_for(g, res, origin).stood_cell(self.pose)
                if seed is not None:
                    component = connected_free(g, res, origin, seed)
            self.reach_component = component
            self.reach_map = self.map
        if component is None:
            self.detail = "explore: waiting for known free space near the rover"
            self.no_frontier_ticks = 0
            if self.explore_policy in ("budget", "budget_and_gain"):
                self._budget_frontiers([], g, res, origin, now, live)
            return
        if touring and self.goal is not None:
            col, row = (math.floor((p-o)/res) for p, o in zip(self.goal[:2], origin))
            if not (0 <= row < g.shape[0] and 0 <= col < g.shape[1] and component[row, col]):
                self._defer_frontier("frontier is outside the rover's observed free component")
        route_component = (self._routes_for(g, res, origin).reachable_viewpoints(self.pose) if touring else None)
        active = [(b[0], b[1]) for b in self.blacklist if b[3] >= self.blacklist_max or b[2] > now]
        active += [(r[0], r[1]) for r in self.reached if r[2] > now]
        # Choose a new standing position if the live costmap covers the
        # nearest static viewpoint but leaves another one by the frontier.
        live_interior = live.interior if live else None
        live_component = live.routes.reachable_viewpoints(self.pose) if live else None
        if (self.frontier_component is not component or self.frontier_route_component is not route_component
                or self.frontier_live_interior is not live_interior
                or self.frontier_live_component is not live_component):
            if touring:
                reachable = route_component if route_component is not None else np.zeros_like(component)
                interior = self.frontier_viewpoints & reachable
                if live:
                    interior &= live_interior & (live_component if live_component is not None else False)
                self.frontier_tour = ClusterTour(g, res, origin, self.pose, self.frontier_min_length,
                                                 self.frontier_clearance, component, interior,
                                                 self.goal[:2] if self.goal else None)
                self.map_frontiers = self.frontier_tour.frontiers
            else:
                self.map_frontiers = find_frontiers(g, res, origin, self.pose[:2], self.frontier_min_length,
                                                    self.frontier_clearance, reachable=component,
                                                    viewpoints=self.frontier_viewpoints)
            self.component_area = float(component.sum()) * res * res
            self.visible_unknown_m2 = None
            self.alternate_cache_key = None
            self.frontier_component = component
            self.frontier_route_component = route_component
            self.frontier_live_interior = live_interior
            self.frontier_live_component = live_component
        all_frontiers = [replace(f, distance=math.hypot(f.x - self.pose[0], f.y - self.pose[1]))
                         for f in self.map_frontiers]
        area = self.component_area
        stamp = self.map.header.stamp
        plateau = self.gain_history.observe((stamp.sec, stamp.nanosec), now, area,
                                            self.gain_m2, self.gain_window_s)
        remaining = [*all_frontiers, *self.frontier_tour.unstaged] if touring else all_frontiers
        if (self.explore_policy in ("gain", "budget_and_gain") and self.goal is None and plateau
                and not self._frontier_blockage_transient()
                and (self.frontier_tour.have_attempted(self.frontier_visits) if touring else
                     attempted_frontiers(all_frontiers, self.frontier_visits))
                and (live is None or (not self.frontier_tour.unstaged
                                      and all(live.eligible(self.pose, [(f.x,f.y) for f in all_frontiers]))))):
            if self.visible_unknown_m2 is None:
                self.visible_unknown_m2 = remaining_gain_m2(g, res, origin, remaining)
            if self.visible_unknown_m2 <= self.low_remaining_m2:
                self._go_home("low gain at previously attempted frontiers",
                              {"component_free_m2": round(area, 2), "remaining": len(remaining),
                               "gain_threshold_m2": self.gain_m2, "window_s": self.gain_window_s,
                               "visible_unknown_m2": round(self.visible_unknown_m2, 3),
                               "low_remaining_m2": self.low_remaining_m2})
                return
        candidates = [f for f in all_frontiers if not any(
            math.hypot(f.x - x, f.y - y) < .6 for x, y in active)]
        options = {}
        if self.explore_alt_viewpoints and self.active_alternate is not None:
            option = self.active_alternate
            xy = option.target.x, option.target.y
            if still_visible_goal(option, all_frontiers, self.frontier_viewpoints, origin, res):
                options[xy] = option
                candidates.append(replace(option.target, distance=math.dist(xy, self.pose[:2])))
            else:
                self._cancel_goal()
                self.active_alternate = None
        if self.explore_alt_viewpoints and self.blacklist and not candidates and self.goal is None:
            failures = [tuple(b[:2]) for b in self.blacklist]
            excluded = [*self.frontier_visits, *active]
            key = (i, j, tuple(failures), tuple(excluded), tuple(self.used_alternates.items()))
            if key != self.alternate_cache_key:
                self.alternate_options = alternatives(
                    g, res, origin, all_frontiers, failures, self.used_alternates, excluded,
                    self.frontier_viewpoints, self._routes_for(g, res, origin), self.pose)
                self.alternate_cache_key = key
            options = self.alternate_options
            candidates.extend(option.target for option in options.values())
        self.frontiers = (self._budget_frontiers(candidates, g, res, origin, now, live)
                          if self.explore_policy in ("budget", "budget_and_gain") else candidates)
        available = self.return_budget.get("available_m")
        if self.state == "EXPLORE" and live and self.goal is not None:
            routes = self._routes_for(g, res, origin)
            if not live.eligible(self.pose, [self.goal[:2]], self.home, available,
                                 self.detour_factor, routes, self.return_trail.metres)[0]:
                self._defer_frontier("frontier approach or return blocked on the live costmap")
        if self.frontiers is None or self.state != "EXPLORE":
            self.frontiers = []
            return
        if touring and self.goal is not None:
            # Nav2 replans to this endpoint. Map growth can move a cluster or
            # make another look nearer without invalidating the committed pose.
            self.no_frontier_ticks = 0
            return
        if touring and self.frontiers:
            routes = self._routes_for(g, res, origin)
            lengths = routes.distances(
                self.pose[:2], [(f.x, f.y) for f in self.frontiers], "rover", rover=self.pose)
            self.frontiers = [f for f, length in zip(self.frontiers, lengths) if math.isfinite(length)]
            if live and self.frontiers:
                xy = [(f.x, f.y) for f in self.frontiers]
                eligible = live.eligible(self.pose, xy, self.home, available, self.detour_factor,
                                         routes, self.return_trail.metres)
                self.frontiers = [f for f, ok in zip(self.frontiers, eligible) if ok]
        if not self.frontiers:
            self._wait_for_frontier(now, g, res, origin, remaining, self.frontier_tour if touring else None)
            return
        now = time.monotonic()
        prev = self.goal[:2] if self.goal else None
        targets = self.frontiers
        target_gone = prev is not None and all(math.hypot(f.x - prev[0], f.y - prev[1]) > 0.6 for f in targets)
        if self.goal is None or target_gone or now - self.last_replan > self.replan_s:
            if self.localization_state == "degraded":
                targets = prefer_mapped(targets, g, res, origin, 2 * self.frontier_footprint_radius)
            tour = self.frontier_tour.choose(targets, live.routes if live else self._routes_for(g, res, origin),
                                             self.pose, prev) if touring else None
            if touring and tour is None:
                self._wait_for_frontier(now, g, res, origin, remaining, self.frontier_tour)
                return
            self.no_frontier_ticks = 0
            best = tour.frontier if touring else choose(targets, self.frontier_gain, prev)
            self.last_replan = now
            # Hysteresis: on the periodic check keep the current target unless the
            # new one is less than half as far. Every new goal resets Nav2's
            # progress checker and the controller's approach; switching every 8 s
            # hid a wedged rover from both (simulation, 2026-12-10).
            if prev is not None and not target_gone and self.pose is not None:
                d_now = math.hypot(prev[0] - self.pose[0], prev[1] - self.pose[1])
                d_new = math.hypot(best.x - self.pose[0], best.y - self.pose[1])
                if d_new > 0.5 * d_now:
                    return
            if prev is None or math.hypot(best.x - prev[0], best.y - prev[1]) > 0.3:
                alternate = options.get((best.x, best.y))
                yaw = alternate.yaw if alternate else (tour.yaw if tour else None)
                if self._send(best.x, best.y, yaw):
                    self.mission.pop("frontier_reobservation", None)
                    self.last_target = (best.x, best.y)
                    self.active_alternate = alternate
                    if alternate:
                        self.used_alternates[alternate.failed] = self.last_target
                    self.detail = f"explore: frontier {best.length:.1f} m wide at ({best.x:.1f}, {best.y:.1f}), {len(self.frontiers)} left"
                    self.decide("go", "alternate frontier viewpoint" if alternate else "frontier", goal=self.goal,
                                inputs={"length": best.length, "distance": best.distance,
                                        "candidates": len(self.frontiers),
                                        **({"visible_unknown_m2": tour.gain_m2, "path_m": tour.path_m,
                                            "tour_m": tour.tour_m, "tour_order_xy": tour.tour_order,
                                            "path_source": "slam+global_costmap" if live else "slam"} if tour else {}),
                                        **({"failed_goal": alternate.failed, "known_route_m": alternate.route_m,
                                            "shared_unknown_m2": alternate.shared_area_m2} if alternate else {})})

    def _wait_for_frontier(self, now, grid, resolution, origin, remaining, tour):
        # Frontier clusters can shrink or move during the approach. Let a
        # dispatched goal finish while its existing progress, footprint and
        # budget checks still allow it to run.
        if self.goal is not None:
            self.no_frontier_ticks = 0
            self.detail = "explore: following active frontier while checking new approaches"
            return
        if self.pending_actions:
            return  # the terminal callback reruns selection without a timer wait
        if remaining and self.retreat_tree and self.map is not None:
            observation = self.mission.setdefault("frontier_reobservation", {"active": False, "tried": []})
            if len(observation["tried"]) < WAYPOINT_ATTEMPTS:
                target = self.last_target or (remaining[0].x, remaining[0].y)
                stage = self.navigation_obstacles.reobservation_pose(
                    self.map, grid, resolution, origin, self.frontier_clearance, self.frontier_footprint_radius,
                    self.get_clock().now().nanoseconds, self.pose, target, observation["tried"])
                if stage is not None:
                    if self._send(*stage, behavior_tree=self.retreat_tree):
                        observation["active"] = True
                        observation["tried"].append(stage[:2])
                        self.detail = "explore: moving to reobserve blocked frontiers"
                        self.decide("reobserve", self.detail, goal=stage)
                    return
        if self._frontier_blockage_transient():
            # No remaining moving viewpoint is not proof that the route is
            # permanently gone. Keep Nav2 planning the static checked approach
            # without a policy idle; its live planner and monitor own clearance.
            self._send(*self.mission["frontier_blockage"]["goal"])
            self.detail = "explore: replanning transiently blocked frontier"
            return
        # Exhaust the bounded moving observations, rather than parking for a
        # debounce or treating a single transient costmap as mission completion.
        self._finish_exploration(grid, resolution, origin, remaining, tour)

    def _defer_frontier(self, reason):
        if (reason in ("frontier blocked on the live costmap",
                       "frontier approach or return blocked on the live costmap")
                and self.goal is not None and self.result is None and self._frontier_blockage_transient()):
            grid, resolution, origin = self._grid()
            observation = self.mission.get("frontier_reobservation", {})
            stage = (self.navigation_obstacles.reobservation_pose(
                    self.map, grid, resolution, origin, self.frontier_clearance, self.frontier_footprint_radius,
                    self.get_clock().now().nanoseconds, self.pose, self.goal, observation.get("tried", []))
                if len(observation.get("tried", [])) < WAYPOINT_ATTEMPTS else None)
            if stage is None:
                self.detail = "explore: continuing active approach while rechecking transient blockage"
                return
        if self.goal is not None:
            self.event(reason)
            self.decide("replan", reason, goal=self.goal)
        if self.active_alternate is not None:
            self.used_alternates.pop(self.active_alternate.failed, None)
            self.alternate_cache_key = None
            self.active_alternate = None
        self._cancel_goal()

    def _finish_exploration(self, grid, resolution, origin, remaining, tour=None):
        area = float(((grid >= 0) & (grid <= 25)).sum()) * resolution**2
        inputs = {"free_m2": round(area, 3), "unreachable": tour.cluster_count if tour else len(remaining)}
        if tour is not None:
            inputs.update(observed_viewpoints=len(tour.views), unstaged_clusters=len(tour.unstaged))
        reason = "no frontier left"
        if remaining:
            reason = "remaining frontiers have no eligible approach"
            inputs["retry_limit"] = self.blacklist_max
            inputs["visible_unknown_m2"] = round(remaining_gain_m2(grid, resolution, origin, remaining), 3)
        self.event(f"{reason}: {area:.1f} m^2 free mapped")
        self.decide("done", reason, inputs=inputs)
        self._go_home(reason if remaining else "exploration complete", inputs=inputs)

    def _blacklist(self, xy):
        for b in self.blacklist:
            if math.hypot(b[0] - xy[0], b[1] - xy[1]) < 0.6:
                b[2] = time.monotonic() + self.blacklist_s
                b[3] += 1
                break
        else:
            b = [xy[0], xy[1], time.monotonic() + self.blacklist_s, 1]
            self.blacklist.append(b)
        final = b[3] >= self.blacklist_max
        self.event(f"frontier ({xy[0]:.1f}, {xy[1]:.1f}) not reached: " +
                   ("given up" if final else f"retry after {self.blacklist_s:.0f} s"))
