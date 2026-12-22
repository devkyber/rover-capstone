"""Independent simulator observations used for route acceptance, in the physical start frame."""
from collections import Counter, deque
import math
import re

from rover_drive.controller import VEL_TO_RADS


STILL_LINEAR_MPS = 0.005
STILL_ANGULAR_RADPS = 0.02
HARD_DECEL_MPS2 = 0.3
BRAKE_RELEASE_MPS2 = 0.15
BRAKE_WINDOW_NS = 200_000_000
BRAKE_CONFIRM_NS = 60_000_000
MOTION_SAMPLE_GAP_NS = BRAKE_WINDOW_NS // 2
TRUTH_GAP_S = 0.5
TRUTH_QUEUE_DEPTH = 50  # One second of reliable truth at the world's 50 Hz physics cadence.
CONTACT_FRESH_S = 1.5


def flip_wheels_moving(rates):
    """Return a motion observation from one complete simulated encoder update."""
    if len(rates) != 4 or not all(map(math.isfinite, rates)):
        return None
    # The simulated bus rounds noisy feedback to integer servo counts.
    return any(abs(rate) > VEL_TO_RADS for rate in rates)


class MotionEvidence:
    """Score consecutive truth samples during active navigation."""

    def __init__(self):
        self.previous = None
        self.speeds = deque()
        self.hard = False
        self.hard_since = None
        self.duration = self.stopped = 0.0
        self.arrival_duration = self.arrival_stopped = self.gap_duration = 0.0
        self.brake_duration = 0.0
        self.invalid = False
        self.hard_decelerations = 0
        self.min_person_clearance = None
        self.goal_request = self.time_to_goal = None

    def interrupt(self):
        self.previous = None
        self.speeds.clear()
        self.hard = False
        self.hard_since = None
        self.invalid = False

    def observe_twist(self, stamp_ns, vx, vy, wz, *, settling=False):
        if not all(map(math.isfinite, (vx, vy, wz))):
            self.invalid = True
            return
        speed = math.hypot(vx, vy)
        previous = self.previous
        dt = 0.0
        if previous is not None:
            elapsed = stamp_ns - previous[0]
            if elapsed <= 0:
                self.invalid = True
                return
            dt = elapsed * 1e-9
            if self.invalid or elapsed > MOTION_SAMPLE_GAP_NS:
                self.gap_duration += dt
                self.interrupt()
            else:
                stopped = previous[1] < STILL_LINEAR_MPS and previous[2] < STILL_ANGULAR_RADPS
                self.duration += dt
                self.stopped += stopped * dt
                if previous[3]:
                    self.arrival_duration += dt
                    self.arrival_stopped += stopped * dt
        self.previous = stamp_ns, speed, abs(wz), settling
        self.invalid = False
        self.speeds.append((stamp_ns, speed))
        cutoff = stamp_ns - BRAKE_WINDOW_NS
        while len(self.speeds) >= 2 and self.speeds[1][0] <= cutoff:
            self.speeds.popleft()
        if len(self.speeds) >= 2 and self.speeds[0][0] <= cutoff:
            t0, a = self.speeds[0]
            t1, b = self.speeds[1]
            start_speed = a + (b - a) * ((cutoff - t0) / (t1 - t0))
            decel = (start_speed - speed) / (BRAKE_WINDOW_NS * 1e-9)
            self.brake_duration += dt
            if self.hard:
                if decel <= BRAKE_RELEASE_MPS2:
                    self.hard = False
                    self.hard_since = None
            elif decel <= HARD_DECEL_MPS2:
                self.hard_since = None
            elif self.hard_since is None:
                self.hard_since = stamp_ns
            elif stamp_ns - self.hard_since >= BRAKE_CONFIRM_NS:
                self.hard_decelerations += 1
                self.hard = True

    def observe_clearance(self, clearance, people_present):
        if people_present and type(clearance) in (int, float) and math.isfinite(clearance):
            if self.min_person_clearance is None or clearance < self.min_person_clearance:
                self.min_person_clearance = clearance

    def request(self, action, now, reached):
        if action == "goto":
            self.goal_request = now, reached
            self.time_to_goal = None
        elif action in ("home", "explore", "patrol", "cancel"):
            self.goal_request = None

    def observe_goal(self, mission, now):
        if self.goal_request is None:
            return
        started, reached = self.goal_request
        if (mission.get("state") == "DONE" and mission.get("detail", "").startswith("goal reached")
                and mission.get("reached", 0) > reached):
            self.time_to_goal = round(now - started, 3)
            self.goal_request = None

    def metrics(self):
        nonarrival = self.duration - self.arrival_duration
        elapsed = self.duration + self.gap_duration
        return {"stop_time_fraction": round(self.stopped / self.duration, 4) if self.duration else None,
                "stop_time_fraction_outside_arrival": (
                    round((self.stopped - self.arrival_stopped) / nonarrival, 4) if nonarrival > 0 else None),
                "motion_truth_coverage": round(self.duration / elapsed, 4) if elapsed else None,
                "motion_truth_missing_s": round(self.gap_duration, 3),
                "hard_decelerations": self.hard_decelerations if self.brake_duration else None,
                "min_person_clearance_m": self.min_person_clearance,
                "time_to_goal_s": self.time_to_goal}


def lifecycle_startup_stage(lines):
    """Return the last incomplete Nav2 bringup stage from a ROS launch log."""
    stage = None
    for line in lines:
        clean = re.sub(r"\x1b\[[0-9;]*m", "", line)
        if "[lifecycle_manager_navigation]:" not in clean:
            continue
        event = clean.split("[lifecycle_manager_navigation]:", 1)[1].strip()
        if event == "Managed nodes are active":
            stage = None
        elif re.fullmatch(r"(?:Configuring|Activating) [\w/]+", event):
            stage = event
    return stage


def exploration_checks(completed, observed, reachable, home_distance, no_contact):
    """Evaluate independent exploration targets before rounding display metrics."""
    coverage = 100 * observed >= 95 * reachable if reachable and observed is not None else None
    return {"explore_completed": completed, "coverage_at_least_95_pct": coverage,
            "home_within_0_3_m": home_distance <= .30 if home_distance is not None else None,
            "no_contact": no_contact}


class TrialEvidence:
    """Keep endpoint freshness and the continuity of the cumulative contact counter."""

    def __init__(self):
        self.truth = None
        self.truth_stamp = 0
        self.truth_until = -math.inf
        self.contacts = None
        self.contacts_until = -math.inf
        self.contacts_stamp = 0
        self.session = None
        self.recording = False
        self.saw_contact = False
        self.gaps = set()
        self.contact_gaps = set()
        self.truth_issues = Counter()
        self.contact_delivery = Counter()
        self.max_truth_interval_s = 0.0

    def begin(self):
        self.recording = True
        self.gaps.clear()
        self.contact_gaps.clear()
        self.truth_issues.clear()
        self.contact_delivery.clear()
        self.max_truth_interval_s = 0.0
        self.saw_contact = bool(self.contacts)

    def note_gap(self, reason):
        if self.recording:
            self.gaps.add(reason)

    def _note_contact_gap(self, reason):
        if self.recording:
            self.contact_gaps.add(reason)
            self.note_gap(reason)

    def observe_pose(self, pose, stamp_ns, clock_ns, now):
        age = (clock_ns - stamp_ns) * 1e-9
        if (stamp_ns <= self.truth_stamp or age < -0.05
                or not all(map(math.isfinite, pose))):
            self.truth_until = -math.inf
            if self.recording:
                self.truth_issues["invalid or out-of-order ground truth"] += 1
            return False
        if self.recording:
            interval = (stamp_ns - self.truth_stamp) * 1e-9
            self.max_truth_interval_s = max(self.max_truth_interval_s, interval)
            if interval >= TRUTH_GAP_S:
                self.truth_issues["ground truth source gap"] += 1
                self.note_gap("ground truth source gap")
            if age >= TRUTH_GAP_S:
                self.truth_issues["late ground truth delivery"] += 1
        self.truth, self.truth_stamp = pose, stamp_ns
        self.truth_until = now + TRUTH_GAP_S - max(0.0, age)
        return True

    def observe_contacts(self, status, clock_ns, now):
        count = status.get("contacts")
        # Earlier world nodes supplied only a cumulative counter at 2 Hz.
        stamp = status.get("stamp_ns", clock_ns)
        session = status.get("world_started_ns")
        age = (clock_ns - stamp) * 1e-9 if type(stamp) is int else math.inf
        if (type(count) is not int or count < 0 or type(stamp) is not int or stamp <= 0
                or age < -0.05 or (session is not None and (type(session) is not int or session <= 0))):
            self.contacts_until = -math.inf
            self._note_contact_gap("invalid contact observation")
            return False
        if now > self.contacts_until and session is None:
            self._note_contact_gap("contact observation gap")
        if self.contacts is not None and (count < self.contacts or stamp < self.contacts_stamp
                                          or self.session != session
                                          or (stamp == self.contacts_stamp and count != self.contacts)):
            self._note_contact_gap("contact counter or source restarted")
        elif stamp == self.contacts_stamp:
            return False
        if self.recording and age >= CONTACT_FRESH_S:
            self.contact_delivery["late cumulative snapshot"] += 1
        self.saw_contact |= count > 0
        self.contacts, self.contacts_stamp, self.session = count, stamp, session
        self.contacts_until = now + CONTACT_FRESH_S - max(0.0, age)
        return True

    def ready(self, now):
        return now < min(self.truth_until, self.contacts_until)

    def landed(self, status, inverted, triggered_ns, now):
        """Confirm a face using fresh truth and an actual landing after the request."""
        event = status.get("last_flip") or {}
        stamp = event.get("landed_stamp_ns")
        if (self.ready(now) and status.get("inverted") is inverted and status.get("flipping") is False
                and event.get("cause") == "command" and type(stamp) is int
                and triggered_ns <= stamp <= min(self.contacts_stamp, self.truth_stamp)):
            return stamp
        return None

    def no_contact(self, now, *, through_ns=0):
        if self.saw_contact:
            return False
        fresh = now < self.contacts_until and self.contacts_stamp >= through_ns
        if not fresh:
            self._note_contact_gap("contact observation gap")
        if self.contacts is None or not fresh or self.contact_gaps:
            return None
        return self.contacts == 0

    def arrival(self, target, now):
        if self.truth is None or now >= self.truth_until:
            self.note_gap("missing endpoint ground truth")
            return None, None
        x, y, yaw = self.truth
        return (math.hypot(x - target[0], y - target[1]),
                abs(math.degrees(math.remainder(yaw - target[2], 2 * math.pi))))
