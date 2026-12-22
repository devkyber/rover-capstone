"""Capture-time landing and mission wait bookkeeping, without ROS."""

RECOVERY_DECIDER = "flip_localization"
VERIFICATION_DECIDER = "flip_localization/verify"
FIT_CHECK_PERIOD_S = 1.0
LANDING_TIMEOUT_S = 2.5
SLAM_NATIVE_TF_TOPIC = "/slam_toolbox/native_tf"


class Landing:
    def __init__(self):
        self.stamp = 0
        self.face = None
        self.unsettled = False

    def observe(self, stamp, face):
        """Return a landing stamp, or None. Face is None while turning over."""
        if stamp <= self.stamp:
            return None
        self.stamp = stamp
        if face is None:
            self.unsettled = True
            return None
        landed = self.unsettled or (self.face is not None and self.face != face)
        self.unsettled, self.face = False, face
        return stamp if landed else None


class FlipGoalWait:
    def __init__(self):
        self.landing = Landing()
        self.pending = self.applied = self.checked = None
        self.deadline = 0.

    def observe(self, stamp, face, now):
        landed = self.landing.observe(stamp, face)
        if landed is not None:
            self.pending, self.applied = landed, None
            self.deadline = now + LANDING_TIMEOUT_S

    def result(self, landing_stamp, applied_stamp):
        if self.pending is not None and landing_stamp == self.pending:
            if applied_stamp is None:
                self.pending = None
            else:
                self.applied = applied_stamp

    def correction_to_check(self, now, pose_stamp):
        if (self.pending is not None and now < self.deadline and self.checked != self.pending
                and self.applied is not None and pose_stamp is not None and pose_stamp >= self.applied):
            return self.applied
        return None

    def blocks_dispatch(self, now, pose_stamp):
        applied = self.applied is not None and pose_stamp is not None and pose_stamp >= self.applied
        return self.pending is not None and now < self.deadline and not applied

    def waiting(self, now, pose_stamp):
        if not self.blocks_dispatch(now, pose_stamp):
            self.pending = None
        return self.pending is not None
