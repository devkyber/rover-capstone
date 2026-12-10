"""Independent simulator observations used for route acceptance, in the physical start frame."""
import math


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

    def begin(self):
        self.recording = True
        self.gaps.clear()
        self.saw_contact = bool(self.contacts)

    def note_gap(self, reason):
        if self.recording:
            self.gaps.add(reason)

    def observe_pose(self, pose, stamp_ns, clock_ns, now):
        age = (clock_ns - stamp_ns) * 1e-9
        if (stamp_ns <= self.truth_stamp or not -0.05 <= age < 0.5
                or not all(map(math.isfinite, pose))):
            self.truth_until = -math.inf
            self.note_gap("invalid or out-of-order ground truth")
            return
        if now > self.truth_until:
            self.note_gap("ground truth gap")
        self.truth, self.truth_stamp = pose, stamp_ns
        self.truth_until = now + 0.5 - max(0.0, age)

    def observe_contacts(self, status, clock_ns, now):
        count = status.get("contacts")
        # Earlier world nodes supplied only a cumulative counter at 2 Hz.
        stamp = status.get("stamp_ns", clock_ns)
        session = status.get("world_started_ns")
        if (type(count) is not int or count < 0 or type(stamp) is not int or stamp <= 0
                or not -0.05 <= (clock_ns - stamp) * 1e-9 < 1.5):
            self.contacts_until = -math.inf
            self.note_gap("invalid contact observation")
            return
        if now > self.contacts_until:
            self.note_gap("contact observation gap")
        if self.contacts is not None and (count < self.contacts or stamp <= self.contacts_stamp
                                          or self.session != session):
            self.note_gap("contact counter or source restarted")
        self.saw_contact |= count > 0
        self.contacts, self.contacts_stamp, self.session = count, stamp, session
        self.contacts_until = now + 1.5 - max(0.0, (clock_ns - stamp) * 1e-9)

    def ready(self, now):
        return now < min(self.truth_until, self.contacts_until)

    def no_contact(self, now):
        if self.saw_contact:
            return False
        if now >= self.contacts_until:
            self.note_gap("contact observation gap")
        if self.contacts is None or now >= self.contacts_until or self.gaps:
            return None
        return self.contacts == 0

    def arrival(self, target, now):
        if self.truth is None or now >= self.truth_until:
            self.note_gap("missing endpoint ground truth")
            return None, None
        x, y, yaw = self.truth
        return (math.hypot(x - target[0], y - target[1]),
                abs(math.degrees(math.remainder(yaw - target[2], 2 * math.pi))))
