import math

from rover_drive.controller import VEL_TO_RADS
from rover_sim.trial_evidence import MotionEvidence, TrialEvidence, exploration_checks, flip_wheels_moving


NS = 1_000_000_000


def test_flip_wheel_evidence_ignores_one_count_jitter():
    assert flip_wheels_moving([0., -VEL_TO_RADS, VEL_TO_RADS, 0.]) is False
    assert flip_wheels_moving([0., 0., -2 * VEL_TO_RADS, 0.]) is True
    assert flip_wheels_moving([0.] * 3) is None
    assert flip_wheels_moving([0., 0., 0., math.nan]) is None


def test_exploration_limits_use_unrounded_truth_and_missing_evidence_is_inconclusive():
    assert all(exploration_checks(True, 9500, 10000, .30, True).values())
    for observed, reachable, error, contact, key in [
        (9499, 10000, .299, True, "coverage_at_least_95_pct"),
        (9500, 10000, .30001, True, "home_within_0_3_m"),
        (9500, 10000, .30, False, "no_contact"),
    ]:
        assert exploration_checks(True, observed, reachable, error, contact)[key] is False
    missing = exploration_checks(False, None, 0, None, None)
    assert missing == {"explore_completed": False, "coverage_at_least_95_pct": None,
                       "home_within_0_3_m": None, "no_contact": None}


def populate():
    evidence = TrialEvidence()
    evidence.observe_pose((0., 0., 0.), NS, NS, 1.)
    evidence.observe_contacts({"contacts": 0, "stamp_ns": NS, "world_started_ns": 23}, NS, 1.)
    assert evidence.ready(1.)
    evidence.begin()
    return evidence


def test_truth_uses_unrounded_errors_in_the_physical_start_frame():
    evidence = populate()
    evidence.observe_pose((0.1504, 0., math.radians(10.04)), 2*NS, 2*NS, 1.1)
    distance, heading = evidence.arrival((0., 0., 0.), 1.1)
    assert distance > .15 and heading > 10.
    assert evidence.arrival((0., 0., 0.), 1.61) == (None, None)


def test_commanded_landing_requires_current_truth_and_a_new_completed_flip():
    evidence = populate()
    command_stamp = NS - 10
    status = {"inverted": True, "flipping": False,
              "last_flip": {"landed_stamp_ns": NS, "cause": "command"}}
    assert evidence.landed(status, True, command_stamp, 1.1) == NS
    assert evidence.landed(status, True, NS + 1, 1.1) is None
    assert evidence.landed(status, False, command_stamp, 1.1) is None
    assert evidence.landed(dict(status, flipping=True), True, command_stamp, 1.1) is None
    assert evidence.landed(status, True, command_stamp, 1.6) is None


def test_legacy_counter_and_missing_or_wrong_types():
    evidence = TrialEvidence()
    assert evidence.no_contact(1.) is None
    evidence.observe_contacts({"contacts": 0}, NS, 1.)
    evidence.begin()
    assert evidence.no_contact(1.1) is True
    for value in (None, True, -1, "0"):
        evidence.observe_contacts({"contacts": value}, 2*NS, 2.)
        assert evidence.no_contact(2.) is None


def test_cumulative_counter_recovers_transport_gap_and_requires_terminal_coverage():
    evidence = populate()
    evidence.observe_contacts({"contacts": 0, "stamp_ns": 2*NS, "world_started_ns": 23}, 4*NS, 4.)
    assert not evidence.ready(4.)
    assert not evidence.gaps
    assert evidence.contact_delivery["late cumulative snapshot"] == 1
    evidence.observe_contacts({"contacts": 0, "stamp_ns": 4*NS, "world_started_ns": 23}, 4*NS, 4.)
    assert evidence.no_contact(4., through_ns=4*NS) is True
    assert evidence.no_contact(4., through_ns=4*NS + 1) is None
    assert "contact observation gap" in evidence.gaps


def test_legacy_counter_without_source_identity_cannot_fill_a_past_gap():
    evidence = TrialEvidence()
    evidence.observe_contacts({"contacts": 0}, NS, 1.)
    evidence.begin()
    evidence.observe_contacts({"contacts": 0}, 4*NS, 4.)
    assert evidence.no_contact(4.) is None
    assert "contact observation gap" in evidence.gaps


def test_observed_contact_survives_source_reset():
    evidence = populate()
    evidence.observe_contacts({"contacts": 1, "stamp_ns": 2*NS, "world_started_ns": 23}, 2*NS, 2.)
    evidence.observe_contacts({"contacts": 0, "stamp_ns": 3*NS, "world_started_ns": 24}, 3*NS, 3.)
    assert evidence.no_contact(3.) is False
    assert "contact counter or source restarted" in evidence.gaps


def test_duplicate_truth_and_stale_contact_timestamp_are_unusable():
    evidence = populate()
    evidence.observe_pose((0., 0., 0.), NS, NS, 1.1)
    assert evidence.arrival((0., 0., 0.), 1.1) == (None, None)
    evidence.observe_contacts({"contacts": 0, "stamp_ns": NS, "world_started_ns": 23}, 3*NS, 3.)
    assert evidence.no_contact(3.) is None


def test_delayed_delivery_does_not_invent_a_gap_in_source_samples():
    evidence = populate()
    assert evidence.observe_pose((0., 0., 0.), NS + 100_000_000, 2*NS, 2.)
    assert not evidence.ready(2.) and not evidence.gaps
    assert evidence.truth_issues["late ground truth delivery"] == 1
    evidence.observe_pose((0.1, 0., 0.), 2*NS, 2*NS, 2.1)
    assert "ground truth source gap" in evidence.gaps
    assert evidence.no_contact(2.1) is True
    assert math.isclose(evidence.max_truth_interval_s, .9)


def test_motion_metrics_use_truth_intervals_and_count_distinct_braking_events():
    motion = MotionEvidence()
    for i, speed in enumerate([0.20, 0.15, 0.10, 0.10, 0.0, 0.0, 0.0]):
        motion.observe_twist(i * 100_000_000, speed, 0.0, 0.2 if i == 5 else 0.0, settling=i == 4)
    motion.observe_twist(2_000_000_000, 0.0, 0.0, 0.0)  # no time credited across a gap
    motion.interrupt()
    motion.observe_twist(2_100_000_000, 0.0, 0.0, 0.0)
    motion.observe_clearance(0.01, False)
    assert motion.metrics()["min_person_clearance_m"] is None
    motion.observe_clearance(0.72, True)
    motion.observe_clearance(None, True)
    motion.observe_clearance(0.38, True)
    assert motion.metrics() == {"stop_time_fraction": 0.1667, "stop_time_fraction_outside_arrival": 0.,
                                "motion_truth_coverage": .3, "motion_truth_missing_s": 1.4,
                                "hard_decelerations": 1, "min_person_clearance_m": 0.38, "time_to_goal_s": None}


def test_braking_ignores_controller_step_ripple_and_counts_real_speed_loss():
    motion = MotionEvidence()
    for i in range(500):
        speed = 0. if i == 250 else .10 + .015 * (i // 5 % 2)
        motion.observe_twist(i * 20_000_000, speed, 0., 0.)
    assert motion.metrics()["hard_decelerations"] == 0
    for i in range(500, 560):
        motion.observe_twist(i * 20_000_000, .10 if i // 15 % 2 else 0., 0., 0.)
    assert motion.metrics()["hard_decelerations"] == 2


def test_time_to_goal_requires_a_new_goto_arrival():
    motion = MotionEvidence()
    motion.request("goto", 4.0, reached=2)
    motion.observe_goal({"state": "DONE", "detail": "goal reached", "reached": 2}, 5.0)
    motion.observe_goal({"state": "DONE", "detail": "home reached", "reached": 3}, 6.0)
    assert motion.metrics()["time_to_goal_s"] is None
    motion.observe_goal({"state": "DONE", "detail": "goal reached", "reached": 3}, 6.5)
    motion.request("home", 7.0, reached=3)
    assert motion.metrics()["time_to_goal_s"] == 2.5
