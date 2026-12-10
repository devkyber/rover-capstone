import math

from rover_sim.trial_evidence import TrialEvidence


NS = 1_000_000_000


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


def test_legacy_counter_and_missing_or_wrong_types():
    evidence = TrialEvidence()
    assert evidence.no_contact(1.) is None
    evidence.observe_contacts({"contacts": 0}, NS, 1.)
    evidence.begin()
    assert evidence.no_contact(1.1) is True
    for value in (None, True, -1, "0"):
        evidence.observe_contacts({"contacts": value}, 2*NS, 2.)
        assert evidence.no_contact(2.) is None


def test_late_status_cannot_fill_a_past_gap():
    evidence = populate()
    evidence.observe_contacts({"contacts": 0, "stamp_ns": 4*NS, "world_started_ns": 23}, 4*NS, 4.)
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
