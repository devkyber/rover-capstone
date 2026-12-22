"""Pairing never substitutes future captures or stale delivery for evidence."""
from paired_depth_replay import causal_capture


def test_latest_capture_wins_over_late_receipt_of_an_older_image():
    assert causal_capture([(100, 90), (120, 80)], 125, 50) == (100, 90)


def test_capture_and_receipt_must_both_precede_command():
    assert causal_capture([(100, 90), (120, 110)], 115, 50) == (100, 90)
    assert causal_capture([(100, 130)], 115, 50) is None


def test_age_boundary_and_pre_recording_commands_stay_excluded():
    assert causal_capture([(100, 90)], 139, 50) == (100, 90)
    assert causal_capture([(100, 90)], 140, 50) is None
    assert causal_capture([(100, 90)], 99, 50) is None
