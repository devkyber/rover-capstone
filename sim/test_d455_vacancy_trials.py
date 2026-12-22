"""Regression for the crossing and sensor blackout in the offline camera simulator."""
from d455_vacancy_trials import run
import pytest


@pytest.mark.parametrize("seed", [142, 285])
def test_parked_box_keeps_its_cells_as_person_walks_past(seed):
    counts = run(seed, delayed_walk=True)
    assert counts["static_before_crossing"] > 0
    assert counts["static_lost_during_crossing"] == 0
    assert counts["static_at_blackout"] == counts["static_remain"]
    assert counts["static_at_blackout"] > 0 and counts["static_multiview"] == 0
    assert counts["static_motion_timed"] == 0
    assert counts["moving_cells_at_blackout"] > 0
    assert counts["moving_cells_left"] == 0

@pytest.mark.parametrize("fixture", ["low", "tall"])
def test_a_newly_revealed_fixture_keeps_its_measured_occupancy(fixture):
    counts = run(1, reveal=fixture)
    assert counts["static_before_crossing"] == 0
    assert counts["static_at_blackout"] > 0
    assert counts["static_at_blackout"] == counts["static_remain"]
    assert counts["moving_cells_at_blackout"] > 0 and counts["moving_cells_left"] == 0


def test_revealed_box_keeps_corroborated_cells_across_camera_translation():
    counts = run(1, reveal="low", corroborate=True)
    assert counts["static_multiview"] > 0
    assert counts["static_multiview_remain"] == counts["static_multiview"]
    assert counts["static_motion_timed"] == 0
