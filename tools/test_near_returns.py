from near_returns import correlate


def test_match_does_not_infer_zero_or_cross_mission_boundaries():
    ms = 1_000_000
    scans = [(t * ms, True) for t in (0, 50, 300, 600, 800, 910, 1040)]
    states = [(50*ms, "EXPLORE", "follow"), (900*ms, "EXPLORE", "follow"),
              (1000*ms, "RETURN", None)]
    commands = [(250*ms, "translate"), (501*ms, "zero"), (600*ms, "rotate"),
                (1010*ms, "translate")]
    data = correlate(scans, states, commands)
    assert data["band_hit"]["commands"] == {"translate": 1, "rotate": 1, "missing": 3}
    assert data["band_hit"]["reasons"] == {"follow": 5}


def test_prior_hit_and_gaps_are_distinct_from_clear():
    period = 100_000_000
    scans = [(k * period, k == 1) for k in range(21) if k not in (14, 15, 16)]
    states = [(k * period, "EXPLORE", "no route") for k in (10, 20)]
    data = correlate(scans, states, [])
    assert data["band_clear"]["no_route_recent"] == {"hit": 2, "clear": 2, "unknown": 2}


def test_stale_status_is_not_exploration():
    data = correlate([(800_000_000, False)], [(0, "EXPLORE", None)], [])
    assert not data["band_clear"]["commands"]
