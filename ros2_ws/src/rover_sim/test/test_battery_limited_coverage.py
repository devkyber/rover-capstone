from rover_sim.scenario import battery_limited_coverage


def checks():
    return {"explore_completed": True, "coverage_at_least_95_pct": False,
            "home_within_0_3_m": True, "no_contact": True, "automatic_return": True}


def test_battery_return_replaces_coverage_target():
    c = battery_limited_coverage(checks(), "frontier round trips exceed battery range")
    assert "coverage_at_least_95_pct" not in c
    assert c["battery_limited_return"] is True
    assert c["home_within_0_3_m"] and c["no_contact"]


def test_other_reasons_keep_coverage_target():
    for reason in ("exploration complete", "operator request", None):
        c = battery_limited_coverage(checks(), reason)
        assert c["coverage_at_least_95_pct"] is False
        assert "battery_limited_return" not in c


def test_battery_return_still_needs_home_and_no_contact():
    c = checks(); c["no_contact"] = False
    c = battery_limited_coverage(c, "battery range reserved for the home path")
    assert not all(v is True for v in c.values())
