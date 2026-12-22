import json

import pytest

from rover_drive.battery_guard import BatteryGuard, cell_voltage


def test_sag_shorter_than_hold_does_not_trip():
    g = BatteryGuard(3.3, hold_s=5.0)
    assert not feed(g, 3.25, 0.0, 4.0)
    assert not g.update(3.6, now=4.5)           # recovered before 5 s
    assert not feed(g, 3.25, 5.0, 9.5)          # a new 5 s hold starts at 5 s


def feed(g, v, t0, t1, dt=0.5):
    t = t0
    while t <= t1 + 1e-9:
        g.update(v, now=t)
        t += dt
    return g.critical


def test_sustained_low_trips_and_latches_until_charged():
    g = BatteryGuard(3.3, hold_s=5.0, clear_cell_v=3.5, clear_s=10.0)
    assert not feed(g, 3.2, 0.0, 4.5)
    assert feed(g, 3.2, 5.0, 5.0)
    assert feed(g, 3.45, 5.5, 20.0)             # resting rebound below 3.5 keeps it
    assert feed(g, 3.6, 20.5, 30.0)             # 9.5 s at 3.6 V
    assert not feed(g, 3.6, 30.5, 30.5)         # 10 s at 3.5 V or more: charged or swapped


def test_missing_or_bad_reading_changes_nothing():
    g = BatteryGuard()
    assert feed(g, 3.1, 0.0, 6.0)
    for bad in (None, float("nan"), 0.0, 9.0, True):
        assert g.update(bad, now=100) is True
    assert g.update(3.6, fresh=False, now=101) is True
    fresh = BatteryGuard()
    assert fresh.update(None, now=0) is False


def test_cell_voltage_parsing():
    ok = json.dumps({"status": "ok", "battery": {"v": 19.5, "cell_v": 3.25}})
    assert cell_voltage(ok) == (pytest.approx(3.25), True)
    stale = json.dumps({"status": "ok", "age_ms": 2000, "battery": {"cell_v": 3.25}})
    assert cell_voltage(stale) == (pytest.approx(3.25), False)
    assert cell_voltage(json.dumps({"status": "lost", "battery": None})) == (None, False)
    assert cell_voltage("not json") == (None, False)
    with pytest.raises(ValueError):
        BatteryGuard(3.6, clear_cell_v=3.5)


def test_telemetry_gaps_restart_the_timers():
    g = BatteryGuard(3.3, hold_s=5.0, clear_cell_v=3.5, clear_s=10.0, max_gap_s=1.0)
    g.update(3.2, now=0.0)
    assert not g.update(3.2, now=5.0)            # one sample, silence, one sample: no trip
    for t in (5.5, 6.0, 7.0, 8.0, 9.0, 10.0):
        g.update(3.2, now=t)
    assert g.critical                             # 5 s of continuous 2 Hz readings
    g.update(3.6, now=11.0)
    assert g.update(3.6, now=21.0)                # gap: the clear hold restarts
    for t in range(22, 33):
        g.update(3.6, now=float(t))
    assert not g.critical
    g.update(3.2, now=40.0); g.update(3.2, fresh=False, now=40.5)
    for t in (41.0, 42.0, 43.0, 44.0, 45.0):
        g.update(3.2, now=t)
    assert not g.critical                         # stale reading restarted the hold at 41 s
    g.update(3.2, now=46.0)
    assert g.critical
