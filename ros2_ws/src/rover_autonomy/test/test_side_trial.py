import time
from types import SimpleNamespace as NS
import pytest
from rover_autonomy.side_trial import Trials, station


def trial_setup(root):
    t = Trials(root)
    t.tick("IDLE", (0, 0, 0), time.monotonic())
    return t


def test_no_mode_leak(tmp_path):
    t = trial_setup(tmp_path)
    station("ab_A", tmp_path)
    assert not t.consume("EXPLORE", (0, 0, 0), None, 1)
    assert not t.consume("GOTO", (0, 0, 0), (2, 0, None), 2)
    station("ab_A", tmp_path)
    assert station("ab_off", tmp_path)["next"] is None
    assert t.run is None
    station("ab_A", tmp_path)
    assert not trial_setup(tmp_path).consume("GOTO", (0, 0, 0), (2, 0, None), 2)


def test_trial_compare(tmp_path, monkeypatch):
    clock = [100.]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    t = trial_setup(tmp_path)
    p = (0,0,0)
    for mode, end in (("A","FAILED"), ("B","DONE"), ("A","PAUSED")):
        assert station("ab_"+mode, tmp_path)["next"] == mode
        now = time.monotonic()
        assert t.consume("GOTO",p,(1,0,None),now) == mode
        for i in range(1,6):
            clock[0] = now+i*.5
            t.tick("GOTO",p,now+i*.5)
        assert "error" in station("ab_B",tmp_path)
        t.avoid("slides",p,now+1)
        t.avoid("slides",p,now+2)
        for j in range(1,5):
            clock[0] = now+2.5+j*.5
            t.tick(end if j == 4 else "GOTO",(j*.25,0,0),now+2.5+j*.5)
        assert t.run is None
    rows = station("ab_status",tmp_path)["rows"]
    assert [r["success"] for r in rows] == ["0","1",""]
    assert rows[2]["valid"] == "0"
    assert rows[0]["arrival_s"] == ""
    assert float(rows[1]["arrival_s"]) == 4.5
    assert float(rows[1]["distance_m"]) == 1
    assert float(rows[0]["stalled_s"]) == 2.5
    assert rows[1]["repeats"] == "1"


def test_only_baseline_goto_skips_side():
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import baseline, MissionNode
    n = NS(state="GOTO",mission={"side_trial":"A"})
    assert baseline(n) and MissionNode._try_local_exit(n, 0.) is False
    for state in ("EXPLORE","RETURN","PATROL"):
        n.state = state
        assert not baseline(n)
    n.state = "GOTO"
    for mode in (None, "B"):
        n.mission = {"side_trial":mode}
        assert not baseline(n)


def test_missing_data_excluded(tmp_path, monkeypatch):
    t = trial_setup(tmp_path)
    station("ab_A",tmp_path)
    now = time.monotonic()
    t.consume("GOTO",(0,0,0),(1,0,None),now)
    t.tick("GOTO",None,now+.5)
    t.tick("DONE",(1,0,0),now+1.)
    monkeypatch.setattr(time, "monotonic", lambda: now+1.1)
    assert station("ab_status",tmp_path)["rows"][0]["valid"] == "0"
