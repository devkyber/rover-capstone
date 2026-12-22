import json
import math
import os
import time
from types import SimpleNamespace

import pytest

from rover_autonomy.mission_recovery import (AutoResume, GoalRetry, ManoeuvreMemory, RetraceAlternatives,
                                             back_off_path, drive_reports_estop, drive_reports_wheel_motion, load,
                                             offset_path, same_content, save, snapshot)


@pytest.mark.parametrize("write,expected", [
    ({"request_moving": True, "moving": False}, False),
    ({"moving": True}, True),
    ({"moving": 1}, None),
    (None, None),
])
def test_wheel_motion_uses_the_successful_write_not_the_requested_command(write, expected):
    assert drive_reports_wheel_motion(json.dumps({"wheel_write": write})) is expected


def test_a_drive_only_pause_resumes_after_the_hold():
    r = AutoResume(hold_s=3.0)
    r.paused("drive", now=0.0)
    assert not r.due(1.0, False, False)          # drive still down
    assert not r.due(2.0, True, False)           # ready, hold starts
    assert not r.due(4.9, True, False)
    assert not r.due(5.0, False, False)          # dropped again: hold restarts
    assert not r.due(6.0, True, False)
    assert r.due(9.0, True, False)


@pytest.mark.parametrize("cause", ["estop", "operator"])
def test_estop_and_operator_pauses_need_resume(cause):
    r = AutoResume(hold_s=1.0)
    r.paused(cause, now=0.0)
    assert not any(r.due(t, True, False) for t in range(0, 100))


def test_an_estop_during_a_drive_pause_makes_it_manual():
    r = AutoResume(hold_s=1.0)
    r.paused("drive", now=0.0)
    assert not r.due(0.5, True, True)
    assert r.cause == "estop"
    assert not r.due(10.0, True, False)


def test_a_drive_that_keeps_failing_is_left_to_the_operator():
    r = AutoResume(hold_s=0.0 + 1.0, max_count=2, window_s=100.0)
    for t in (0.0, 10.0):
        r.paused("drive", now=t)
        assert r.due(t + 0.1, True, False) is False
        assert r.due(t + 1.2, True, False)
        r.resumed(t + 1.2)
    r.paused("drive", now=20.0)
    assert r.cause == "drive_manual"
    assert not r.due(30.0, True, False)
    r.paused("drive", now=200.0)                  # the window has passed
    assert r.cause == "drive"


def test_zero_hold_disables_auto_resume():
    r = AutoResume(hold_s=0.0)
    r.paused("drive", now=0.0)
    assert not r.due(100.0, True, False)


def test_drive_estop_parsing():
    assert drive_reports_estop(json.dumps({"ready": True, "estop": True}))
    assert not drive_reports_estop(json.dumps({"ready": True, "estop": False}))
    assert not drive_reports_estop("not json")
    assert not drive_reports_estop(None)



def test_goals_aborted_at_once_back_off_and_do_not_count():
    r = GoalRetry(quick_s=3.0, max_backoff_s=8.0, window_s=30.0)
    assert not r.failed(sent_at=0.0, now=0.5)            # Nav2 restarting: not a try
    assert not r.ready(1.0) and r.ready(1.5)              # 1 s back-off
    assert not r.failed(sent_at=1.5, now=1.6)
    assert not r.ready(3.5) and r.ready(3.6)              # 2 s
    assert not r.failed(sent_at=3.6, now=3.7)
    assert r.ready(7.7) and not r.ready(7.6)              # 4 s
    assert r.failed(sent_at=10.0, now=20.0)               # a real attempt counts and resets
    assert r.ready(20.0) and r.backoff == 1.0


def test_quick_failures_count_again_after_the_window():
    r = GoalRetry(quick_s=3.0, max_backoff_s=8.0, window_s=30.0)
    t, counted = 0.0, []
    while t < 60:
        counted.append(r.failed(sent_at=t, now=t + 0.1))
        t = r.not_before
    assert not counted[0] and any(counted)                # a goal Nav2 never accepts still fails

def record(**kw):
    base = dict(launch_id="L1", state="EXPLORE", paused_from=None, pause_cause=None, mission={"index": 0},
                home=(0.1, -0.2, 0.3), battery_rtb=False, goals_reached=4, goals_failed=1,
                blacklist=[[1.0, 2.0, 105.0, 1]], elapsed_s=42.0, now_mono=100.0)
    base.update(kw)
    return snapshot(**base)


def test_snapshot_comparison_ignores_the_clock():
    a = record()
    b = record(elapsed_s=50.0, now_mono=101.0)
    assert same_content(a, b)
    assert not same_content(a, record(goals_reached=5))
    assert not same_content(a, record(blacklist=[[1.0, 2.0, 105.0, 2]]))
    assert not same_content(a, None)


def test_checkpoint_round_trip_and_rejections(tmp_path):
    path = str(tmp_path / "state" / "mission.json")
    rec = record()
    save(path, rec)
    assert load(path, "L1", now_wall=rec["wall"] + 5) == json.loads(json.dumps(rec))
    assert load(path, "L2", now_wall=rec["wall"] + 5) is None        # another launch
    assert load(path, "", now_wall=rec["wall"] + 5) is None          # no id: never restore
    assert load(path, "L1", max_age_s=60, now_wall=rec["wall"] + 61) is None
    assert load(str(tmp_path / "missing.json"), "L1") is None
    with open(path, "w") as f:
        f.write("{truncated")
    assert load(path, "L1") is None
    save(path, dict(rec, version=99))
    assert load(path, "L1", now_wall=rec["wall"]) is None
    assert [n for n in os.listdir(tmp_path / "state") if n.endswith(".tmp")] == []


# ── mission node hooks ──────────────────────────────────────────────
@pytest.fixture
def mission_node_type():
    pytest.importorskip("rclpy")
    from rover_autonomy.mission_node import MissionNode

    return MissionNode


def node(MissionNode, **kw):
    n = SimpleNamespace(state="IDLE", mission=None, paused_from=None, goal=None, home=None, battery_rtb=False,
                        goals_reached=0, goals_failed=0, blacklist=[], started=None, detail="", events=[],
                        auto_resume=AutoResume(hold_s=3.0), estop=False, drive_estop=False,
                        drive_until=-math.inf, can_start=True, decisions=[])
    n.__dict__.update(kw)
    n.event = lambda text: n.events.append(text)
    n._can_start = lambda: n.can_start
    n._cancel_goal = lambda: None
    n.decide = lambda action, reason, **_: n.decisions.append((action, reason))
    n._pause_motion = lambda reason, cause="drive": MissionNode._pause_motion(n, reason, cause)
    n._resume = lambda text: MissionNode._resume(n, text)
    def run_tree(event):
        assert event == "drive"
        n.bt = SimpleNamespace(now=time.monotonic())
        MissionNode._check_drive_report(n)
    n._run_tree = run_tree
    return n


def test_a_respawned_node_continues_an_active_mission_once_the_drive_is_ready(mission_node_type):
    MissionNode = mission_node_type
    rec = json.loads(json.dumps(record(state="RETURN", mission={"points": [[0.1, -0.2, 0.3]], "loop": False,
                                                                  "index": 0}, battery_rtb=True)))
    n = node(MissionNode)
    MissionNode._restore(n, rec)
    assert (n.state, n.paused_from, n.home, n.battery_rtb) == ("PAUSED", "RETURN", (0.1, -0.2, 0.3), True)
    assert n.mission["points"] == [[0.1, -0.2, 0.3]] and n.goals_reached == 4
    assert n.blacklist and n.blacklist[0][3] == 1
    assert n.auto_resume.cause == "drive"
    r = n.auto_resume
    assert not r.due(0.0, True, False) and r.due(3.0, True, False)
    assert MissionNode._resume(n, "drive ready again") and n.state == "RETURN" and n.goal is None


def test_a_node_paused_by_the_operator_stays_paused_after_a_respawn(mission_node_type):
    MissionNode = mission_node_type
    rec = json.loads(json.dumps(record(state="PAUSED", paused_from="PATROL", pause_cause="operator",
                                       mission={"points": [[1, 1, None]], "loop": True, "index": 0})))
    n = node(MissionNode)
    MissionNode._restore(n, rec)
    assert (n.state, n.paused_from, n.auto_resume.cause) == ("PAUSED", "PATROL", "operator")
    assert "RESUME" in n.detail


def test_a_finished_mission_restores_only_home(mission_node_type):
    MissionNode = mission_node_type
    n = node(MissionNode)
    MissionNode._restore(n, json.loads(json.dumps(record(state="DONE", mission=None))))
    assert n.state == "IDLE" and n.mission is None and n.home == (0.1, -0.2, 0.3)


def test_an_estop_status_from_the_drive_is_not_auto_resumed(mission_node_type):
    MissionNode = mission_node_type
    n = node(MissionNode, state="EXPLORE")
    MissionNode._on_drive(n, SimpleNamespace(data=json.dumps({"ready": True, "estop": True})))
    assert n.state == "PAUSED" and n.auto_resume.cause == "estop"
    n2 = node(MissionNode, state="EXPLORE")
    MissionNode._on_drive(n2, SimpleNamespace(data=json.dumps({"ready": False, "estop": False})))
    assert n2.state == "PAUSED" and n2.auto_resume.cause == "drive"


def test_mission_pauses_on_critical_battery_and_never_auto_resumes():
    import json as _json
    from rover_autonomy.mission_recovery import drive_reports_battery_critical
    assert drive_reports_battery_critical(_json.dumps({"ready": True, "estop": False, "battery_critical": True}))
    assert not drive_reports_battery_critical(_json.dumps({"ready": True, "estop": False}))
    assert not drive_reports_battery_critical("garbage")
    r = AutoResume(hold_s=3.0)
    r.paused("battery", now=0)
    assert not any(r.due(now=t, drive_ok=True, estop=False) for t in range(0, 60, 5))


def test_a_battery_trip_turns_a_drive_pause_into_a_battery_pause(mission_node_type):
    MissionNode = mission_node_type
    n = node(MissionNode, state="EXPLORE")
    MissionNode._on_drive(n, SimpleNamespace(data=json.dumps({"ready": False, "estop": False})))
    assert n.state == "PAUSED" and n.auto_resume.cause == "drive"
    MissionNode._on_drive(n, SimpleNamespace(data=json.dumps({"ready": True, "estop": False,
                                                              "battery_critical": True})))
    assert n.state == "PAUSED" and n.auto_resume.cause == "battery"
    assert not any(n.auto_resume.due(t, True, False) for t in range(0, 60, 5))
    n2 = node(MissionNode, state="RETURN")
    MissionNode._on_drive(n2, SimpleNamespace(data=json.dumps({"ready": True, "estop": False,
                                                               "battery_critical": True})))
    assert n2.state == "PAUSED" and n2.auto_resume.cause == "battery" and n2.paused_from == "RETURN"


def test_quick_abort_is_judged_by_when_nav2_finished(mission_node_type):
    n = SimpleNamespace(result=(5, 6, 100.2), goal_seq=5, goal=(1, 2, 0), nav_intermediate=False)
    assert mission_node_type._take_result(n) == 6
    assert n.result_time == 100.2 and n.result is None
    r = GoalRetry(quick_s=3.0)
    assert not r.failed(sent_at=100.0, now=n.result_time)     # consumed late, finished at once


def test_a_failed_manoeuvre_repeats_only_after_new_pose_or_clearance_evidence():
    memory = ManoeuvreMemory()
    assert memory.allowed("slide", (0., 0., 0.))
    memory.failed("slide", (0., 0., 0.), clearance="map 7")
    assert not memory.allowed("slide", (.05, 0., .1), clearance="map 7")
    assert memory.allowed("other", (0., 0., 0.))
    assert memory.allowed("slide", (.12, 0., 0.), clearance="map 7")      # moved
    assert memory.allowed("slide", (0., 0., math.radians(20)), clearance="map 7")  # turned
    assert memory.allowed("slide", (0., 0., 0.), clearance="map 8")       # clearance changed


def test_offset_and_back_off_paths_leave_the_blocked_start_and_rejoin_the_driven_path():
    driven = [(0., 0., 0.), (.5, 0., 0.), (1., 0., 0.), (1.5, 0., 0.)]
    left, right = offset_path(driven, .3), offset_path(driven, -.3)
    assert left[0][:2] == pytest.approx((0., .3)) and right[0][:2] == pytest.approx((0., -.3))
    assert left[1][1] == pytest.approx(.15) and left[2][1] == pytest.approx(0.) and left[3] == driven[3]
    back = back_off_path(driven, (.02, .01, math.pi))
    assert back[0][:2] == pytest.approx((-.28, .01)) and back[1:] == driven


def test_retrace_tries_each_alternative_once_per_place_before_giving_up():
    choices = RetraceAlternatives()
    here = (1., 2., 0.)
    tried = []
    while (variant := choices.next(here, has_older=True)) is not None:
        tried.append(variant)
        choices.started(variant)
        choices.failed(here)
    assert tried == ["driven", "left", "right", "back_off", "older"]
    # Having moved, the driven path is evidence-backed again.
    assert choices.next((1.2, 2., 0.), has_older=False) == "driven"
    assert RetraceAlternatives().next(here, has_older=False) == "driven"
    capped = RetraceAlternatives(max_attempts=2)
    for x in (0., 1.):
        capped.started(capped.next((x, 0., 0.), True))
        capped.failed((x, 0., 0.))
    assert capped.next((5., 0., 0.), True) is None
    driven = [(0., 0., 0.), (1., 0., 0.)]
    assert RetraceAlternatives.path("older", driven, [(2., 0., 0.)], here) == [(2., 0., 0.)]
    assert RetraceAlternatives.path("driven", driven, None, here) == driven
