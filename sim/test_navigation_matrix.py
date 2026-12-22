"""Round 3 repeats identical seed/world pairs and surfaces unreadable evidence."""
import json
from pathlib import Path
import subprocess

import pytest

import navigation_matrix as matrix


def depth_values():
    return {"plugins": "['obstacle_layer', 'depth_layer', 'depth_objects', 'inflation_layer']",
            "depth_objects.plugin": "rover_depth_layer::RetainedObstacleLayer",
            "depth_objects.enabled": "True", "depth_objects.topic": "/depth/objects", "depth_layer.enabled": "True",
            "observation_sources": "['scan', 'depth']", "require_floor_support": "False", "use_depth_guard": "True"}


@pytest.mark.parametrize(("node", "key", "wrong"), [
    ("/global_costmap/global_costmap", "depth_objects.enabled", "False"),
    ("/local_costmap/local_costmap", "plugins", "['obstacle_layer', 'inflation_layer']"),
    ("/escape", "require_floor_support", "True"),
    ("/collision_monitor", "observation_sources", "['scan']"),
])
def test_score_requires_merged_depth_configuration(monkeypatch, node, key, wrong):
    def read(name, param):
        return wrong if (name, param) == (node, key) else depth_values()[param]
    monkeypatch.setattr(matrix, "live_parameter", read)
    with pytest.raises(ValueError):
        matrix.check_depth_profile(matrix.read_depth_profile())


def test_round3_comparisons_change_one_policy_at_a_time():
    trials = list(matrix.round3_trials(matrix.ROUND3))
    assert len(trials) == 18
    for key in matrix.ROUND3:
        group = list(matrix.round3_trials([key]))
        first = group[0]
        assert first["planner"] == "grid" and first["controller"] == "rpp"
        if first["case"] in ("explore", "goreturn"):
            assert len(group) == 2
            assert {k for k in first if first[k] != group[1][k]} == {
                "selection" if first["case"] == "explore" else "recovery"}
        else:
            assert len(group) == 1


def measured_trial_and_card():
    stream = {"scored_frames": 3, "empty_frames": 1, "unscored_frames": {},
              "nonempty_truth_matches": {"exact exposure": 2}}
    audit = {"gate_passed": True, "survey": "recorded", "world": "lab",
             "/depth/collision": dict(stream), "/depth/obstacles": dict(stream)}
    trial = {"scenario": "explore", "world": "lab", "checks": {"automatic_return": True, "no_contact": True},
             "measurement_start_ns": 10, "measurement_end_ns": 20, "evaluation": "passed", "success": True}
    card = {"metrics": {"contacts": 0, "stopped_pct": 12., "home_error_m": .3, "coverage_pct": 95.},
            "observation": {"bag_window_ns": [10, 20], "depth_phantoms": audit}}
    return trial, card


@pytest.mark.parametrize("stopped,phantoms,expected", [(24.99, True, "passed"),
    (25., True, "failed"), (12., False, "failed"), (12., None, "inconclusive")])
def test_round3_requires_bag_motion_and_phantom_evidence(stopped, phantoms, expected):
    trial, card = measured_trial_and_card()
    card["metrics"]["stopped_pct"] = stopped
    card["observation"]["depth_phantoms"]["gate_passed"] = phantoms
    matrix.apply_round3_gates(trial, card)
    assert trial["scenario_evaluation"] == "passed" and trial["evaluation"] == expected
    assert trial["success"] == (expected == "passed")
    assert card["observation"]["round3_gates"] == trial["round3_gates"]


@pytest.mark.parametrize("gap", ["legacy survey", "wrong world", "wrong window", "partial bag", "missing topic",
                                 "interpolated retained", "interpolated current", "unscored", "empty retained"])
def test_official_round3_requires_recorded_world_and_every_nonempty_exposure(gap):
    trial, card = measured_trial_and_card()
    audit = card["observation"]["depth_phantoms"]
    if gap == "legacy survey":
        audit["survey"] = "legacy matched world definition"
    elif gap == "wrong world":
        audit["world"] = "warehouse"
    elif gap == "wrong window":
        card["observation"]["bag_window_ns"] = "whole bag"
    elif gap == "partial bag":
        card["warnings"] = ["run.mcap: partial MCAP (EOFError), scored readable samples."]
    elif gap == "missing topic":
        del audit["/depth/obstacles"]
    elif gap == "unscored":
        audit["/depth/collision"]["unscored_frames"] = {"unbracketed ground truth or people": 1}
    elif gap == "empty retained":
        audit["/depth/collision"].update(empty_frames=3, nonempty_truth_matches={})
    else:
        topic = "/depth/collision" if gap == "interpolated retained" else "/depth/obstacles"
        audit[topic]["nonempty_truth_matches"] = {"exact exposure": 1, "interpolated": 1}
    # Preserve an observed miss while withholding attribution to this candidate.
    card["metrics"]["stopped_pct"] = 80.
    matrix.apply_round3_gates(trial, card)
    assert trial["evaluation"] == "inconclusive" and not trial["success"]
    assert trial["round3_gates"]["depth_truth_verified"] is None
    assert trial["round3_gates"]["depth_phantoms"] is None
    assert audit["gate_passed"] is True and trial["round3_gates"]["stopped_under_25_pct"] is False
    assert trial["evidence_gaps"] == card["observation"]["evidence_gaps"]


def test_empty_current_views_need_no_pose_when_retained_points_were_verified():
    trial, card = measured_trial_and_card()
    card["observation"]["depth_phantoms"]["/depth/obstacles"].update(empty_frames=3, nonempty_truth_matches={})
    matrix.apply_round3_gates(trial, card)
    assert trial["evaluation"] == "passed"


@pytest.mark.parametrize("scenario_result,observed,gate", [
    (None, 0, None), (True, None, None), (None, 1, False), (False, 0, False), (True, 0, True)])
def test_no_contacts_needs_continuous_evidence_to_certify_zero(scenario_result, observed, gate):
    trial, card = measured_trial_and_card()
    trial["checks"]["no_contact"] = scenario_result
    card["metrics"]["contacts"] = observed
    matrix.apply_round3_gates(trial, card)
    assert trial["round3_gates"]["no_contacts"] is gate
    assert card["metrics"]["contacts"] is observed


def test_no_mission_measurement_remains_inconclusive():
    trial = {"scenario":"explore", "checks":{"automatic_return":False}, "evaluation":"inconclusive", "success":False}
    card = {"metrics":{"contacts":0, "stopped_pct":100.}, "observation":{}}
    matrix.apply_round3_gates(trial, card)
    assert trial["evaluation"] == "inconclusive"


def test_bad_bag_preserves_report_and_writes_inconclusive_score(tmp_path, monkeypatch):
    class Process:
        def __init__(self, args, **kwargs):
            if args[1] == "run":
                path = Path(args[args.index("--out") + 1])
                (path / "bags" / "boot" / "bag").mkdir(parents=True)
                (path / "trial.json").write_text(json.dumps({"scenario": "goreturn", "world": "terrain_crossing",
                    "metrics": {}, "checks": {"home_reached": True}, "evaluation": "passed", "success": True}))

        def wait(self, **kwargs):
            return 0

        def poll(self):
            return 0

    tree = tmp_path / "bt.xml"
    tree.write_text("<root/>")
    values = {**depth_values(), "GridBased.plugin": matrix.PLANNERS["grid"], "FollowPath.plugin": matrix.CONTROLLERS["rpp"],
              "default_nav_to_pose_bt_xml": str(tree)}
    real_run = subprocess.run

    def score(args, **kwargs):
        if "--bag" in args:
            return subprocess.CompletedProcess(args, 2)
        return real_run(args, **kwargs)

    # Patch matrix's subprocess reference without changing the real scorer.
    from types import SimpleNamespace
    monkeypatch.setattr(matrix, "subprocess", SimpleNamespace(
        Popen=Process, run=score, STDOUT=subprocess.STDOUT, TimeoutExpired=subprocess.TimeoutExpired,
        SubprocessError=subprocess.SubprocessError))
    monkeypatch.setenv("SIM_SOURCE_SHA", "test")
    monkeypatch.setattr(matrix, "live_parameter", lambda node, name: values[name])
    assert matrix.run(tmp_path, 23, "goreturn", "grid", "rpp", "standard", 115, world="terrain_crossing") == "inconclusive"
    receipt = next(tmp_path.glob("*/trial.json"))
    report = json.loads(receipt.read_text())
    assert report["scenario_evaluation"] == "passed" and not report["success"]
    settings = json.loads(receipt.with_name("settings.json").read_text())
    assert not settings["verification_errors"]
    assert "require_floor_support:=false" in settings["launch_arguments"]
    card = json.loads(receipt.with_name("score.json").read_text())
    assert card["observation"]["evaluation"] == "inconclusive" and card["observation"]["command_chain"] is None
