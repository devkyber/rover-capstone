#!/usr/bin/env python3
"""Run matched Ø200 Nav2 trials in a sourced, isolated Humble SIL workspace.

    python3 sim/navigation_matrix.py --seeds 23 53 --out logs/nav2-ab

Each cell starts fresh SLAM and Nav2, saves the bag, checks the live plugins,
and invokes tools/score_run.py. The same worlds and limits apply to every cell.
"""
import argparse
from contextlib import contextmanager
import itertools
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[1]
PLANNERS = {"grid": "nav2_smac_planner/SmacPlanner2D",
            "hybrid": "nav2_smac_planner/SmacPlannerHybrid"}
CONTROLLERS = {"rpp": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
               "mppi": "nav2_mppi_controller::MPPIController"}
CASES = {"mixed": ("terrain_crossing", "goreturn"), "stop": ("lab", "safety")}
# World, scenario and seed are part of the receipt, so before/after always
# share the noise stream and the physical course. Timeouts are per leg.
ROUND3 = {"lab:explore:7": 1500, "lab:explore:41": 1500,
          "warehouse:explore:7": 2400, "warehouse:explore:53": 2400,
          "terrain_crossing:explore:23": 1500, "terrain_crossing:explore:53": 1500,
          "terrain_crossing:goreturn:23": 115, "terrain_crossing:goreturn:53": 115,
          "lab:safety:7": 180, "lab:battery:41": 360}


def round3_trials(keys):
    for key in keys:
        world, scenario, seed = key.split(":")
        policies = [("cluster_tour", "early_backup")]
        if scenario == "explore":
            policies.insert(0, ("legacy", "early_backup"))
        elif scenario == "goreturn":
            policies.insert(0, ("cluster_tour", "standard"))
        for selection, recovery in policies:
            yield {"world": world, "case": scenario, "seed": int(seed), "planner": "grid",
                   "controller": "rpp", "recovery": recovery, "leg_timeout": ROUND3[key],
                   "initial_soc": .205 if scenario == "battery" else .9, "selection": selection}


def stop_launch(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=30)  # let the recorder close and index its MCAP
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


@contextmanager
def scenario_stack(path, arguments, scenario, world, timeout, environment):
    launch_log = path / "launch.log"
    for attempt in (1, 2):
        with launch_log.open("w") as log:
            proc = subprocess.Popen(["ros2", "launch", str(ROOT / "ros2_ws/src/rover_sim/test/fixtures/sim_fixture.launch.py"), *arguments],
                                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True, env=environment)
        try:
            with (path / "scenario.log").open("w") as trial:
                runner = subprocess.Popen(["ros2", "run", "rover_sim", "scenario", "--scenario", scenario,
                                           "--world", world, "--timeout", str(timeout), "--out", str(path),
                                           "--name", "trial", "--launch-log", str(launch_log)],
                                          stdout=trial, stderr=subprocess.STDOUT, start_new_session=True, env=environment)
                try:
                    status = runner.wait(timeout=(2 * timeout if scenario == "battery" else timeout) + 300)
                finally:
                    stop_launch(runner)
            if status == 0:
                yield
                return
            report = path / "trial.json"
            startup = json.loads(report.read_text()).get("startup_timeout") if report.is_file() else None
            if attempt == 2 or not startup:
                raise RuntimeError(startup or f"scenario runner failed in {path}")
        finally:
            stop_launch(proc)
        failed = path / "startup-attempt1"
        failed.mkdir()
        for name in ("launch.log", "scenario.log", "trial.json", "trial.png", "bags"):
            item = path / name
            if item.exists():
                item.rename(failed / name)
        print(f"{path.name}: {startup}. Restarting stack once.", flush=True)


def live_parameter(node, name):
    response = subprocess.run(["ros2", "param", "get", node, name],
                              capture_output=True, text=True, timeout=15, check=True)
    return response.stdout.strip().partition(":")[2].strip()


def read_depth_profile():
    """Read the child costmaps which own the plugins, after the measured leg."""
    profile = {}
    for scope in ("local_costmap", "global_costmap"):
        node = f"/{scope}/{scope}"
        profile[scope] = {name: yaml.safe_load(live_parameter(node, name)) for name in
                          ("plugins", "depth_objects.plugin", "depth_objects.enabled", "depth_objects.topic",
                           "depth_layer.enabled")}
    profile["collision_sources"] = yaml.safe_load(live_parameter("/collision_monitor", "observation_sources"))
    profile["use_depth_guard"] = yaml.safe_load(live_parameter("/escape", "use_depth_guard"))
    profile["require_floor_support"] = yaml.safe_load(live_parameter("/escape", "require_floor_support"))
    return profile


def check_depth_profile(profile):
    for scope in ("local_costmap", "global_costmap"):
        observed = profile[scope]
        plugins = observed["plugins"]
        if (not isinstance(plugins, list) or not {"depth_objects", "depth_layer"}.issubset(plugins)
                or observed["depth_objects.plugin"] != "rover_depth_layer::RetainedObstacleLayer"
                or observed["depth_objects.enabled"] is not True or observed["depth_layer.enabled"] is not True
                or observed["depth_objects.topic"] != "/depth/objects"):
            raise ValueError(f"{scope} has unexpected live D455 configuration: {observed}")
    sources = profile["collision_sources"]
    if (not isinstance(sources, list) or not {"scan", "depth"}.issubset(sources)
            or profile["require_floor_support"] is not False or profile["use_depth_guard"] is not True):
        raise ValueError(f"unexpected live collision monitor or selector configuration: {profile}")


def checkout_revision():
    if os.environ.get("SIM_SOURCE_SHA"):
        return os.environ["SIM_SOURCE_SHA"]
    try:
        git = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "HEAD"], capture_output=True,
                             text=True, timeout=5, check=True)
        return git.stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return None


def exposure_truth_gap(trial, card):
    """Verify that this live trial recorded the world and poses used to render its clouds."""
    observation = card["observation"]
    start, end = trial.get("measurement_start_ns"), trial.get("measurement_end_ns")
    if (type(start) is not int or type(end) is not int or start >= end
            or observation.get("bag_window_ns") != [start, end]):
        return "depth truth has no matching absolute scenario measurement window"
    if any("partial MCAP" in warning for warning in card.get("warnings", [])):
        return "depth truth recording is incomplete (partial MCAP)"
    audit = observation.get("depth_phantoms") or {}
    if audit.get("survey") != "recorded" or audit.get("world") != trial.get("world"):
        return "missing recorded depth survey for the measured world"
    for topic in ("/depth/collision", "/depth/obstacles"):
        stream = audit.get(topic, {})
        scored = stream.get("scored_frames", 0)
        empty = stream.get("empty_frames", 0)
        if not scored or stream.get("unscored_frames"):
            return f"{topic} is absent or has unscored clouds"
        nonempty = scored - empty
        exact = stream.get("nonempty_truth_matches", {}).get("exact exposure", 0)
        if topic == "/depth/collision" and not nonempty:
            return "no nonempty retained collision cloud to verify"
        if exact != nonempty:
            return f"{topic} has exact exposure truth for {exact}/{nonempty} nonempty clouds"
    return None


def apply_round3_gates(trial, card):
    """Join bag-only depth/motion measurements with the mission's own acceptance checks."""
    metrics = card["metrics"]
    def measured(name, predicate):
        value = metrics.get(name)
        return predicate(value) if type(value) in (int, float) and math.isfinite(value) else None

    truth_gap = exposure_truth_gap(trial, card)
    contact_evidence = (trial["checks"].get("no_contact"), measured("contacts", lambda x: x == 0))
    contact_gate = all(contact_evidence) if None not in contact_evidence else None
    if False in contact_evidence:
        contact_gate = False
    gates = {
        "no_contacts": contact_gate,
        "stopped_under_25_pct": measured("stopped_pct", lambda x: x < 25),
        "depth_truth_verified": True if truth_gap is None else None,
        "depth_phantoms": (card["observation"]["depth_phantoms"].get("gate_passed")
                           if truth_gap is None else None),
    }
    scenario = trial["scenario"]
    if scenario in ("explore", "goreturn", "battery"):
        gates["home_within_0_30_m"] = measured("home_error_m", lambda x: x <= .30)
        key = {"explore":"automatic_return", "battery":"battery_home_reached", "goreturn":"home_reached"}[scenario]
        gates[key] = trial["checks"].get(key)
    if scenario == "explore":
        gates["coverage_at_least_95_pct"] = measured("coverage_pct", lambda x: x >= 95)
    before = trial["evaluation"]
    trial.setdefault("scenario_evaluation", before)
    if truth_gap:
        gaps = trial.setdefault("evidence_gaps", [])
        if truth_gap not in gaps:
            gaps.append(truth_gap)
        trial.update(evaluation="inconclusive", success=False)
        card["observation"]["evidence_gaps"] = list(gaps)
    elif before != "inconclusive" and False in gates.values():
        trial.update(evaluation="failed", success=False)
    elif None in gates.values() and before == "passed":
        trial.update(evaluation="inconclusive", success=False)
    trial["round3_gates"] = gates
    card["observation"].update(round3_gates=gates, evaluation=trial["evaluation"])


def run(out, seed, case, planner, controller, recovery, leg_timeout,
        explore_policy="budget_and_gain", initial_soc=.9, world=None, selection="legacy", round3_gates=False):
    if world is None:
        world, scenario = ("lab", "explore") if case == "explore" else CASES[case]
    else:
        scenario = case
    timeout = 2 * leg_timeout if scenario == "goreturn" else leg_timeout
    label = f"{world}-{scenario}-s{seed}-{planner}-{controller}-{recovery}"
    if scenario == "explore":
        label += f"-{selection}-{explore_policy}-soc{initial_soc:g}"
    elif scenario == "battery":
        label += f"_soc{initial_soc:g}"
    path = out / label
    path.mkdir()  # never mix traces from two attempts
    arguments = ["vehicle:=d200", "axis_motion:=true", "cad_contacts:=true",
                 "record:=true", "use_depth:=true", "use_depth_costmap:=true",
                 "require_floor_support:=false", "footprint_padding:=0.0",
                 "local_inflation:=0.4", "global_inflation:=0.45", f"seed:={seed}",
                 f"world:={world}", f"planner:={planner}", f"controller:={controller}",
                 f"log_root:={path / 'bags'}", f"recovery:={recovery}",
                 f"frontier_selection:={selection}", f"explore_policy:={explore_policy}",
                 f"battery_start_soc:={initial_soc}"]
    if round3_gates:
        arguments.append("record_costmaps:=true")
    settings, gaps = {}, []
    revision = checkout_revision()
    environment = dict(os.environ)
    if revision:
        environment["SIM_SOURCE_SHA"] = revision
    try:
        with scenario_stack(path, arguments, scenario, world, timeout, environment):
            settings = {"planner": live_parameter("/planner_server", "GridBased.plugin"),
                        "controller": live_parameter("/controller_server", "FollowPath.plugin")}
            if scenario == "explore":
                settings["explore_policy"] = live_parameter("/mission", "explore_policy")
                settings["frontier_selection"] = live_parameter("/mission", "frontier_selection")
                if settings["explore_policy"] != explore_policy or settings["frontier_selection"] != selection:
                    raise RuntimeError(f"unexpected exploration policy in {path}: {settings}")
            primary = settings["controller"]
            if primary == "nav2_rotation_shim_controller::RotationShimController":
                primary = live_parameter("/controller_server", "FollowPath.primary_controller")
                settings["primary_controller"] = primary
            tree = ET.parse(live_parameter("/bt_navigator", "default_nav_to_pose_bt_xml"))
            settings["early_backup"] = tree.find(".//RecoveryNode[@name='FollowPath']/Fallback/BackUp") is not None
            if planner == "hybrid":
                settings["radius_m"] = float(live_parameter("/planner_server", "GridBased.minimum_turning_radius"))
                config = ROOT / "ros2_ws/src/rover_autonomy/test/fixtures/hybrid_planner.yaml"
                expected = yaml.safe_load(config.read_text())["planner_server"]["ros__parameters"]["GridBased"]
                if not math.isclose(settings["radius_m"], expected["minimum_turning_radius"], abs_tol=1e-9):
                    raise RuntimeError(f"unexpected live turning radius in {path}: {settings}")
            if (settings["planner"] != PLANNERS[planner] or primary != CONTROLLERS[controller] or
                    settings["early_backup"] != (recovery == "early_backup")):
                raise RuntimeError(f"live plugin mismatch in {path}: {settings}")
            settings["depth"] = read_depth_profile()
            check_depth_profile(settings["depth"])
    except (RuntimeError, OSError, subprocess.SubprocessError, ET.ParseError, ValueError, yaml.YAMLError) as exc:
        gaps.append(str(exc))
    (path / "settings.json").write_text(json.dumps(
        {"source_sha": revision, "launch_arguments": arguments, "live": settings,
         "verification_errors": list(gaps)}, indent=2))
    bags = list((path / "bags").glob("*/bag"))
    report = path / "trial.json"
    if report.is_file():
        result = json.loads(report.read_text())
    else:
        result = {"world": world, "scenario": scenario, "checks": {}, "metrics": {}, "evidence_gaps": []}
        gaps.append("scenario report unavailable")
    if len(bags) != 1:
        gaps.append(f"expected one boot bag, found {len(bags)}")
    if scenario == "explore" and not {"home_within_0_3_m", "coverage_at_least_95_pct",
                                      "no_contact", "automatic_return"} <= result["checks"].keys():
        gaps.append("exploration acceptance checks missing from installed scenario")
    result["seed"] = seed

    def mark_inconclusive(reasons):
        result.setdefault("scenario_evaluation", result.get("evaluation"))
        result.update(evaluation="inconclusive", success=False)
        result.setdefault("evidence_gaps", []).extend(reasons)

    if gaps:
        mark_inconclusive(gaps)
    report.write_text(json.dumps(result, indent=2))
    bag_args = ["--bag", str(bags[0])] if len(bags) == 1 else []
    scorer = [sys.executable, str(ROOT / "tools" / "score_run.py"), str(report),
              "--launch-log", str(path / "launch.log"), "--output", str(path / "score.json")]
    with (path / "score.log").open("w") as score_log:
        scored = subprocess.run([*scorer, *bag_args], stdout=score_log, stderr=subprocess.STDOUT)
        if scored.returncode:
            mark_inconclusive(["scorecard could not read the trial evidence (see score.log)"])
            report.write_text(json.dumps(result, indent=2))
            if bag_args:
                subprocess.run(scorer, stdout=score_log, stderr=subprocess.STDOUT, check=True)
            else:
                scored.check_returncode()
    if round3_gates:
        card_path = path / "score.json"
        card = json.loads(card_path.read_text())
        apply_round3_gates(result, card)
        report.write_text(json.dumps(result, indent=2))
        card_path.write_text(json.dumps(card, indent=2))
    print(path.name, result["evaluation"], result["checks"], flush=True)
    return result["evaluation"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--seeds", type=int, nargs="+")
    parser.add_argument("--cases", choices=CASES, nargs="+")
    parser.add_argument("--study", choices=["navigation", "recovery", "exploration", "round3"], default="navigation")
    parser.add_argument("--trial", choices=ROUND3, nargs="+", help="Round 3 world:scenario:seed cases")
    parser.add_argument("--list-trials", action="store_true", help="print the Round 3 launch matrix without ROS")
    parser.add_argument("--leg-timeout", default=115, type=int,
                        help="seconds for each outbound and home leg (115 matches the archived mixed run)")
    args = parser.parse_args()
    if args.list_trials:
        print(json.dumps(list(round3_trials(args.trial or ROUND3)), indent=2))
        return 0
    if args.out is None or (args.trial and args.study != "round3"):
        parser.error("--out is required for a run; --trial selects cases for --study round3")
    if args.study == "round3" and (args.seeds or args.cases):
        parser.error("Round 3 worlds and seeds are part of --trial world:scenario:seed")
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.setdefault("ROS_DOMAIN_ID", "79")
    path = args.out.resolve()
    path.mkdir(parents=True, exist_ok=True)
    if args.leg_timeout <= 0:
        parser.error("--leg-timeout must be positive")
    if args.study == "round3":
        passed = True
        for trial in round3_trials(args.trial or ROUND3):
            try:
                outcome = run(path, **trial, round3_gates=True)
            except (RuntimeError, OSError, subprocess.SubprocessError, ET.ParseError, ValueError) as exc:
                outcome = "inconclusive"
                print(f"{trial}: {exc}", file=sys.stderr, flush=True)
            passed &= outcome == "passed"
        return 0 if passed else 1
    if args.study == "exploration":
        outcomes = [run(path, seed, "explore", "grid", "rpp", "standard", 450, policy, soc)
                    for seed, soc, policy in itertools.product(
                        args.seeds or [41], (.9, .25), ("legacy", "budget", "gain", "budget_and_gain"))]
        return 0 if all(value == "passed" for value in outcomes) else 1
    profiles = (list(itertools.product(PLANNERS, CONTROLLERS, ["standard"])) if args.study == "navigation"
                else [("grid", "rpp", recovery) for recovery in ("standard", "early_backup")])
    outcomes = []
    for seed, case, profile in itertools.product(args.seeds or [23, 53], args.cases or CASES, profiles):
        outcomes.append(run(path, seed, case, *profile, args.leg_timeout))
    return 0 if all(value == "passed" for value in outcomes) else 1


if __name__ == "__main__":
    sys.exit(main())
