"""Scenario-only Nav2 comparisons and sensor-loss injection. Source-tree fixture."""
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from rover_drive.bringup import runtime_environment
from rover_sim.bringup import simulation_nodes

OVERLAYS = Path(__file__).resolve().parents[3] / "rover_autonomy" / "test" / "fixtures"
DEFAULTS = {
    "world": "lab", "map": "", "seed": "7", "battery_start_soc": "0.9",
    "use_depth": "true", "use_depth_costmap": "true", "use_terrain_caution": "false",
    "controller": "mppi", "planner": "grid", "recovery": "early_backup",
    "explore_policy": "budget_and_gain", "frontier_selection": "cluster_tour",
    "explore_alt_viewpoints": "false", "axis_motion": "auto", "cad_contacts": "true",
    "degrade_inverted_lidar": "false",
    "footprint_padding": "0.02", "local_inflation": "0.5", "global_inflation": "0.6",
    "require_floor_support": "false", "unknown_floor_speed": "",
    "tyre_filter_mode": "world_only", "vehicle": "configured", "record": "true", "record_costmaps": "false",
    "log_root": "~/rover-capstone/logs/sim_runs",
}
CHOICES = {
    "controller": ["mppi", "rpp"], "planner": ["grid", "hybrid"],
    "recovery": ["early_backup", "standard"], "axis_motion": ["auto", "true", "false"],
    "vehicle": ["configured", "d200"],
}


def _fixture(context):
    values = {key: LaunchConfiguration(key).perform(context) for key in DEFAULTS}
    autonomy = {"depth_enabled": values["use_depth_costmap"] == "true", "recovery": values["recovery"],
                "mission": {"explore_policy": values["explore_policy"],
                            "frontier_selection": values["frontier_selection"],
                            "explore_alt_viewpoints": values["explore_alt_viewpoints"] == "true"},
                "selector": {"require_floor_support": values["require_floor_support"] == "true"}}
    if values["use_terrain_caution"] == "true":
        autonomy["terrain_caution"] = autonomy["depth_enabled"]
    for key in ("footprint_padding", "local_inflation", "global_inflation"):
        if values[key]:
            autonomy[key] = float(values[key])
    if values["unknown_floor_speed"]:
        autonomy["selector"]["unknown_floor_speed"] = float(values["unknown_floor_speed"])
    if values["axis_motion"] != "auto":
        autonomy["axis_motion"] = values["axis_motion"] == "true"
    if values["controller"] == "rpp":
        autonomy["pursuit_overlay"] = str(OVERLAYS / "pure_pursuit.yaml")
    if values["planner"] == "hybrid":
        autonomy["planner_overlay"] = str(OVERLAYS / "hybrid_planner.yaml")
    fixture = {
        "world": {"seed": int(values["seed"]), "battery_start_soc": float(values["battery_start_soc"]),
                  "depth_enabled": values["use_depth"] == "true",
                  "degrade_inverted_lidar": values["degrade_inverted_lidar"] == "true"},
        "autonomy": autonomy, "cad_contacts": values["cad_contacts"] == "true",
        "record": values["record"] == "true", "tyre_filter_mode": values["tyre_filter_mode"],
        "recorder": {"log_root": values["log_root"], "record_costmaps": values["record_costmaps"] == "true"},
        "manifest": values, "launch_file": "rover_sim/test/fixtures/sim_fixture.launch.py",
    }
    if values["vehicle"] == "d200":
        with (Path(__file__).resolve().parents[2] / "config" / "d200_geometry.yaml").open(encoding="utf-8") as f:
            cad = yaml.safe_load(f)
        fixture["geometry"] = {"wheel_radius": cad["wheel_radius"], "footprint_half": cad["footprint_half"],
                               "steer_outward_only": True}
    return simulation_nodes(context, world=values["world"], saved_map=values["map"], fixture=fixture)


def generate_launch_description():
    return LaunchDescription([
        *[DeclareLaunchArgument(key, default_value=value, choices=CHOICES.get(key))
          for key, value in DEFAULTS.items()],
        *runtime_environment(),
        OpaqueFunction(function=_fixture),
    ])
