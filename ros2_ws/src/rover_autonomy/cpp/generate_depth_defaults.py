"""Expose the Python reference's parameter defaults to the native producer."""
import ast
from pathlib import Path
import sys
import json
import math

import numpy as np


def generate(source):
    import yaml
    # One geometry owner: regenerate when the drive's physical dimensions change.
    vehicle = source.parents[2] / "rover_drive/config/rover.yaml"
    geometry = yaml.safe_load(vehicle.read_text(encoding="utf8"))["drive"]["ros__parameters"]
    depth = source.parents[1] / "config/depth.yaml"
    occlusion = yaml.safe_load(depth.read_text(encoding="utf8"))["depth_obstacles"]["ros__parameters"]
    sys.path[:0] = [str(source.parents[2]/p) for p in ('rover_drive', 'rover_core')]
    from rover_drive.controller import configured_steering_limits
    wheels = [[*w[:4], math.degrees(w[4]), math.degrees(w[5])]
              for w in configured_steering_limits(geometry)]
    tree = ast.parse(source.read_text(encoding="utf8"))
    config = next(item for item in tree.body
                  if isinstance(item, ast.ClassDef) and item.name == "DepthConfig")
    members, parameters = [], []
    for item in config.body:
        if isinstance(item, ast.AnnAssign):
            name = item.target.id
            value = ast.literal_eval(item.value)
            kind = {bool: "bool", int: "int", float: "double"}[type(value)]
            default = str(value).lower()
            members.append(f"  {kind} {name} = {default};")
            parameters.append(f'    {name} = declare("{name}", {name});')
    sampler = next(item for item in tree.body
                   if isinstance(item, ast.FunctionDef) and item.name == "_triplets")
    sampler.decorator_list = []
    namespace = {"np": np}
    exec(compile(ast.Module(body=[sampler], type_ignores=[]), str(source), "exec"), namespace)
    # Keep the reference's seeded triplets without pulling NumPy into the node.
    triplets = ["  {" + ", ".join(map(str, namespace["_triplets"](n).ravel())) + "},"
                for n in range(24, 385)]
    node = ast.parse(source.with_name("depth_obstacles.py").read_text(encoding="utf8"))
    limits = {item.targets[0].id: ast.literal_eval(item.value) for item in node.body
              if isinstance(item, ast.Assign) and isinstance(item.targets[0], ast.Name)
              and item.targets[0].id in {"CAPTURE_MAX_AGE_S", "LIVE_PUBLISH_MAX_AGE_S"}}
    return "\n".join([
        "#pragma once", "", "namespace rover_autonomy::depth {", "struct Config {",
        *members, "", "  double floor_support_band() const",
        "  { return floor_band + plane_height_tolerance; }", "",
        "  template<class Declare> void configure(Declare declare)", "  {",
        *parameters, "  }", "};", "",
        f"inline constexpr double capture_max_age = {limits['CAPTURE_MAX_AGE_S']};",
        f"inline constexpr double live_publish_max_age = {limits['LIVE_PUBLISH_MAX_AGE_S']};", "",
        f'inline constexpr char self_wheels_json[] = R"({json.dumps(wheels)})";',
        'inline constexpr double self_wheel_geometry[][5] = {' +
        ','.join('{' + ','.join(map(str,w[1:])) + '}' for w in wheels) + '};',
        f'inline constexpr double self_tyre_radius = {geometry["tyre_outer_radius"]};',
        f'inline constexpr double self_tyre_width = {geometry["tyre_width"]};', "",
        f'inline constexpr double self_module_radius = {occlusion["self_module_radius"]};',
        f'inline constexpr double self_steering_max_age_s = {occlusion["self_steering_max_age_s"]};',
        # Profile velocity/acceleration units are owned by the drive config.
        f'inline constexpr double self_steering_lag_s = '
        f'{geometry["steer_profile_velocity"]*.229*6/(geometry["steer_profile_accel"]*214.577/10)};', "",
        f'inline constexpr double self_steering_accel_deg_s2 = {geometry["steer_profile_accel"]*214.577/10};', "",
        "inline constexpr int floor_triplets[361][144] = {", *triplets, "};",
        "}  // namespace rover_autonomy::depth", "",
    ])


if __name__ == "__main__":
    Path(sys.argv[2]).write_text(generate(Path(sys.argv[1])), encoding="utf8")
