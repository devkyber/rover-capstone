"""Keep defaults used by both the reference and native selector in one place."""
from dataclasses import asdict
from pathlib import Path
import sys

from rover_autonomy.backup import EARLY_BACKUP_M
from rover_autonomy.depth_pipeline import ReobservationLease
from rover_autonomy.escape import NAV_SCAN_MAX_AGE_S
from rover_autonomy.floor_support import FLOOR_MAX_AGE_S, UNKNOWN_SPEED
from rover_autonomy.mission_state import ACTIVE, FINAL_VELOCITY_TOPIC, PRECISION_MISSIONS
from rover_autonomy.moving_obstacles import MovingObstacleConfig
from rover_autonomy.terrain import TerrainConfig, SWEEP_PADDING_M, _DEPTH_TOLERANCE_M, _TERMINAL_CRAWL_MPS


def config(name, defaults, parameters=False):
    values = asdict(defaults)
    lines = [f"struct {name} {{"]
    for key, value in values.items():
        lines.append(f"  {'int' if isinstance(value, int) else 'double'} {key} = {value};")
    if parameters:
        lines += ["  template<class Declare>", "  void configure(Declare declare)", "  {"]
        lines += [f'    {key} = declare("{key}", {key});' for key in values]
        lines += ["  }"]
    return "\n".join([*lines, "};"])


def strings(name, values):
    joined = ", ".join(f'"{v}"' for v in values)
    return f"inline constexpr std::array<std::string_view, {len(values)}> {name}{{{joined}}};"


if __name__ == "__main__":
    output = Path(sys.argv[1])
    lines = ["#pragma once", "#include <array>", "#include <string_view>",
             "namespace rover_autonomy::recovery {",
             config("TerrainConfig", TerrainConfig(), parameters=True),
             config("PeopleConfig", MovingObstacleConfig()),
             strings("active_missions", ACTIVE), strings("precision_missions", PRECISION_MISSIONS),
             f'inline constexpr char final_velocity_topic[] = "{FINAL_VELOCITY_TOPIC}";']
    for name, value in {
        "early_backup_distance": EARLY_BACKUP_M, "lease_duration": ReobservationLease.duration,
        "unknown_speed": UNKNOWN_SPEED, "sweep_padding": SWEEP_PADDING_M,
        "depth_tolerance": _DEPTH_TOLERANCE_M, "terminal_crawl": _TERMINAL_CRAWL_MPS,
        "nav_scan_max_age": NAV_SCAN_MAX_AGE_S, "floor_max_age": FLOOR_MAX_AGE_S,
    }.items():
        lines.append(f"inline constexpr double {name} = {value};")
    output.write_text("\n".join([*lines, "}", ""]), encoding="utf-8")
