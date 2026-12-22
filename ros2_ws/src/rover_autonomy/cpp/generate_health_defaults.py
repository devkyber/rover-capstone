"""Keep one source for the live and replay localization health parameters."""
from dataclasses import fields
from pathlib import Path
import sys

from rover_autonomy.inverted_health import InvertedLimits
from rover_autonomy.localization_health import HealthLimits, PERIOD_S


def limits(defaults, prefix):
    members = [f"  double {f.name} = {getattr(defaults, f.name)!r};" for f in fields(defaults)]
    config = [f'    {f.name} = declare("{prefix}{f.name}", {f.name});' for f in fields(defaults)]
    return "\n".join([f"struct {type(defaults).__name__} {{", *members, "",
                      "  template<class Declare> void configure(Declare declare)", "  {",
                      *config, "  }", "};"])


if __name__ == "__main__":
    Path(sys.argv[1]).write_text("\n\n".join(["#pragma once", "namespace rover_autonomy {",
                                             f"inline constexpr double health_period_s = {PERIOD_S};",
                                             limits(HealthLimits(), ""),
                                             limits(InvertedLimits(), "inverted_"),
                                             "}  // namespace rover_autonomy\n"]), encoding="utf-8")
