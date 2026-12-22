"""The released profile and every entry path use the vehicle-proven E4 cap."""
import ast
from pathlib import Path
import re
import subprocess
import sys

import yaml


PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[2]


def test_shipped_cap_matches_preflight_and_entry_defaults():
    params = yaml.safe_load((PACKAGE / "config/rover.yaml").read_text(encoding="utf-8"))["drive"]["ros__parameters"]
    assert type(params["max_drive_raw"]) is int and params["max_drive_raw"] == 70
    preflight_path = ROOT / "tools/preflight_rover.sh"
    # Preflight tooling may be held on a separate branch from the drive package.
    if preflight_path.is_file():
        preflight = preflight_path.read_text(encoding="utf-8")
        assert re.search(r"parameter_matches /drive max_drive_raw 70\s*$", preflight, re.MULTILINE)
    native = (PACKAGE / "cpp/swerve.hpp").read_text(encoding="utf-8")
    assert re.search(r"int max_drive_raw\{70\}", native)
    for filename in ("drive_node.py", "controller.py"):
        tree = ast.parse((PACKAGE / "rover_drive" / filename).read_text(encoding="utf-8"))
        defaults = [node.args[1].value for node in ast.walk(tree) if isinstance(node, ast.Call)
                    and len(node.args) >= 2 and isinstance(node.args[0], ast.Constant)
                    and node.args[0].value == "max_drive_raw"]
        assert defaults == [70]


def test_reference_holds_confirmed_face_and_accepts_corrections():
    # The equivalence fixture replaces ROS modules; isolate its transport stubs
    # from the package's ROS tests while exercising the real Python DriveNode.
    subprocess.run([sys.executable, str(PACKAGE / "test/check_drive_equivalence.py"),
                    "--reference-only"], check=True)
