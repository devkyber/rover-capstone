import pytest

import deploy_frozen as df
from refresh_pilot import changes


def test_only_existing_pilot_modules_can_be_refreshed():
    pilot = "ros2_ws/src/rover_autonomy/rover_autonomy/one/pilot.py"
    old = {pilot: {"mode": 420, "sha256": "a"}}
    new = {pilot: {"mode": 420, "sha256": "b"}}
    assert changes(old, new) == [pilot]
    for module in ("station_autonomy", "clip_recorder", "run_manifest", "run_recorder"):
        path = f"ros2_ws/src/rover_drive/rover_drive/{module}.py"
        assert changes({path: old[pilot]}, {path: new[pilot]}) == [path]
        base = {**old, path: old[pilot]}
        with pytest.raises(df.DeployError):
            changes(old, {**new, path: new[pilot]})
        with pytest.raises(df.DeployError):
            changes(base, new)
        with pytest.raises(df.DeployError):
            changes(base, {**new, path: {"mode": 0o755, "sha256": "b"}})
    actuator = "ros2_ws/src/rover_drive/rover_drive/controller.py"
    with pytest.raises(df.DeployError):
        changes({actuator: old[pilot]}, {actuator: new[pilot]})
    notes = "docs/08_plan.md"
    base = {**old, notes: old[pilot]}
    assert changes(base, {**new, notes: new[pilot]}) == [pilot]
    with pytest.raises(df.DeployError):
        changes(base, {**new, notes: {"mode": 493, "sha256": "b"}})
    with pytest.raises(df.DeployError):
        changes(base, new)
    for other in ("ros2_ws/src/rover_drive/config/rover.yaml",
                  "ros2_ws/src/rover_autonomy/cpp/depth_node.cpp",
                  pilot.replace("pilot", "new_module")):
        with pytest.raises(df.DeployError):
            changes(old, {**new, other: old[pilot]})
    with pytest.raises(df.DeployError):
        changes(old, {})


def test_recorder_release_only_installs_recorders():
    modules = ["ros2_ws/src/rover_drive/rover_drive/run_manifest.py",
               "ros2_ws/src/rover_drive/rover_drive/run_recorder.py"]
    existing = [*modules, "docs/08_plan.md", "station/web/battery.js", "station/web/main.js"]
    added = ["ros2_ws/src/rover_drive/test/test_recorder_shutdown.py", "station/web/test_battery.mjs"]
    old = {name: {"mode": 0o644, "sha256": "a"} for name in existing}
    new = {name: {"mode": 0o644, "sha256": "b"} for name in existing + added}
    assert changes(old, new) == modules
    for name in existing + added:
        with pytest.raises(df.DeployError):
            changes(old, {**new, name: {"mode": 0o755, "sha256": "b"}})
    for name in ("station/web/link.js", "ros2_ws/src/rover_drive/rover_drive/controller.py"):
        with pytest.raises(df.DeployError):
            changes({**old, name: old[modules[0]]}, {**new, name: new[modules[0]]})
