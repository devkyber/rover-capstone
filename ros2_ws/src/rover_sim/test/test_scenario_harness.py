import importlib.util
import json
from pathlib import Path
import shutil
import subprocess

import pytest

from rover_sim.trial_evidence import lifecycle_startup_stage


ROOT = Path(__file__).resolve().parents[4]


def test_lifecycle_stage_distinguishes_incomplete_configure_from_active_stack():
    manager = "[lifecycle_manager-17] [INFO] [1.0] [lifecycle_manager_navigation]: "
    log = [manager + "\x1b[34m\x1b[1mConfiguring behavior_server\x1b[0m\n",
           "[behavior_server] failed to send response to /behavior_server/change_state"]
    assert lifecycle_startup_stage(log) == "Configuring behavior_server"
    log.append(manager + "Activating planner_server")
    assert lifecycle_startup_stage(log) == "Activating planner_server"
    assert lifecycle_startup_stage([*log, manager + "Managed nodes are active"]) is None


@pytest.mark.parametrize(("attempt_status", "expected_status", "launches"), [
    ("75 0", 0, 2), ("75 75", 75, 2), ("0", 0, 1), ("1", 1, 1),
])
def test_release_restarts_only_once_and_names_artifacts_by_soc(tmp_path, attempt_status, expected_status, launches):
    bash = shutil.which("bash")
    if bash is None:
        pytest.skip("Bash is needed for the release harness")
    script = r'''
SIM_PROFILE= SIM_CPUS=
source "$1"
OUT="$2"
statuses="$3"
sleep() { :; }
setsid() {
    printf '%s\n' "$*" >> "$OUT/launches"
    echo 'Configuring behavior_server'
}
stop_stack() {
    wait "$1"
    echo stopped >> "$OUT/launches"
}
ros2() {
    local name log attempt
    while [ "$#" -gt 0 ]; do
        case "$1" in
            --name) name=$2; shift ;;
            --launch-log) log=$2; shift ;;
        esac
        shift
    done
    [ "$log" = "$OUT/$name.launch.log" ] || return 2
    attempt=1
    [ -f "$OUT/$name.startup-attempt1.json" ] && attempt=2
    echo "$attempt" > "$OUT/$name.json"
    set -- $statuses
    return "${!attempt}"
}
run_case 'lab:battery:0.205:41'
'''
    result = subprocess.run([bash, "-lc", script, "test", (ROOT / "sim/run_scenarios.sh").as_posix(),
                             tmp_path.as_posix(), attempt_status], capture_output=True, text=True, timeout=10)
    assert result.returncode == expected_status, result.stderr
    trace = (tmp_path / "launches").read_text().splitlines()
    assert len(trace) == 2*launches
    assert all("battery_start_soc:=0.205 seed:=41" in line for line in trace[::2])
    assert trace[1::2] == ["stopped"]*launches
    assert (tmp_path / "lab_battery_s41_soc0.205.json").read_text().strip() == str(launches)
    archive = tmp_path / "lab_battery_s41_soc0.205.startup-attempt1.launch.log"
    assert archive.exists() == (launches == 2)


def test_matrix_restarts_after_startup_timeout_and_separates_bags(tmp_path, monkeypatch, capsys):
    spec = importlib.util.spec_from_file_location("navigation_matrix", ROOT / "sim/navigation_matrix.py")
    matrix = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(matrix)
    starts = []
    stops = []

    class Process:
        def __init__(self, args, **_):
            self.kind = args[1]
            if self.kind == "launch":
                starts.append(self.kind)
                if len(starts) == 2:
                    assert stops == ["run", "launch"]
                self.status = 0
                return
            assert Path(args[args.index("--launch-log") + 1]) == tmp_path / "launch.log"
            (tmp_path / "bags" / "boot").mkdir(parents=True)
            report = {"startup_timeout": "Nav2 lifecycle stage: Configuring behavior_server"} if len(starts) == 1 else {}
            (tmp_path / "trial.json").write_text(json.dumps(report))
            self.status = 75 if report else 0

        def wait(self, timeout):
            return self.status

    monkeypatch.setattr(matrix.subprocess, "Popen", Process)
    monkeypatch.setattr(matrix, "stop_launch", lambda proc: stops.append(proc.kind))
    assert list(matrix.round3_trials(["lab:battery:41"]))[0]["initial_soc"] == .205
    with matrix.scenario_stack(tmp_path, [], "battery", "lab", 100, {}):
        assert (tmp_path / "bags" / "boot").is_dir()
        assert stops == ["run", "launch", "run"]
    assert stops == ["run", "launch", "run", "launch"]
    assert (tmp_path / "startup-attempt1" / "bags" / "boot").is_dir()
    assert "Configuring behavior_server" in capsys.readouterr().out
