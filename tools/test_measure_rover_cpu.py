import csv
from types import SimpleNamespace

import measure_rover_cpu as monitor


def test_measure_sums_processes_and_excludes_named_work(monkeypatch, tmp_path):
    previous = {(1, 10): ("station_link", 10), (2, 15): ("station_link", 20), (3, 22): ("world", 100)}
    current = {(1, 10): ("station_link", 35), (2, 15): ("station_link", 30), (3, 22): ("world", 200)}
    samples = iter((previous, current))
    times = iter((1., 2.))
    monkeypatch.setattr(monitor, "os", SimpleNamespace(sysconf=lambda _: 100))
    monkeypatch.setattr(monitor, "time", SimpleNamespace(monotonic=lambda: next(times), sleep=lambda _: None))
    monkeypatch.setattr(monitor, "process_snapshot", lambda group: next(samples))
    output = tmp_path / "cpu.csv"
    monitor.measure(1., output, {"world"}, None)
    assert output.read_text().splitlines()[1:] == [
        "station_link,2,0.3500,1.0000,35.00,0.3500,,", "TOTAL,2,0.3500,1.0000,35.00,0.3500,,",
        "station_link,1,0.2500,1.0000,25.00,0.2500,1,10", "station_link,1,0.1000,1.0000,10.00,0.1000,2,15",
    ]


def test_service_totals_and_roles(monkeypatch, tmp_path, capsys):
    proc = tmp_path / "proc"
    root = tmp_path / "cgroup"
    group = root / "system.slice" / "rover-capstone.service"
    child = group / "helpers"
    child.mkdir(parents=True)
    (root / "cgroup.controllers").write_text("cpu memory\n")
    (group / "cgroup.procs").write_text("11\n12\n13\n14\n")
    (child / "cgroup.procs").write_text("15\n16\n18\n")
    monkeypatch.setattr(monitor.subprocess, "run", lambda *args, **kwargs:
                        SimpleNamespace(stdout="/system.slice/rover-capstone.service\n", returncode=0))

    launcher = "/ws/build/rover_autonomy/companion_nodes"
    commands = {
        11: ["/usr/bin/python3", launcher, "depth_obstacles", "people", "--ros-args", "--params-file", "/tmp/test"],
        12: [launcher, "backup_selector", "flip_localization", "--ros-args"],
        13: [launcher, "station_link", "run_recorder", "--ros-args"],
        14: ["/ws/build/localization_health", "--ros-args", "-r", "__node:=health"],
        15: ["/usr/bin/ffmpeg"],
        16: ["/usr/bin/shell-helper"],
        17: ["/opt/ros/humble/lib/camera/camera", "__node:=camera"],
        18: ["/usr/bin/unlabelled-helper"],
    }

    def sample(multiplier, usage_usec, reused=False):
        (group / "cpu.stat").write_text(f"usage_usec {usage_usec}\nuser_usec 0\n")
        for pid, argv in commands.items():
            folder = proc / str(pid)
            folder.mkdir(parents=True, exist_ok=True)
            (folder / "cmdline").write_bytes(("\0".join(argv) + "\0").encode())
            fields = ["0"] * 20
            fields[11], fields[12] = str(multiplier * 8), str(multiplier * 2)
            fields[19] = "200" if reused and pid == 16 else "100"
            (folder / "stat").write_text(f"{pid} (test ) name) S " + " ".join(fields[1:]))

    sample(1, 2_000_000)
    snapshot = monitor.process_snapshot
    monkeypatch.setattr(monitor, "process_snapshot", lambda group: snapshot(group, proc))
    monkeypatch.setattr(monitor.os, "sysconf", lambda _: 100, raising=False)
    times = iter((1., 2.))
    monkeypatch.setattr(monitor, "time", SimpleNamespace(monotonic=lambda: next(times),
                        sleep=lambda _: sample(2, 2_750_000, reused=True)))
    output = tmp_path / "service.csv"
    monitor.measure(1., output, {"ffmpeg"}, monitor.service_cgroup("rover-capstone.service", root))
    with output.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert {r["process"]: r["cores"] for r in rows if not r["pid"]} == {
        "backup_selector+flip_localization": "0.1000", "depth_obstacles+people": "0.1000",
        "health": "0.1000", "station_link+run_recorder": "0.1000", "unlabelled-helper": "0.1000",
        "SUBTOTAL": "0.5000", "TOTAL": "0.7500",
    }
    assert {r["pid"]: r["start_ticks"] for r in rows if r["pid"]} == dict.fromkeys(
        ("11", "12", "13", "14", "18"), "100")
    assert any(line.split() == ["health", "14", "1", "10.00", "0.1000"]
               for line in capsys.readouterr().out.splitlines())
    assert snapshot(group, proc)[15, 100][0] == "ffmpeg"


def test_cgroup_v1_cpu_accounting(monkeypatch, tmp_path):
    group = tmp_path / "cpu,cpuacct" / "system.slice" / "rover-capstone.service"
    group.mkdir(parents=True)
    (group / "cpuacct.usage").write_text("1800000000\n")
    monkeypatch.setattr(monitor.subprocess, "run", lambda *args, **kwargs:
                        SimpleNamespace(stdout="/system.slice/rover-capstone.service\n", returncode=0))
    assert monitor.service_cgroup("rover-capstone.service", tmp_path) == group
    assert monitor.group_cpu_seconds(group) == 1.8
