import io
from pathlib import Path
import shutil
import subprocess
import sys
import time
from types import SimpleNamespace

import jetson_profile as monitor
import jetson_hz
import pytest


def test_frequency_tail_and_missing_observations():
    rate = monitor.Rate()
    assert rate.summary(10)["arrival_hz"] is None
    for t in (0.1, 0.2, 0.3, 0.6):
        rate.observe(t)
    result = rate.summary(2)
    assert result["arrival_hz"] == 6
    assert result["samples_per_window_s"] == 2
    assert result["gap_max_ms"] == 300
    assert result["gap_p95_ms"] == 300


def test_report_counts_actual_nav2_warning_and_keeps_unknown_for_idle():
    watch = monitor.RosWatch.__new__(monitor.RosWatch)
    watch.node = SimpleNamespace(get_publishers_info_by_topic=lambda _: [SimpleNamespace(node_name="controller_server")])
    watch.rates = {topic: monitor.Rate() for topic in monitor.TOPICS}
    watch.misses, watch.counters, watch.error = [], [], None
    watch.feedback, watch.controller_hz, watch.start = monitor.Rate(), 10, 0
    assert watch.summary(2)["controller_loop_warning_count"] is None
    watch.feedback.observe(.1)
    assert watch.summary(2)["controller_loop_warning_count"] == 0
    for source, text in (("planner_server", "Control loop missed its desired rate of 10Hz"),
                         ("controller_server", "Received a goal"),
                         ("controller_server", "Control loop missed its desired rate of 10.0000Hz")):
        watch.on_log(SimpleNamespace(name=source, msg=text))
    for t in (0., .1, .35):
        watch.rates["/cmd_vel_nav"].observe(t)
    result = watch.summary(2)
    assert result["controller_loop_warning_count"] == 1
    assert result["cmd_vel_nav_arrival_gaps_over_1_5_periods"] == 1
    watch.counter_callback("/rover/lidar_status", "crc_errors")(SimpleNamespace(data='{"crc_errors": 3}'))
    assert watch.counters[-1]["value"] == 3


def test_cpu_interval_not_lifetime_and_pid_reuse(tmp_path):
    proc = tmp_path/"321"
    proc.mkdir()
    (proc/"cmdline").write_bytes(b"python3\0/sandbox/lidar_node\0-r\0__node:=lidar\0")
    (proc/"status").write_text("Cpus_allowed_list:\t4\n")
    fields = [0]*40
    fields[11], fields[12], fields[16], fields[19], fields[21], fields[36] = 10, 5, -5, 200, 1024, 4
    def write():
        (proc/"stat").write_text("321 (name with ) space) "+" ".join(str(v) for v in fields))
        return monitor.process_snapshot(tmp_path)
    first = write()
    fields[11] += 25
    second = write()
    assert list(monitor.cpu_rows(first, second, .5, 100, 4096)) == [("lidar", 321, 200, 50., 4., -5, 4, "4")]
    fields[19] += 1
    assert not list(monitor.cpu_rows(second, write(), .5, 100, 4096))


def test_cpu_names_the_rosbag_process():
    assert monitor._process_name(["python3", "/opt/ros/humble/bin/ros2", "bag", "record"], -1) == "ros2_bag_record"


def test_tegrastats_reaps_only_its_child_and_reads_power_temperature(monkeypatch):
    line = "RAM 100/7800MB CPU [22%@729,off] GR3D_FREQ 15% cpu@51C VDD_IN 3512mW/3309mW"
    original = subprocess.Popen
    def launch(args, **kwargs):
        assert args == ["tegrastats", "--interval", "1000"]
        return original([sys.executable, "-c", f"import time; print({line!r}, flush=True); time.sleep(60)"], **kwargs)
    monkeypatch.setattr(monitor.subprocess, "Popen", launch)
    file = io.StringIO()
    capture = monitor.Tegrastats(file)
    try:
        until = time.monotonic()+5
        while not capture.lines and time.monotonic() < until:
            time.sleep(.01)
    finally:
        result = capture.close()
    assert capture.proc.poll() is not None and not capture.thread.is_alive()
    assert result["samples"] == 1 and result["peak"] == {
        "ram_used_mb": 100, "gpu_pct": 15, "max_temperature_c": 51., "input_power_mw": 3512}
    assert line in file.getvalue()


def test_missing_tegrastats(monkeypatch):
    def unavailable(*args, **kwargs):
        raise FileNotFoundError("tegrastats unavailable")
    monkeypatch.setattr(monitor.subprocess, "Popen", unavailable)
    summary = monitor.Tegrastats(io.StringIO()).close()
    assert summary["samples"] == 0 and summary["unavailable"]


@pytest.mark.parametrize("definition,query,expected", [
    ("< POWER_MODEL ID=2 NAME=MAXN_SUPER >", "NV Power Mode: MAXN_SUPER\n2", "present; ID=2; active=yes; ID 2 is MAXN SUPER=yes"),
    ("<POWER_MODEL ID=2 NAME=25W>\n<POWER_MODEL ID=4 NAME=MAXN_SUPER>", "NV Power Mode: 25W\n2",
     "present; ID=4; active=no; ID 2 is MAXN SUPER=no"),
    ("<POWER_MODEL ID=0 NAME=15W>", "", "absent; ID=unknown; active=unknown; ID 2 is MAXN SUPER=no"),
    ("", "", "unknown; ID=unknown; active=unknown; ID 2 is MAXN SUPER=unknown"),
])
def test_bsp_mode_ids(definition, query, expected):
    awk = shutil.which("awk")
    if not awk:
        git_awk = Path("C:/Program Files/Git/usr/bin/awk.exe")
        if not git_awk.exists():
            pytest.skip("requires awk")
        awk = str(git_awk)
    script = Path(__file__).with_name("power_modes.awk")
    result = subprocess.run([awk, "-v", "active="+query, "-f", str(script)],
                            input=definition, capture_output=True, text=True, check=True)
    assert expected in result.stdout


def test_humble_cli_windows_and_quiet_command(monkeypatch):
    calls, children = [], []
    original = subprocess.Popen
    def launch(args, **kwargs):
        assert all(child.poll() is not None for child in children)
        calls.append(args)
        print_line = "print('average rate: 9.75', flush=True);" if args[3] == "/scan" else ""
        child = original([sys.executable, "-c", "import time;"+print_line+"time.sleep(30)"], **kwargs)
        children.append(child)
        return child
    monkeypatch.setattr(jetson_hz.shutil, "which", lambda _: "ros2")
    monkeypatch.setattr(jetson_hz.subprocess, "Popen", launch)
    output = io.StringIO()
    sampler = jetson_hz.TopicHz(output, window_s=.25, topics=("/scan", "/cmd_vel/escape"))
    try:
        until = time.monotonic()+6
        while len(sampler.windows) < 2 and time.monotonic() < until:
            time.sleep(.01)
    finally:
        result = sampler.close()
    assert calls[0] == ["ros2", "topic", "hz", "/scan", "--window", "200", "--wall-time"]
    assert result["latest_observed_hz"] == {"/scan": 9.75, "/cmd_vel/escape": None}
    assert all(child.poll() is not None for child in children)
    assert "/cmd_vel/behavior_requested" in jetson_hz.HZ_TOPICS
    assert "/camera/camera/depth/image_rect_raw" not in monitor.TOPICS
