"""Tests for the pure evaluation in S27 S7c with One graph checks (no ROS needed)."""
import copy
import json
import math
import subprocess
import sys
import types
from pathlib import Path
from unittest.mock import patch

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import one_preflight as pf  # noqa: E402

END = 100.0
VEL = 0.229 * 2 * math.pi / 60


def stream(hz, end=END, seconds=10.0):
    n = int(hz * seconds) + 1
    return [end - seconds + i / hz for i in range(n)]


def good():
    s = pf.Samples(window_s=10.0, end_t=END)
    nominal = {"/scan": 10, "/scan_upright": 10, "/imu/mpu/data_raw": 200,
               "/camera/camera/depth/image_rect_raw": 15, "/depth/collision": 10,
               "/rover/drive_status": 5, "/rover/battery": 10}
    s.arrivals = {t: stream(h) for t, h in nominal.items()}
    s.battery_cell_v = [3.9, 3.88]
    s.battery_valid_at = END
    s.drive_cap_raw = pf.MAX_DRIVE_RAW
    s.tf_arrivals = {pf.TF_MAP_ODOM: stream(20), pf.TF_ODOM_BASE: stream(50)}
    s.tf_age_s = {pf.TF_MAP_ODOM: 0.05, pf.TF_ODOM_BASE: 0.02}
    s.map_odom_offset_s = .3
    s.lifecycle = {n: "active" for n in pf.LIFECYCLE_NODES}
    s.map_info = (200, 200, 900)
    s.flip = {"state": 0, "inverted": False}
    s.flip_received_t, s.flip_age_s = END, .01
    radius = 0.104
    s.last_msg = {
        "/rover/drive_status": (END - 0.1, {
            "ready": True, "error": "", "estop": False, "battery_critical": False, "last_bus_error": "",
            "bus_failures": 0, "steering_aligning": False, "steering_blocked": False,
            "max_speed": pf.MAX_DRIVE_RAW * VEL * radius, "wheel_radius": radius,
            "steer_command_deg": {"FL": 0., "FR": 0., "RL": 0., "RR": 0.},
            "steer_deg": {"FL": 0.5, "FR": -0.3, "RL": 1.0, "RR": 0.0}}),
        "/rover/mission_status": (END - 0.5, {"state": "IDLE", "nav_ready": True, "drive_ready": True, "estop": False}),
        "/rover/recorder/status": (END - 0.5, {"status": "recording", "active": True, "bytes": 5000, "error": ""}),
    }
    s.recorder_bytes = [1000, 3000, 5000]
    s.platform = [{"cpu_pct_by_core": {"cpu0": 30.0, "cpu1": 40.0}, "temperature_c": {"zone0:cpu": 55.0},
                   "reported_throttling": False, "ram_available_bytes": 2 * pf.GIB,
                   "log_disk": {"free_bytes": 50 * pf.GIB}}] * 5
    s.last_msg["/rover/platform_status"] = (END, s.platform[-1])
    s.last_msg["/rover/battery"] = (END, {"status": "ok", "age_ms": 10})
    s.pilot = [(t, dict(pilot_scans=round(t*10), scan_age_s=.11, pilot_ms=5.)) for t in stream(5)]
    s.wheel_feedback = [(END, dict.fromkeys(("FL", "FR", "RL", "RR"), 0))]
    s.steering_feedback = [(END, .02, dict.fromkeys(("FL", "FR", "RL", "RR"), 0.))]
    s.monitor_hull = pf.monitor_hull(Path(__file__).resolve().parents[2])
    s.polygons = {
        "/rover/pilot_footprint": (END, "base_link", [[-.255,-.27],[.255,-.27],[.255,.27],[-.255,.27]]),
        "/rover/collision_footprint": (END, "base_link", [
            (.32, .24), (.32, -.24), (.26, -.30), (-.26, -.30),
            (-.32, -.24), (-.32, .24), (-.26, .30), (.26, .30)]),
    }
    s.capture_ages = {topic: [.02, .04] for topic in nominal if topic not in ("/rover/drive_status", "/rover/battery")}
    for topic, counters in ((pf.HEALTH_TOPICS[0], {"fifo_overflows": 0}),
                            (pf.HEALTH_TOPICS[1], {"crc_errors": 0}),
                            (pf.HEALTH_TOPICS[2], {"stale_inputs": 0, "tf_lookup_misses": 0, "age_s": .1})):
        msg = dict(counters, ok=True, error="")
        s.last_msg[topic] = (END, msg)
        s.health[topic] = [dict(msg), dict(msg)]
    return s


def by_name(results):
    return {r.name: r for r in results}


def failing(s, **kw):
    return {r.name for r in pf.evaluate(s, **kw) if not r.ok}


def test_all_good_passes_and_exit_zero():
    results = pf.evaluate(good())
    assert all(r.ok for r in results), [r for r in results if not r.ok]
    assert pf.exit_code(results) == 0
    assert "OVERALL: PASS" in pf.format_table(results)


def test_every_check_group_is_present():
    names = [r.name for r in pf.evaluate(good())]
    assert len(names) == len(set(names)) == 39


def test_slow_and_silent_rates_fail():
    s = good()
    s.arrivals["/scan"] = stream(5)
    s.arrivals["/imu/mpu/data_raw"] = []
    assert failing(s) == {"rate /scan (LiDAR)", "rate IMU", "capture freshness /imu/mpu/data_raw"}


def test_stalled_stream_fails_even_if_early_rate_was_fine():
    s = good()
    s.arrivals["/depth/collision"] = stream(10, end=END - 6)
    assert failing(s) == {"rate /depth/collision", "capture freshness /depth/collision"}


def test_low_latest_cell_voltage_fails():
    s = good()
    s.battery_cell_v = [3.9, 3.55]
    assert failing(s) == {"battery cell voltage"}


def test_battery_uses_latest_valid_voltage_and_requires_fresh_valid_receipt():
    s = good()
    s.battery_cell_v = [3.55, 3.9]
    assert not failing(s)
    s.battery_valid_at = END - 1
    assert failing(s) == {"battery cell voltage"}
    s.battery_cell_v = []
    assert failing(s) == {"battery cell voltage"}


def test_map_odom_below_8_hz_fails():
    s = good()
    s.tf_arrivals[pf.TF_MAP_ODOM] = stream(6)
    assert failing(s) == {"TF map->odom"}


def test_tf_missing_or_stale_fails():
    s = good()
    s.tf_age_s[pf.TF_ODOM_BASE] = 1.2
    assert failing(s) == {"TF odom->base_link"}
    s = good()
    del s.tf_age_s[pf.TF_MAP_ODOM]
    assert failing(s) == {"TF map->odom"}


def test_empty_or_missing_map_fails():
    s = good()
    s.map_info = (0, 0, 0)
    assert failing(s) == {"pilot publishing /map"}
    s.map_info = None
    assert failing(s) == {"pilot publishing /map"}


def test_bus_failures_or_not_ready_fail():
    s = good()
    s.last_msg["/rover/drive_status"][1]["bus_failures"] = 2
    assert failing(s) == {"drive ready, no bus failures"}
    s = good()
    s.last_msg["/rover/drive_status"][1]["ready"] = False
    assert failing(s) == {"drive ready, no bus failures"}


def test_steering_off_straight_or_blocked_fails():
    s = good()
    s.last_msg["/rover/drive_status"][1]["steer_deg"]["RR"] = 12.0
    assert failing(s) == {"steering near commanded"}
    s = good()
    s.last_msg["/rover/drive_status"][1]["steering_blocked"] = True
    assert failing(s) == {"steering near commanded"}
    s = good()
    del s.last_msg["/rover/drive_status"][1]["steer_deg"]
    assert failing(s) == {"steering near commanded"}


def test_estop_engaged_or_unreadable_fails():
    s = good()
    s.last_msg["/rover/drive_status"][1]["estop"] = True
    assert failing(s) == {"E-STOP readable and released"}
    s.last_msg["/rover/drive_status"][1]["estop"] = None
    assert failing(s) == {"E-STOP readable and released"}


def test_speed_cap_must_be_in_effect():
    s = good()
    s.last_msg["/rover/drive_status"][1]["max_speed"] = 135 * VEL * 0.104
    assert failing(s) == {"max_drive_raw cap"}
    s = good()
    s.last_msg["/rover/drive_status"][1]["max_speed"] = None
    assert failing(s) == {"max_drive_raw cap"}


def test_stale_drive_status_fails_all_drive_checks_but_not_rate():
    s = good()
    t, msg = s.last_msg["/rover/drive_status"]
    s.last_msg["/rover/drive_status"] = (END - 10, msg)
    assert failing(s) == {"drive ready, no bus failures", "steering near commanded",
                          "E-STOP readable and released", "max_drive_raw cap"}


def test_lifecycle_not_active_fails_only_that_node():
    s = good()
    s.lifecycle["velocity_smoother"] = "inactive"
    s.lifecycle["collision_monitor"] = None
    assert failing(s) == {"lifecycle velocity_smoother", "lifecycle collision_monitor"}


def test_mission_not_ready_fails():
    s = good()
    s.last_msg["/rover/mission_status"][1]["nav_ready"] = False
    assert failing(s) == {"mission node ready"}
    s = good()
    s.last_msg["/rover/mission_status"][1]["state"] = "EXPLORE"
    assert failing(s) == {"mission node ready"}


def test_flip_expectation():
    s = good()
    s.flip = {"state": 1, "inverted": True}
    assert failing(s) == {"flip state upright"}
    assert failing(s, expect="inverted") == set()
    s.flip = None
    assert failing(s) == {"flip state upright"}


def test_disk_threshold_and_fallback():
    s = good()
    s.platform = [dict(p, log_disk={"free_bytes": 3 * pf.GIB}) for p in s.platform]
    assert failing(s) == {"disk free (log partition)"}
    s = good()
    s.platform = [{k: v for k, v in p.items() if k != "log_disk"} for p in s.platform]
    s.disk_free_bytes = 40 * pf.GIB
    assert failing(s) == set()
    s.disk_free_bytes = None
    assert failing(s) == {"disk free (log partition)"}


def test_recorder_must_be_recording_and_growing():
    s = good()
    s.recorder_bytes = [5000, 5000, 5000]
    assert failing(s) == {"run recorder writing a bag"}
    s = good()
    s.last_msg["/rover/recorder/status"][1]["status"] = "closed"
    assert failing(s) == {"run recorder writing a bag"}
    s = good()
    del s.last_msg["/rover/recorder/status"]
    assert failing(s) == {"run recorder writing a bag"}


def test_cpu_and_temperature_limits():
    s = good()
    s.platform = [dict(p, cpu_pct_by_core={"cpu0": 95.0, "cpu1": 90.0}) for p in s.platform]
    assert failing(s) == {"CPU load"}
    s = good()
    s.platform = [dict(p, temperature_c={"zone0:cpu": 83.0}) for p in s.platform]
    assert failing(s) == {"temperature"}
    s = good()
    s.platform = [dict(p, reported_throttling=True) for p in s.platform]
    assert failing(s) == {"temperature"}
    s.platform = []
    assert {"CPU load", "temperature"} <= failing(s)


def test_any_failure_gives_nonzero_exit_and_names_it_in_the_table():
    s = good()
    s.battery_cell_v = [3.0]
    results = pf.evaluate(s)
    assert pf.exit_code(results) == 1
    table = pf.format_table(results)
    assert "FAIL" in table and "OVERALL: FAIL (1): battery cell voltage" in table
    assert pf.exit_code([]) == 1


def test_evaluate_does_not_mutate_samples():
    s = good()
    before = copy.deepcopy(s)
    pf.evaluate(s)
    assert s == before


@pytest.mark.parametrize("times", [[END-.1, END], stream(20, end=END, seconds=1),
                                  stream(20, end=END-5, seconds=5)])
def test_short_bursts_cannot_pass_full_window_rate_or_boundary_gaps(times):
    assert not pf.check_rate("sensor", times, 8, END, 10).ok


def test_internal_gap_fails_even_when_full_window_rate_passes():
    times = [t for t in stream(20) if not END-6 < t < END-4]
    row = pf.check_rate("sensor", times, 8, END, 10)
    assert not row.ok and "max gap 2.00" in row.detail


@pytest.mark.parametrize("age", [2., -.5, float("nan")])
def test_queued_and_future_captures_fail_at_full_receive_rate(age):
    s = good()
    s.capture_ages["/depth/collision"] = [.01, age]
    assert failing(s) == {"capture freshness /depth/collision"}


@pytest.mark.parametrize("topic,key", [(pf.HEALTH_TOPICS[0], "fifo_overflows"),
                                        (pf.HEALTH_TOPICS[1], "crc_errors")])
def test_cumulative_counter_growth_or_reset_fails_but_history_is_allowed(topic, key):
    for first, last in ((0, 1), (5, 0), (True, True), (None, None)):
        s = good()
        s.health[topic][0][key], s.health[topic][1][key] = first, last
        assert failing(s) == {"driver health " + topic}
    s = good()
    for row in s.health[topic]:
        row[key] = 5
    assert not failing(s)


@pytest.mark.parametrize("key", ["stale_inputs", "tf_lookup_misses"])
def test_depth_interval_counters_must_be_zero_in_every_report(key):
    s = good()
    for row in s.health[pf.HEALTH_TOPICS[2]]:
        row[key] = 5
    assert failing(s) == {"driver health " + pf.HEALTH_TOPICS[2]}


def test_transient_driver_fault_cannot_be_hidden_by_latest_good_report():
    s = good()
    s.health[pf.HEALTH_TOPICS[0]][0]["ok"] = False
    assert failing(s) == {"driver health " + pf.HEALTH_TOPICS[0]}


def test_stale_platform_low_ram_and_missing_pilot_fail_closed():
    s = good()
    s.last_msg["/rover/platform_status"] = (END-10, s.platform[-1])
    assert failing(s) == {"CPU load", "temperature", "RAM headroom"}
    s = good()
    s.platform = [dict(p, ram_available_bytes=1000) for p in s.platform]
    assert failing(s) == {"RAM headroom"}
    s = good()
    s.runtime_faults = ["planner heartbeat expired"]
    s.pilot = []
    assert failing(s) == {"live deadlines and TF errors", "pilot throughput and age"}


@pytest.mark.parametrize("received,capture_age", [(END-1, .01), (END, 1.), (END, -.5), (None, .01)])
def test_flip_receipt_and_capture_must_both_be_fresh(received, capture_age):
    s = good()
    s.flip_received_t, s.flip_age_s = received, capture_age
    assert failing(s) == {"flip state upright"}


@pytest.mark.parametrize("age,receipt", [(2000, END), (300, END-.3), (-1, END)])
def test_pico_freshness_includes_sample_and_receive_age(age, receipt):
    s = good()
    s.last_msg["/rover/battery"] = (receipt, {"status": "ok", "age_ms": age})
    assert failing(s) == {"Pico sample freshness"}


@pytest.mark.parametrize("raw", [None, 69, 71, 70.0, True])
def test_exact_integer_cap_parameter_is_required(raw):
    s = good()
    s.drive_cap_raw = raw
    assert failing(s) == {"max_drive_raw cap"}


def test_status_cap_71_cannot_round_to_70_even_outside_preflight():
    d = good().last_msg["/rover/drive_status"][1]
    d["max_speed"] = round(71 * VEL * d["wheel_radius"], 3)
    assert not pf._cap(d).ok
    d["max_speed"] = round(70 * VEL * d["wheel_radius"], 3)
    assert pf._cap(d).ok


def test_tf_offset_is_applied_only_to_map_odom_and_requires_live_readback():
    s = good()
    s.tf_age_s = {pf.TF_MAP_ODOM: -.25, pf.TF_ODOM_BASE: -.25}
    assert failing(s) == {"TF odom->base_link"}
    s = good()
    s.map_odom_offset_s = None
    assert failing(s) == {"TF map->odom"}


@pytest.mark.parametrize("fault", ["missing", "stale_receipt", "stale_capture", "nan", "missing_wheel"])
def test_steering_feedback_missing_or_stale_fails_even_with_fresh_status(fault):
    s = good()
    received, age, values = s.steering_feedback[-1]
    if fault == "missing": s.steering_feedback = []
    elif fault == "stale_receipt": s.steering_feedback = [(END-1, age, values)]
    elif fault == "stale_capture": s.steering_feedback = [(received, 1., values)]
    elif fault == "nan": values["FL"] = math.nan
    elif fault == "missing_wheel": del values["FL"]
    assert failing(s) == {"steering feedback fresh"}


def test_steering_uses_held_targets_and_latest_wheel_angles():
    s = good()
    d = s.last_msg["/rover/drive_status"][1]
    d["steer_deg"] = d["steer_command_deg"] = dict.fromkeys(("FL", "FR", "RL", "RR"), 75.)
    s.steering_feedback = [(END, .01, dict.fromkeys(d["steer_deg"], math.radians(75)))]
    assert not failing(s)
    s.steering_feedback[-1][2]["FR"] += math.radians(5)
    assert failing(s) == {"steering near commanded"}
    del d["steer_command_deg"]
    assert "steering near commanded" in failing(s)


def test_string_steering_block_reason_is_a_failure():
    s = good()
    s.last_msg["/rover/drive_status"][1]["steering_blocked"] = "FR steering outside limits"
    assert failing(s) == {"steering near commanded"}


@pytest.mark.parametrize("feedback", [[], [(END-1, dict.fromkeys(("FL", "FR", "RL", "RR"), 0))],
                                       [(END, {"FL": 0, "FR": 4, "RL": 0, "RR": 0})]])
def test_missing_stale_or_faulted_motor_reports_fail(feedback):
    s = good()
    s.wheel_feedback = feedback
    assert failing(s) == {"motor hardware status"}


def test_monitor_matches_release_hull_with_float32_and_cyclic_start():
    s = good()
    topic = "/rover/collision_footprint"
    points = s.polygons[topic][2]
    points[0] = (.319999993, .239999995)
    for start in range(8):
        s.polygons[topic] = (END, "base_link", points[start:] + points[:start])
        assert not failing(s)


def test_monitor_rejects_wrong_edges_size_frame_age_or_missing_reference(tmp_path):
    s = good()
    topic = "/rover/collision_footprint"
    pilot = "/rover/pilot_footprint"
    points = s.polygons[topic][2]
    for invalid in [points[::-1], [points[1], points[0], *points[2:]],
                    [(.31, .24), *points[1:]], s.polygons[pilot][2]]:
        s.polygons[topic] = (END, "base_link", invalid)
        assert failing(s) == {topic}
    for stamp, frame in [(END-2., "base_link"), (END, "map")]:
        s.polygons[topic] = (stamp, frame, points)
        assert failing(s) == {topic}
    s.polygons[topic] = (END, "base_link", points)
    s.polygons[pilot] = s.polygons[topic]
    assert failing(s) == {pilot}
    s.monitor_hull = pf.monitor_hull(tmp_path)
    assert failing(s) == {pilot, topic}


def test_live_polygons_and_pilot_are_required():
    s = good()
    s.polygons.pop("/rover/pilot_footprint")
    s.polygons["/rover/collision_footprint"] = (END-2., "map", [])
    s.pilot[-1][1]["scan_age_s"] = .7
    assert failing(s) == {"/rover/pilot_footprint", "/rover/collision_footprint", "pilot throughput and age"}


def test_unavailable_host_queries_fail_and_are_bounded_read_only(tmp_path):
    calls = []
    def unavailable(args, **kwargs):
        calls.append((args, kwargs))
        raise FileNotFoundError("unavailable")
    results = pf.host_checks(tmp_path, run=unavailable)
    assert all(not r.ok for r in results)
    assert len(results) == len({r.name for r in results}) == 7
    assert all(0 < kw["timeout"] <= 35 for _, kw in calls)
    assert not any(word in " ".join(args) for args, _ in calls for word in ("ssh", "restart", "docker"))


def host_reader(source, *, fault=None):
    def read(args, **kwargs):
        if args[0] == "systemctl":
            output = ("ActiveState=active\nSubState=running\nMainPID=12\nNRestarts=" + ("2" if fault == "restart" else "0") +
                      "\nActiveEnterTimestampMonotonic=1000000\nAfter=local-fs.target\nWants=\nRequires=" +
                      ("network-online.target" if fault == "network" else "") +
                      f"\nExecStart=/bin/bash {source.parent.parent.parent / 'current/run_frozen.sh'}")
        elif args[0] == "timedatectl":
            output = "no" if fault == "clock" else "yes"
        elif args[0] == "journalctl":
            output = "usb 2-1: reset SuperSpeed USB device number 4 using tegra-xusb" if fault == "usb" else ""
            if fault == "denied":
                return subprocess.CompletedProcess(args, 0, "", "Hint: You are currently not seeing messages from the system.")
        else:
            if fault == "install": raise subprocess.CalledProcessError(1, args)
            output = "{}"
        return subprocess.CompletedProcess(args, 0, output, "")
    return read


@pytest.mark.parametrize("fault,failed", [(None, set()), ("restart", {"service stable since boot"}),
    ("network", {"boot independent of Wi-Fi"}), ("clock", {"system clock synchronized"}),
    ("usb", {"kernel transport and power faults"}), ("denied", {"kernel transport and power faults"}),
    ("install", {"frozen source and install hashes"}), ("overlay", {"active ROS overlay matches release"})])
def test_host_service_boot_clock_kernel_install_and_overlay(tmp_path, fault, failed):
    source = tmp_path / "releases/release/src"
    source.mkdir(parents=True)
    try:
        (tmp_path / "current").symlink_to(source.parent, target_is_directory=True)
    except OSError:
        pytest.skip("symlink permission unavailable")
    packages = types.ModuleType("ament_index_python.packages")
    packages.get_package_prefix = lambda name: str(source / ("wrong" if fault == "overlay" else "ros2_ws/install"))
    with patch.dict(sys.modules, {"ament_index_python": types.ModuleType("ament_index_python"),
                                  "ament_index_python.packages": packages}), patch.object(pf.time, "monotonic", return_value=100.):
        results = pf.host_checks(source, run=host_reader(source, fault=fault))
    assert {r.name for r in results if not r.ok} == failed
    assert len(results) == len({r.name for r in results})


def test_recording_identity_and_prior_closed_mcap_footer(tmp_path):
    logs, source = tmp_path / "runs", tmp_path / "release/src"
    active, previous = logs / "active", logs / "previous"
    active.mkdir(parents=True)
    (previous / "bag").mkdir(parents=True)
    source.mkdir(parents=True)
    (source / "frozen-source.json").write_text(json.dumps({"commit": "a" * 40}))
    manifest = {"build": {"git_sha": "a" * 40, "build_id": "release"}}
    (active / "run.json").write_text(json.dumps(manifest))
    (previous / "run.json").write_text(json.dumps({"close_status": "closed"}))
    segment = previous / "bag/bag_0.mcap"
    segment.write_bytes(b"\x02\x14\0\0\0\0\0\0\0" + b"\0" * 20 + b"\x89MCAP0\r\n")
    assert all(r.ok for r in pf.recording_checks(logs, active, source))
    segment.write_bytes(b"truncated")
    assert not pf.recording_checks(logs, active, source)[1].ok
    (previous / "run.json").write_text(json.dumps({"close_status": "open"}))
    assert not pf.recording_checks(logs, active, source)[1].ok
    manifest["build"]["build_id"] = None
    (active / "run.json").write_text(json.dumps(manifest))
    assert not pf.recording_checks(logs, active, source)[0].ok


def test_host_and_recording_deadline_fail_closed(tmp_path):
    def forbidden(*args, **kwargs):
        pytest.fail("expired deadline must not start command")
    with patch.object(pf.time, "monotonic", return_value=100.):
        assert all(not r.ok for r in pf.host_checks(tmp_path, run=forbidden, deadline=99.))


def test_main_timeout_reports_failure_and_never_reaches_host_queries(monkeypatch, capsys):
    def expired(seconds):
        raise pf.PreflightTimeout("115 s wall-clock budget")
    monkeypatch.setattr(pf, "collect", expired)
    monkeypatch.setattr(pf, "host_checks", lambda *a, **k: pytest.fail("timeout did not stop inspection"))
    assert pf.main(["--json"]) == 1
    report = json.loads(capsys.readouterr().out)
    assert not report["pass"] and "115 s" in report["checks"][0]["detail"]


def test_wall_clock_guard_raises_its_own_exception_and_restores_handler(monkeypatch):
    calls, handlers = [], {}
    previous = object()
    def handler(signum, callback):
        calls.append(("handler", callback))
        handlers[signum] = callback
        return previous
    monkeypatch.setattr(pf.signal, "SIGALRM", 14, raising=False)
    monkeypatch.setattr(pf.signal, "ITIMER_REAL", 0, raising=False)
    monkeypatch.setattr(pf.signal, "signal", handler)
    monkeypatch.setattr(pf.signal, "setitimer", lambda which, seconds: calls.append(("timer", seconds)), raising=False)
    with pytest.raises(pf.PreflightTimeout):
        with pf.runtime_limit():
            handlers[14](14, None)
    assert ("timer", 115.) in calls and calls[-2:] == [("timer", 0), ("handler", previous)]


def test_finalized_data_copy(tmp_path):
    from hour import copy_session
    session = tmp_path/"data"
    bag = session/"bag"
    bag.mkdir(parents=True)
    output = tmp_path/"usb"
    output.mkdir()
    (session/"run.json").write_text(json.dumps({"close_status": "closed"}))
    part = bag/"data.mcap"
    part.write_bytes(b"x"*100)
    with pytest.raises(RuntimeError):
        copy_session(session, output)
    part.write_bytes(b"\x02\x14" + bytes(27) + b"\x89MCAP0\r\n")
    copied = copy_session(session, output)
    assert (copied/"bag/data.mcap").read_bytes() == part.read_bytes()
    assert "bag/data.mcap" in json.loads((copied/"copy-sha256.json").read_text())
    with pytest.raises(FileExistsError):
        copy_session(session, output)


@pytest.mark.parametrize("fault", ["missing", "stalled", "wrong", "multiple"])
def test_recording_start_refuses_invalid_session(tmp_path, monkeypatch, fault):
    import hour
    monkeypatch.setattr(hour, "ROOT", tmp_path)
    clock = types.SimpleNamespace(monotonic=lambda: next(times), sleep=lambda _: None)
    times = iter(range(5))
    monkeypatch.setattr(hour, "time", clock)
    if fault != "missing":
        folder = tmp_path/"new"
        (folder/"bag").mkdir(parents=True)
        (folder/"run.json").write_text(json.dumps(dict(run_id="new", close_status="open",
            name="boot" if fault == "wrong" else "one_hour")))
        (folder/"bag/data.mcap").write_bytes(b"x")
        if fault == "multiple":
            (tmp_path/"other").mkdir()
    with pytest.raises(RuntimeError):
        hour.wait_for_recording(set(), 3.)


@pytest.mark.parametrize("abort", [False, True])
def test_supervised_hour_slow_boot_close_and_copy(tmp_path, monkeypatch, abort):
    import hour
    root, media = tmp_path/"onboard", tmp_path/"field"
    media.mkdir()
    (root/"boot").mkdir(parents=True)
    folder = root/"new"
    part = folder/"bag/data.mcap"
    clock = types.SimpleNamespace(t=0., strftime=lambda _: "trial")
    calls, checks = [], []

    def sleep(n):
        clock.t += n
        if calls == ["new_run"] and clock.t >= 9.:
            part.parent.mkdir(parents=True, exist_ok=True)
            (folder/"run.json").write_text(json.dumps(dict(run_id="new", name="one_hour", close_status="open")))
            with part.open("ab") as f:
                f.write(b"x")

    def recorder(action):
        calls.append(action)
        if action == "stop":
            with part.open("ab") as f:
                f.write(b"\x02\x14" + bytes(27) + b"\x89MCAP0\r\n")
            (folder/"run.json").write_text(json.dumps({"close_status":"closed"}))

    def prompt(msg, expected, deadline):
        assert deadline > clock.t
        if abort and expected == "GO":
            raise RuntimeError("operator ended test")

    clock.monotonic = lambda: clock.t
    clock.sleep = sleep
    monkeypatch.setattr(hour, "time", clock)
    monkeypatch.setattr(hour, "ROOT", root)
    monkeypatch.setattr(hour, "prompt", prompt)
    monkeypatch.setattr(hour, "record", recorder)
    monkeypatch.setattr(hour, "check", lambda out, face: checks.append(face))
    if abort:
        with pytest.raises(RuntimeError, match="operator ended test"):
            hour.hour(media)
    else:
        hour.hour(media)
        assert len((media/"trial/steps.jsonl").read_text().splitlines()) == len(hour.STEPS)
    assert calls == ["new_run", "stop"]
    assert checks == ["upright", "upright"] + ([] if abort else ["inverted"])
    assert (media/"trial/new/bag/data.mcap").read_bytes() == part.read_bytes()
    assert (media/"trial/new/copy-sha256.json").is_file()
    assert not (media/"trial/boot").exists()
