"""Tests for the pure evaluation in tools/preflight.py (no ROS needed)."""
import copy
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import preflight as pf  # noqa: E402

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
    s.tf_arrivals = {pf.TF_MAP_ODOM: stream(20), pf.TF_ODOM_BASE: stream(50)}
    s.tf_age_s = {pf.TF_MAP_ODOM: 0.05, pf.TF_ODOM_BASE: 0.02}
    s.lifecycle = {n: "active" for n in pf.LIFECYCLE_NODES}
    s.map_info = (200, 200, 900)
    s.flip = {"state": 0, "inverted": False}
    radius = 0.104
    s.last_msg = {
        "/rover/drive_status": (END - 0.1, {
            "ready": True, "error": "", "estop": False, "battery_critical": False, "last_bus_error": "",
            "bus_failures": 0, "steering_aligning": False, "steering_blocked": False,
            "max_speed": pf.MAX_DRIVE_RAW * VEL * radius, "wheel_radius": radius,
            "steer_deg": {"FL": 0.5, "FR": -0.3, "RL": 1.0, "RR": 0.0}}),
        "/rover/mission_status": (END - 0.5, {"state": "IDLE", "nav_ready": True, "drive_ready": True, "estop": False}),
        "/rover/recorder/status": (END - 0.5, {"status": "recording", "active": True, "bytes": 5000, "error": ""}),
    }
    s.recorder_bytes = [1000, 3000, 5000]
    s.platform = [{"cpu_pct_by_core": {"cpu0": 30.0, "cpu1": 40.0}, "temperature_c": {"zone0:cpu": 55.0},
                   "reported_throttling": False, "log_disk": {"free_bytes": 50 * pf.GIB}}] * 5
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
    assert len(names) == len(set(names)) == 7 + 1 + 2 + 1 + 4 + 4 + 1 + 1 + 1 + 1 + 2


def test_slow_and_silent_rates_fail():
    s = good()
    s.arrivals["/scan"] = stream(5)
    s.arrivals["/imu/mpu/data_raw"] = []
    assert failing(s) == {"rate /scan (LiDAR)", "rate IMU"}


def test_stalled_stream_fails_even_if_early_rate_was_fine():
    s = good()
    s.arrivals["/depth/collision"] = stream(10, end=END - 6)
    assert failing(s) == {"rate /depth/collision"}


def test_low_cell_voltage_fails_using_the_minimum():
    s = good()
    s.battery_cell_v = [3.9, 3.55]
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
    assert failing(s) == {"SLAM publishing /map"}
    s.map_info = None
    assert failing(s) == {"SLAM publishing /map"}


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
    s.lifecycle["planner_server"] = "inactive"
    s.lifecycle["collision_monitor"] = None
    assert failing(s) == {"lifecycle planner_server", "lifecycle collision_monitor"}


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
