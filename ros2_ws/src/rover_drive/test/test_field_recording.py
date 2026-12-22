import hashlib
import json
from pathlib import Path
import struct
from types import SimpleNamespace

import pytest
import yaml

from rover_drive import platform_status, run_manifest
from rover_drive.mark_event import EVENT_TOPIC, marker_json
from rover_drive.recording_topics import BEST_EFFORT_TOPICS, COSTMAP_STREAMS, DEPTH_TOPICS, IR_TOPICS
from rover_drive.recording_topics import CostmapSampler, recording_topics

MCAP_MAGIC = b"\x89MCAP0\r\n"


def write_bag(bag):
    bag.mkdir()

    def record(opcode, payload):
        return struct.pack("<BQ", opcode, len(payload)) + payload

    def channel(channel_id, topic):
        name = topic.encode()
        return record(4, struct.pack("<HHI", channel_id, 0, len(name)) + name + bytes(8))

    def index(channel_id, *seconds):
        stamps = b"".join(struct.pack("<QQ", int(s * 1e9), 0) for s in seconds)
        return record(7, struct.pack("<HI", channel_id, len(stamps)) + stamps)

    for name, records in (("bag_0.mcap", index(1, 10., 10.5) + index(2, 11.)),
                          ("bag_1.mcap", index(1, 12., 11.9, 12.1))):
        data = MCAP_MAGIC + record(6, b"ignored compressed data") + records + record(15, bytes(4))
        summary = channel(1, "/scan") + channel(2, EVENT_TOPIC)
        footer = record(2, struct.pack("<QQI", len(data), 0, 0))
        (bag / name).write_bytes(data + summary + footer + MCAP_MAGIC)
    metadata = {"rosbag2_bagfile_information": {
        "message_count": 6, "relative_file_paths": ["bag_0.mcap", "bag_1.mcap"],
        "topics_with_message_count": [{"topic_metadata": {"name": topic}, "message_count": count}
                                      for topic, count in (("/scan", 5), (EVENT_TOPIC, 1))],
    }}
    (bag / "metadata.yaml").write_text(yaml.safe_dump(metadata))


def test_run_manifest_preserves_provenance_and_counts(tmp_path, monkeypatch):
    source = tmp_path / "share"
    config = source / "config"
    config.mkdir(parents=True)
    payload = b"drive:\n  ros__parameters:\n    port: sim\n"
    (config / "rover.yaml").write_bytes(payload)
    map_base = tmp_path / "saved"
    (tmp_path / "saved.posegraph").write_bytes(b"posegraph fixture")
    session = tmp_path / "20261211-100000_label"
    session.mkdir()
    monkeypatch.setenv("ROVER_BUILD_GIT_SHA", "deployed-sha")
    monkeypatch.setenv("ROVER_BUILD_ID", "release-29")
    monkeypatch.setattr(run_manifest, "command_output", lambda *args: "yes")

    def share(package):
        if package == "rover_drive":
            return source
        raise LookupError(package)

    manifest = run_manifest.start_manifest(
        session, "label", ("/scan", "/missing", EVENT_TOPIC), {"native_depth": False}, "drive.launch.py",
        {"map": str(map_base), "use_lidar": "true", "wifi_password": "secret"}, share)
    path = session / "run.json"
    opened = json.loads(path.read_text())
    assert opened["close_status"] == "open"
    assert opened["run_id"] == session.name
    assert opened["build"] == {"git_sha": "deployed-sha", "build_id": "release-29",
                               "git_sha_source": "ROVER_BUILD_GIT_SHA"}
    assert opened["clock"]["ntp_synchronized"] is True
    assert opened["clock"]["wall_time_utc"].endswith("+00:00")
    assert opened["launch_arguments"] == {"map": str(map_base), "use_lidar": "true"}
    assert opened["files"]["rover.yaml"]["sha256"] == hashlib.sha256(payload).hexdigest()
    assert opened["files"]["saved_map"][".posegraph"]["sha256"] == hashlib.sha256(b"posegraph fixture").hexdigest()
    assert "error" in opened["files"]["saved_map"][".data"]
    assert (session / opened["files"]["rover.yaml"]["snapshot"]).read_bytes() == payload

    write_bag(session / "bag")
    run_manifest.close_manifest(session, manifest, "closed", 0, None, stopped=opened["started"] + 5.,
                                duration_s=5., oversize_drops={})
    closed = json.loads(path.read_text())
    assert closed["close_status"] == "closed"
    assert closed["build"] == opened["build"]
    assert closed["duration_s"] == 5.
    assert closed["topic_stats_error"] is None
    assert closed["topic_stats"]["/scan"] == {
        "message_count": 5, "max_gap_s": 1.5, "backwards_timestamps": 1}
    assert closed["topic_stats"]["/missing"]["message_count"] == 0
    assert closed["topic_stats"][EVENT_TOPIC]["max_gap_s"] is None
    assert not (session / "run.json.tmp").exists()


def test_truncated_bag_preserves_available_counts(tmp_path):
    bag = tmp_path / "bag"
    write_bag(bag)
    (bag / "bag_1.mcap").write_bytes(b"truncated")
    manifest = {"topics": ["/scan"]}
    run_manifest.close_manifest(tmp_path, manifest, "closed", 0, None, stopped=100.,
                                duration_s=2., oversize_drops={})
    assert manifest["close_status"] == "incomplete"
    assert manifest["topic_stats"]["/scan"]["message_count"] == 5
    assert manifest["topic_stats"]["/scan"]["max_gap_s"] is None
    assert "gap statistics unavailable" in manifest["topic_stats_error"]


def test_missing_bag_after_failed_start(tmp_path):
    manifest = {"topics": ["/scan"]}
    run_manifest.close_manifest(tmp_path, manifest, "start_failed", None, "disk full", stopped=100.,
                                duration_s=0., oversize_drops={})
    assert manifest["close_status"] == "start_failed"
    assert manifest["close_error"] == "disk full"
    assert manifest["topic_stats"] == {}
    assert "metadata unavailable" in manifest["topic_stats_error"]


def test_topic_list_and_modes():
    default = recording_topics()
    assert len(default) == len(set(default))
    assert {"/rover/pilot_request", "/cmd_vel_nav"} <= set(recording_topics(costmaps=False))
    assert "/rover/pilot_request" in BEST_EFFORT_TOPICS
    assert {"/scan", "/scan_external", "/scan_upright", "/rover/lidar_beam_bearings",
            "/depth/low_marks", "/depth/guard", "/depth/drop_lips", "/depth/reobserve_request", "/tf_static",
            "/parameter_events", "/rover/recorder/status", "/rover/platform_status",
            "/rover/station_link_status", EVENT_TOPIC} <= set(default)
    assert set(default).isdisjoint(DEPTH_TOPICS + IR_TOPICS)
    depth = recording_topics(depth=True)
    assert set(depth) - set(default) == set(DEPTH_TOPICS)
    assert set(recording_topics(ir=True)) - set(depth) == set(IR_TOPICS)
    for stream in COSTMAP_STREAMS:
        assert stream.source not in default
        assert stream.output in default
        assert stream.output not in recording_topics(costmaps=False)


@pytest.mark.parametrize("stream", COSTMAP_STREAMS)
def test_costmap_keeps_one_fresh_sample_and_drops_oversize_grids(stream):
    sampler = CostmapSampler(stream)
    sampler.offer(b"old")
    sampler.offer(b"x" * stream.max_bytes)
    assert sampler.take() == b"x" * stream.max_bytes
    assert sampler.take() is None
    sampler.offer(b"stale")
    sampler.offer(b"x" * (stream.max_bytes + 1))
    assert sampler.oversize_drops == 1
    assert sampler.take() is None


def test_marker_schema_and_bounds():
    assert json.loads(marker_json(" near_miss ", "  chair leg, 4 cm ", " spotter ", 1234)) == {
        "kind": "near_miss", "note": "chair leg, 4 cm", "operator": "spotter", "stamp_ns": 1234}
    with pytest.raises(ValueError, match="kind"):
        marker_json("near miss", "", "spotter", 1234)
    with pytest.raises(ValueError, match="operator"):
        marker_json("contact", "", " ", 1234)
    with pytest.raises(ValueError, match="1000"):
        marker_json("contact", "x" * 1001, "spotter", 1234)


def test_platform_samples_proc_thermal_and_logging_device(tmp_path, monkeypatch):
    proc, sys = tmp_path / "proc", tmp_path / "sys"

    def write(path, text):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)

    write(proc / "stat", "cpu 0\ncpu0 20 0 10 70 0 0 0 0 5 0\ncpu1 10 0 10 80 0 0 0 0\n")
    write(proc / "meminfo", "MemTotal: 2000 kB\nMemAvailable: 1500 kB\nSwapTotal: 500 kB\nSwapFree: 200 kB\n")
    write(proc / "diskstats", "8 0 sda 0 0 0 0 0 0 1024 0\n8 1 sda1 0 0 0 0 0 0 256 0\n")
    write(sys / "class/thermal/thermal_zone0/type", "CPU-therm\n")
    write(sys / "class/thermal/thermal_zone0/temp", "47500\n")
    write(sys / "class/thermal/cooling_device0/type", "pwm-fan\n")
    write(sys / "class/thermal/cooling_device0/cur_state", "1\n")
    write(sys / "class/thermal/cooling_device1/type", "thermal-cpufreq-0\n")
    write(sys / "class/thermal/cooling_device1/cur_state", "0\n")
    write(sys / "devices/system/cpu/cpufreq/policy0/scaling_cur_freq", "1200000\n")
    monkeypatch.setattr(platform_status.os, "major", lambda _: 8, raising=False)
    monkeypatch.setattr(platform_status.os, "minor", lambda _: 1, raising=False)
    monkeypatch.setattr(platform_status.shutil, "disk_usage", lambda _: SimpleNamespace(free=4000))
    sampler = platform_status.PlatformSampler(proc, sys)
    first = sampler.sample(tmp_path / "not-yet-created", now=1.)
    assert first["cpu_pct_by_core"] == {"cpu0": None, "cpu1": None}
    assert first["log_disk"] == {"device": "sda1", "free_bytes": 4000, "write_bytes_s": None}
    assert first["reported_throttling"] is False  # a spinning fan alone does not count

    write(proc / "stat", "cpu0 60 0 20 120 0 0 0 0 15 0\ncpu1 10 0 10 180 0 0 0 0\n")
    write(proc / "diskstats", "8 1 sda1 0 0 0 0 0 0 768 0\n")
    write(sys / "class/thermal/cooling_device1/cur_state", "2\n")
    second = sampler.sample(tmp_path, now=2.)
    assert second["cpu_pct_by_core"] == {"cpu0": 50., "cpu1": 0.}
    assert second["ram_total_bytes"] == 2000 * 1024
    assert second["ram_available_bytes"] == 1500 * 1024
    assert second["swap_free_bytes"] == 200 * 1024
    assert second["temperature_c"] == {"thermal_zone0:CPU-therm": 47.5}
    assert second["reported_throttling"] is True
    assert second["cpu_khz"] == {"policy0": 1200000}
    assert second["log_disk"]["write_bytes_s"] == 512 * 512


def test_platform_files_can_be_absent(tmp_path):
    result = platform_status.PlatformSampler(tmp_path / "proc", tmp_path / "sys").sample(Path(tmp_path))
    assert result["cpu_pct_by_core"] == result["temperature_c"] == {}
    assert result["ram_total_bytes"] is None
    assert result["reported_throttling"] is None
    assert result["log_disk"]["write_bytes_s"] is None
