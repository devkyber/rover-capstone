"""Run provenance and close statistics. All file I/O stays in the recorder."""
from contextlib import contextmanager
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import signal
import struct
import subprocess
import threading
import time

import yaml

from .platform_status import read_text


@contextmanager
def closing_recording():
    """Let shutdown finish the MCAP index and manifest after the first SIGINT.

    The launch parent may deliver SIGINT again during teardown. Do not
    change worker-thread handling, standard operation or SIGTERM escalation.
    """
    if threading.current_thread() is not threading.main_thread():
        yield
        return
    previous = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        yield
    finally:
        signal.signal(signal.SIGINT, previous)


CONFIGS = {
    "rover_drive": ("rover.yaml",),
    "rover_estimation": ("estimation.yaml",),
    "rover_lidar": ("lidar.yaml",),
    "rover_autonomy": ("nav2.yaml", "slam.yaml", "depth.yaml", "limited_mppi.yaml"),
    "rover_sim": ("sim.yaml", "d200_geometry.yaml"),
}
SECRET_NAME = re.compile(r"password|passwd|secret|token|credential|(?:wifi|api)[_.-]?key", re.I)
MCAP_MAGIC = b"\x89MCAP0\r\n"
RECORD = struct.Struct("<BQ")
FOOTER = struct.Struct("<QQI")
CHANNEL = struct.Struct("<HHI")
MESSAGE_INDEX = struct.Struct("<HI")
INDEX_ENTRY = struct.Struct("<QQ")


def write_manifest(session, manifest):
    path = Path(session) / "run.json"
    pending = path.with_suffix(".json.tmp")
    with pending.open("w", encoding="utf-8") as stream:
        json.dump(manifest, stream, indent=2, ensure_ascii=False)
        stream.write("\n")
    pending.replace(path)


def command_output(*args):
    try:
        return subprocess.run(args, capture_output=True, text=True, check=True, timeout=1.).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return None


def build_identity(rover_yaml):
    identity = {"git_sha": os.environ.get("ROVER_BUILD_GIT_SHA"),
                "build_id": os.environ.get("ROVER_BUILD_ID")}
    identity["git_sha_source"] = "ROVER_BUILD_GIT_SHA" if identity["git_sha"] else None
    if not identity["git_sha"] and rover_yaml:
        # Only fall back for a symlink install backed by a checkout of this
        # source. An unrelated working-directory HEAD cannot identify a build.
        source = Path(rover_yaml).resolve()
        if source.parts[-5:] == ("ros2_ws", "src", "rover_drive", "config", "rover.yaml"):
            root = source.parents[4]
            if (root / ".git").exists():
                git = ("git", "--no-optional-locks", "-C", str(root))
                identity["git_sha"] = command_output(*git, "rev-parse", "HEAD")
                if identity["git_sha"]:
                    identity["git_sha_source"] = "symlink_install_checkout"
                    dirty = command_output(*git, "status", "--porcelain", "--untracked-files=no", "--", "ros2_ws/src")
                    identity["tracked_source_dirty"] = None if dirty is None else bool(dirty)
    return identity


def clock_snapshot(now):
    monotonic = time.monotonic()
    sync = command_output("timedatectl", "show", "--property=NTPSynchronized", "--value")
    return {
        "wall_time_unix_s": now, "wall_time_utc": datetime.fromtimestamp(now, timezone.utc).isoformat(),
        "monotonic_s": monotonic,
        "boot_id": read_text(Path("/proc/sys/kernel/random/boot_id")) or None,
        "ntp_synchronized": {"yes": True, "no": False}.get(sync),
        "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", "0"),
        "rmw_implementation": os.environ.get("RMW_IMPLEMENTATION"),
    }


def file_hash(source, copy_to=None):
    path = Path(source).expanduser()
    entry = {"path": str(path), "sha256": None}
    try:
        if copy_to:
            shutil.copyfile(path, copy_to)
        digest = hashlib.sha256()
        with Path(copy_to or path).open("rb") as stream:
            for block in iter(lambda: stream.read(262_144), b""):
                digest.update(block)
        entry["sha256"] = digest.hexdigest()
        if copy_to:
            entry["snapshot"] = "config/" + copy_to.name
    except OSError as exc:
        entry["error"] = str(exc)
    return entry


def start_manifest(session, name, topics, modes, launch_file, launch_arguments, share_directory):
    now = time.time()
    clock = clock_snapshot(now)
    session = Path(session)
    arguments = {k: v for k, v in launch_arguments.items() if not SECRET_NAME.search(k)}
    config = session / "config"
    config.mkdir()
    files = {}
    rover_yaml = None
    for package, filenames in CONFIGS.items():
        try:
            share = Path(share_directory(package))
        except LookupError:   # upper layers need not be installed
            continue
        for filename in filenames:
            source = share / "config" / filename
            if filename == "rover.yaml":
                rover_yaml = source
            files[filename] = file_hash(source, config / filename)
        if package == "rover_autonomy":
            files["navigate_rover.xml"] = file_hash(share / "behavior_trees" / "navigate_rover.xml",
                                                    config / "navigate_rover.xml")
    map_base = arguments.get("map")
    if map_base:
        files["saved_map"] = {
            ext: file_hash(map_base + ext) for ext in (".posegraph", ".data", ".home.json", ".yaml", ".pgm")
        }
    manifest = {
        "schema_version": 1, "run_id": session.name, "name": name, "started": now,
        "started_iso": datetime.fromtimestamp(now).astimezone().isoformat(timespec="seconds"),
        "topics": list(topics), "recording_modes": modes, "close_status": "open",
        "build": build_identity(rover_yaml), "launch_file": launch_file or None,
        "launch_arguments": arguments, "files": files, "clock": clock,
        "effective_parameters": {}, "parameter_snapshot_status": "pending",
        "sensors": {},
    }
    write_manifest(session, manifest)
    return manifest


def _records(stream, end):
    """Yield top-level MCAP records, seeking over bodies the caller ignores."""
    while stream.tell() < end:
        opcode, length = RECORD.unpack(stream.read(RECORD.size))
        start = stream.tell()
        if start + length > end:
            raise ValueError("truncated MCAP record")
        yield opcode, length
        stream.seek(start + length)


def _message_indexes(path):
    # Use only uncompressed indexes and Channel records from the summary.
    # Wire layout: https://mcap.dev/spec
    with path.open("rb") as stream:
        if stream.read(len(MCAP_MAGIC)) != MCAP_MAGIC:
            raise ValueError("missing MCAP magic")
        footer_at = stream.seek(-len(MCAP_MAGIC) - RECORD.size - FOOTER.size, os.SEEK_END)
        if RECORD.unpack(stream.read(RECORD.size)) != (0x02, FOOTER.size):
            raise ValueError("missing MCAP footer")
        summary, _, _ = FOOTER.unpack(stream.read(FOOTER.size))
        if stream.read(len(MCAP_MAGIC)) != MCAP_MAGIC or not 8 <= summary <= footer_at:
            raise ValueError("missing MCAP summary")
        channels = {}
        stream.seek(summary)
        for opcode, length in _records(stream, footer_at):
            if opcode == 0x04:
                channel, _, size = CHANNEL.unpack(stream.read(CHANNEL.size))
                if size > length - CHANNEL.size:
                    raise ValueError("invalid MCAP channel name length")
                channels[channel] = stream.read(size).decode("utf-8")
        stream.seek(len(MCAP_MAGIC))
        for opcode, length in _records(stream, summary):
            if opcode == 0x07:
                channel, size = MESSAGE_INDEX.unpack(stream.read(MESSAGE_INDEX.size))
                if size != length - MESSAGE_INDEX.size:
                    raise ValueError("invalid MCAP message index length")
                yield channels[channel], INDEX_ENTRY.iter_unpack(stream.read(size))


def bag_statistics(bag, topics):
    """Return metadata counts and verified gaps between adjacent recorded timestamps."""
    try:
        info = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
        counts = {item["topic_metadata"]["name"]: item["message_count"]
                  for item in info["topics_with_message_count"]}
        if sum(counts.values()) != info["message_count"]:
            raise ValueError("per-topic counts disagree with the metadata total")
    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as exc:
        return {}, f"bag metadata unavailable: {exc}"

    gaps = {}
    try:
        for filename in info["relative_file_paths"]:
            for topic, records in _message_indexes(bag / filename):
                count, previous, gap, reversed_count = gaps.get(topic, (0, None, None, 0))
                for stamp, _ in records:
                    if previous is not None:
                        delta = stamp - previous
                        if delta >= 0:
                            gap = max(gap or 0, delta)
                        else:
                            reversed_count += 1
                    count, previous = count + 1, stamp
                gaps[topic] = count, previous, gap, reversed_count
        if {topic: stat[0] for topic, stat in gaps.items()} != {t: n for t, n in counts.items() if n}:
            raise ValueError("MCAP index counts disagree with bag metadata")
        error = None
    except (OSError, ValueError, TypeError, KeyError, struct.error) as exc:
        gaps.clear()
        error = f"MCAP gap statistics unavailable: {exc}"

    stats = {}
    for topic in dict.fromkeys((*topics, *counts)):
        _, _, gap, backwards = gaps.get(topic, (0, None, None, 0))
        stats[topic] = {"message_count": counts.get(topic, 0),
                        "max_gap_s": gap / 1e9 if gap is not None else None,
                        "backwards_timestamps": None if error else backwards}
    return stats, error


def close_manifest(session, manifest, status, returncode, error, *, stopped, duration_s, oversize_drops):
    stats, stats_error = bag_statistics(Path(session) / "bag", manifest["topics"])
    manifest.update(stopped=stopped, duration_s=round(duration_s, 3),
                    close_status="incomplete" if status == "closed" and stats_error else status,
                    recorder_returncode=returncode, close_error=error,
                    topic_stats=stats, topic_stats_error=stats_error, costmap_oversize_drops=oversize_drops)
    write_manifest(session, manifest)
