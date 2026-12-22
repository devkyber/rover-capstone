"""Supervised hour on the rover. No motion publisher or automatic E-STOP release.

The operator controls Station and authorizes each step. Only the recorder
receives start/stop requests. Copy finalized data to the mounted field disk.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import select
import shutil
import subprocess
import sys
import time

from one_preflight import LOG_ROOT, MIN_DISK_FREE_GIB, GIB

ROOT = Path(LOG_ROOT)
KIT = Path(__file__).resolve().parent
STEPS = [
    (7, "Parked checks", "Visually check straight wheels, both sensor windows, floor, pack, Station link and E-STOP. Verify cap 70."),
    (12, "Manual", "On a cleared level lane verify steering signs, release, E-STOP and fresh Station feedback. Park and cancel."),
    (19, "Short GOTO", "Mark start. Command 0.5 m ahead in clear space. Verify DONE, no stall or contact. Then HOME within 0.30 m."),
    (28, "GOTO", "Run the marked hallway out and back, then the surveyed approach between fixed obstacles. Check measured endpoint and map."),
    (36, "Avoid", "Use a soft tall target, then a stationary low proxy. Stop before contact. No person in the travel zone."),
    (48, "EXPLORE", "Use the bounded cleared area and doorway. Check new coverage, motion and return. Cancel on drift, prolonged stall or intervention."),
    (54, "Inverted", "Only with separate handling clearance. Park and isolate before repositioning. Check the inverted frame and map. Use a fresh short GOTO only after inverted preflight."),
]


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as src:
        for block in iter(lambda: src.read(4*1024**2), b""):
            h.update(block)
    return h.hexdigest()


def assert_closed(folder):
    manifest = json.loads((folder/"run.json").read_text())
    bags = list((folder/"bag").glob("*.mcap"))
    if manifest.get("close_status") != "closed" or not bags:
        raise RuntimeError(f"unfinished recorder session {folder.name}")
    for bag in folder.rglob("*.mcap"):
        with bag.open("rb") as f:
            f.seek(-37, 2)
            tail = f.read()
        if tail[:9] != b"\x02\x14\0\0\0\0\0\0\0" or tail[-8:] != b"\x89MCAP0\r\n":
            raise RuntimeError(f"unfinished MCAP {bag.name}")


def copy_session(folder, destination):
    """Atomic visibility, no overwrite or removal of the onboard source."""
    if folder.is_symlink() or any(p.is_symlink() for p in folder.rglob("*")):
        raise ValueError("recording contains a symlink")
    assert_closed(folder)
    target = destination/folder.name
    pending = destination/(folder.name+".partial")
    if target.exists() or pending.exists():
        raise FileExistsError(folder.name)
    shutil.copytree(folder, pending, copy_function=shutil.copyfile)
    hashes = {}
    for src in sorted(folder.rglob("*")):
        if src.is_file():
            name = src.relative_to(folder)
            hashes[name.as_posix()] = digest(src)
            if hashes[name.as_posix()] != digest(pending/name):
                raise RuntimeError(f"copy mismatch {name}")
    assert_closed(pending)
    (pending/"copy-sha256.json").write_text(json.dumps(hashes, indent=2))
    pending.rename(target)
    return target


def prompt(message, expected, deadline):
    print(message, f"Type {expected} to continue. Anything else ends the test.", flush=True)
    remaining = deadline-time.monotonic()
    if remaining <= 0 or not select.select([sys.stdin], [], [], remaining)[0]:
        raise RuntimeError("stage time expired. Stop via Station now.")
    if sys.stdin.readline().strip() != expected:
        raise RuntimeError("operator ended test")


def record(action):
    payload = json.dumps({"action": action, "name": "one_hour"})
    subprocess.run(["ros2", "topic", "pub", "--once", "/rover/recorder/command",
                    "std_msgs/msg/String", json.dumps({"data":payload})], check=True, timeout=12)


def wait_for_recording(before, deadline):
    # NEW RUN first closes the boot bag (up to 8 s plus manifest indexing).
    # Directory creation alone does not mean the new writer is receiving data.
    previous = None
    while time.monotonic() < deadline:
        folders = [p for p in set(ROOT.iterdir())-before if p.is_dir()]
        if len(folders) > 1:
            raise RuntimeError("multiple recorder sessions started")
        if folders and (folders[0]/"run.json").is_file():
            folder = folders[0]
            manifest = json.loads((folder/"run.json").read_text())
            if (folder.is_symlink() or manifest.get("run_id") != folder.name
                    or manifest.get("name") != "one_hour" or manifest.get("close_status") != "open"):
                raise RuntimeError("expected the active one_hour recording")
            size = sum(part.stat().st_size for part in (folder/"bag").glob("*.mcap"))
            if previous is not None and size > previous > 0:
                return folder
            previous = size
        time.sleep(.5)
    raise RuntimeError("no growing one_hour recording within startup window")


def check(out, face):
    source = Path("/opt/rover-one/rover-releases/current/src").resolve()
    cmd = [sys.executable, str(KIT/"one_preflight.py"), "--expect", face, "--root", str(source), "--json"]
    result = subprocess.run(cmd, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=120)
    with (out/(face+".log")).open("a") as log:
        log.write(result.stdout)
    print(result.stdout, flush=True)
    result.check_returncode()


def hour(destination):
    started = time.monotonic()
    out = destination/time.strftime("one-%Y%m%d-%H%M%S")
    out.mkdir()
    prompt("Operator present, spotter ready, explicit test clearance?", "AUTHORIZED", started+120)
    check(out, "upright")
    before = set(ROOT.iterdir())
    try:
        record("new_run")
        session = wait_for_recording(before, time.monotonic()+40)
        print("Recording", session.name, flush=True)
        check(out, "upright")
        for end, title, instructions in STEPS:
            until = started + 60*end
            prompt(f"By minute {end} · {title}. {instructions}\nSpecific authorization for this step?", "GO", until)
            if title == "Inverted":
                prompt("Parked and set down, verified inverted?", "READY", until)
                check(out, "inverted")
            prompt("Use Station. Stop on any fault. Park, cancel and confirm the step passed.", "PASS", until)
            with (out/"steps.jsonl").open("a") as log:
                print(json.dumps(dict(step=title, elapsed=time.monotonic()-started)), file=log)
    finally:
        print("Stop and cancel via Station. Closing recorder and copying data.", flush=True)
        try:
            record("stop")
        finally:
            time.sleep(15)  # allow the clip recorder's post-trigger window
            deadline = time.monotonic()+40
            failures = []
            for folder in sorted(set(ROOT.iterdir())-before):
                if not folder.is_dir():
                    continue
                try:
                    while True:
                        try:
                            assert_closed(folder)
                            break
                        except (OSError, ValueError, RuntimeError):
                            if time.monotonic() >= deadline:
                                raise
                            time.sleep(1)
                    print("Verified", copy_session(folder, out))
                except Exception as exc:
                    failures.append(str(exc))
            if failures or not list(out.glob("*/copy-sha256.json")):
                raise RuntimeError(f"copy incomplete, preserve onboard originals. {failures}")
            if time.monotonic()-started > 3600:
                raise RuntimeError("copy exceeded one-hour window")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mount", type=Path, help="existing external mount point with free space")
    ap.add_argument("--authorized", action="store_true")
    args = ap.parse_args()
    if not args.authorized or not args.mount.is_mount() or args.mount.resolve() == Path("/"):
        ap.error("explicit operator authorization and a separate mounted destination required")
    if shutil.disk_usage(args.mount).free < MIN_DISK_FREE_GIB*GIB:
        ap.error("insufficient destination space")
    hour(args.mount.resolve())
