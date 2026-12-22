"""Build and audit the two S27 release slots in an isolated Linux container.

The cutover script consumes this exact prefix, including the external pins.
No device access, SSH, service control or ROS node startup.
"""
import argparse
import json
from pathlib import Path
import platform
import shutil
import subprocess
import tarfile

import yaml

from audit_install import inspect
import deploy_frozen as df

PREFIX = Path("/opt/rover-one")
ROOT = PREFIX / "rover-releases"
BASE = "c6ae6ffd7b556ef040eec2c095a79747851170c4"


def freeze(repo, out, commit):
    out.mkdir(parents=True, exist_ok=False)
    if commit == BASE:
        raise ValueError("One commit required")
    items = {}
    for name, sha in (("previous", BASE), ("candidate", commit)):
        items[name] = df.pack(repo, sha, out/(name+".tar"))
        items[name]["archive"] = name+".tar"
    manifest = out/"inputs.json"
    manifest.write_bytes(df.encoded(items))
    print(df.digest(manifest))


def audit(root, release, machine, candidate):
    receipt = df.verify(root, release)
    install = root/"releases"/release/"src/ros2_ws/install"
    config = yaml.safe_load((install/"share/rover_drive/config/rover.yaml").read_text())
    if config["drive"]["ros__parameters"]["max_drive_raw"] != 70:
        raise ValueError("installed drive cap mismatch")
    result = inspect(install, machine)
    if not result["pass"]:
        raise ValueError(result)
    if candidate and "lib/libone_grid.so" not in result["elf_files"]:
        raise ValueError("native pilot missing")
    if not candidate and receipt["commit"] != BASE:
        raise ValueError("unexpected fallback")
    # Load installed modules in a clean environment without opening any device.
    probe = """import rover_drive.bringup, rover_autonomy.companion_nodes as hosts
import rover_autonomy.mission_node, rover_drive.station_link
from rover_autonomy.bringup import autonomy_nodes
hosts.factories(None)
"""
    if candidate:
        probe += """import rover_autonomy.one_node, rover_autonomy.one_launch
from rover_autonomy.one.session import Session
from rover_autonomy.one import native
assert native.solver is not None
"""
    env = {"PATH":"/usr/local/bin:/usr/bin:/bin", "HOME":str(Path.home()),
           "PYTHONDONTWRITEBYTECODE":"1", "PYTHONNOUSERSITE":"1",
           "ZERO_GRID":str(install/"lib/libone_grid.so"), "OPENBLAS_NUM_THREADS":"1"}
    subprocess.run(["bash", "-ec", 'source /opt/ros/humble/setup.bash; source "$1"; python3 -c "$2"',
                    "one", str(install/"setup.bash"), probe], cwd="/", check=True, env=env, timeout=120)
    return len(result["elf_files"])


def verify_slots(prefix, machine):
    spec = json.loads((prefix/"slots.json").read_text())
    if spec["machine"] != machine:
        raise ValueError("wrong CPU architecture")
    for name in ("previous", "candidate"):
        audit(prefix/"rover-releases", spec[name], machine, name == "candidate")
    return spec


def build(inputs, sha, out, machine):
    if platform.machine() != machine or df.digest(inputs/"inputs.json") != sha:
        raise ValueError("machine or input manifest mismatch")
    items = json.loads((inputs/"inputs.json").read_text())
    if PREFIX.exists():
        raise ValueError("use a fresh build container")
    PREFIX.mkdir()
    slots = {"machine": machine}
    for name in ("previous", "candidate"):
        src = inputs/(name+".tar")
        try:
            release = df.stage(src, items[name]["sha256"], ROOT)
        finally:
            for log in ROOT.glob("releases/*/build.log"):
                shutil.copyfile(log, out/(log.parent.name+".log"))
        slots[name] = release
        slots[name+"_elfs"] = audit(ROOT, release, machine, name == "candidate")
        df.activate(ROOT, release)
    # Exercise rollback and restore against actual installed bytes.
    if df.activate(ROOT, rollback=True) != slots["previous"]:
        raise RuntimeError("rollback failed")
    df.activate(ROOT, slots["candidate"])
    binary = ROOT/"current/src/ros2_ws/install/lib/libone_grid.so"
    original = binary.read_bytes()
    try:
        binary.write_bytes(original+b"corruption test")
        try:
            df.verify(ROOT, slots["candidate"])
        except df.DeployError:
            pass
        else:
            raise RuntimeError("corruption accepted")
    finally:
        binary.write_bytes(original)
    df.verify(ROOT, slots["candidate"])
    (PREFIX/"slots.json").write_bytes(df.encoded(slots))
    kit = ROOT/"current/src/tools/one"
    shutil.copytree(kit, PREFIX/"kit", ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    name = "rover-one-" + machine
    archive = out/(name+".tar.gz")
    def keep(info):
        if info.name.endswith(("/src/ros2_ws/build", "/src/ros2_ws/log")):
            return None
        return info
    with tarfile.open(archive, "x:gz", compresslevel=1) as tar:
        tar.add(PREFIX, arcname=PREFIX.name, filter=keep)
    slots["sha256"] = df.digest(archive)
    (out/(name+".json")).write_bytes(df.encoded(slots))
    print(json.dumps(slots))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)
    pc = sub.add_parser("freeze")
    pc.add_argument("commit")
    pc.add_argument("output", type=Path)
    container = sub.add_parser("build")
    container.add_argument("sha256")
    container.add_argument("--machine", choices=["aarch64", "x86_64"], default="aarch64")
    sub.add_parser("verify")
    args = parser.parse_args()
    if args.cmd == "freeze":
        freeze(Path(__file__).resolve().parents[2], args.output, args.commit)
    elif args.cmd == "build":
        build(Path("/inputs"), args.sha256, Path("/out"), args.machine)
    else:
        print(json.dumps(verify_slots(PREFIX, "aarch64")))
