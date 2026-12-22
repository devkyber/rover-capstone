"""Stage a Python-only One pilot update using a verified native installation.

Run on the target as an unprivileged user with a separate staging root.
Never edits the live install or switches releases. The frozen build command
describes the native base. The hashed pilot-refresh.json records the overlay.
"""
import argparse
import json
from pathlib import Path
import re
import shutil

import deploy_frozen as df


# Explicit non-actuating Python companions. No drive control, calibration,
# C++ objects, dependencies or launch files may change in a source refresh.
COMPANIONS = {"ros2_ws/src/rover_drive/rover_drive/station_autonomy.py",
              "ros2_ws/src/rover_drive/rover_drive/clip_recorder.py",
              "ros2_ws/src/rover_drive/rover_drive/run_manifest.py",
              "ros2_ws/src/rover_drive/rover_drive/run_recorder.py"}


def changes(old, new):
    changed = []
    for name in sorted(set(old) | set(new)):
        if old.get(name) == new.get(name):
            continue
        # Notes and Station sources stay outside the installed workspace.
        if (name in ("docs/08_plan.md", "station/web/battery.js", "station/web/main.js")
                and name in old and name in new and old[name]["mode"] == new[name]["mode"] == 0o644):
            continue
        if (name in ("ros2_ws/src/rover_drive/test/test_recorder_shutdown.py", "station/web/test_battery.mjs")
                and name in new and new[name]["mode"] == 0o644
                and (name not in old or old[name]["mode"] == new[name]["mode"])):
            continue
        if name in ("tools/one/refresh_pilot.py", "tools/one/test_refresh_pilot.py",
                    "ros2_ws/src/rover_autonomy/test/test_one.py",
                    "ros2_ws/src/rover_drive/test/test_field_recording.py",
                    "ros2_ws/src/rover_drive/test/test_station_autonomy.py",
                    "station/web/map.js", "station/web/test_map.mjs"):
            continue
        if (name not in old or name not in new
                or (name not in COMPANIONS and not re.fullmatch(
                    r"ros2_ws/src/rover_autonomy/rover_autonomy/one/[a-z_]+\.py", name))
                or old[name]["mode"] != new[name]["mode"]):
            raise df.DeployError(f"full build required for {name}")
        changed.append(name)
    if not changed:
        raise df.DeployError("no pilot module changed")
    return changed


def refresh(base, stage, archive, sha):
    base, stage = base.resolve(), stage.resolve()
    if base == stage or stage.is_relative_to(base):
        raise df.DeployError("use an independent staging directory")
    current = df.selected(base, "current")
    src = base/"releases"/current/"src"
    prior = json.loads((src/df.SOURCE_MANIFEST).read_text())
    receipt = df.verify(base, current)

    def build(release):
        target = release/"src"
        new = json.loads((target/df.SOURCE_MANIFEST).read_text())
        modules = changes(prior["files"], new["files"])
        install = target/"ros2_ws/install"
        shutil.copytree(src/"ros2_ws/install", install, symlinks=True)
        if df.install_inventory(install) != receipt["install"]:
            raise df.DeployError("native installation changed while copying")
        for name in modules:
            path = Path(name)
            module = path.relative_to("ros2_ws/src", path.parts[2])
            dst, = install.glob("**/dist-packages/" + module.as_posix())
            if dst.is_symlink() or not dst.resolve().is_relative_to(install) or df.digest(dst) != df.digest(src/path):
                raise df.DeployError(f"unexpected installed module {name}")
            compile((target/path).read_bytes(), name, "exec")
            shutil.copyfile(target/path, dst)
            for cache in (dst.parent/"__pycache__").glob(path.stem + ".*.pyc"):
                cache.unlink()
        info = df.encoded(dict(native_base=current, base_receipt=df.release_pin(receipt),
                               method="python-source-only", modules=modules))
        (install/"share/rover_autonomy/pilot-refresh.json").write_bytes(info)
        (release/"build.log").write_bytes(info)

    return df.stage(archive, sha, stage, builder=build)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("base", "stage", "archive"):
        parser.add_argument("--"+key, required=True, type=Path)
    parser.add_argument("--sha256", required=True)
    args = parser.parse_args()
    print(refresh(args.base, args.stage, args.archive, args.sha256))
