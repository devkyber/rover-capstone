"""Offline checks for the incremental Jetson installer. No test starts apt or ROS."""
from contextlib import redirect_stdout
import io
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import MagicMock, patch
import xml.etree.ElementTree as ET


SCRIPT = Path(__file__).resolve().with_name("install_deps.sh")
BASH = (Path(os.environ.get("ProgramFiles", "C:/Program Files")) / "Git/bin/bash.exe"
        if os.name == "nt" else shutil.which("bash"))

# Absent markers simulate missing dpkg entries. Only our fake apt can remove
# these markers. Calls to sudo, apt, package readback and import probes are logged.
MOCKS = r'''
source "$1"
shift
function dpkg-query {
    local pkg=${!#}
    [[ ! -f broken-dpkg ]] || return 2
    if [[ -f "missing-$pkg" ]]; then return 1; fi
    printf installed
}
function sudo {
    [[ $1 == -- ]] || return 99
    shift
    "$@"
}
function apt-get {
    printf '%s\n' "$*" >>apt.log
    [[ ! -f apt-error ]] || return 42
    [[ ! -f leave-missing ]] || return 0
    local arg
    for arg; do
        if [[ -f "missing-$arg" ]]; then rm -- "missing-$arg"; fi
    done
}
function verify_runtime {
    printf '%s\n' "$*" >>verify.log
    [[ ! -f bad-import ]]
}
function check_platform { [[ ! -f no-underlay ]]; }
main "$@"
'''


class InstallerTests(unittest.TestCase):
    def setUp(self):
        if not BASH or not Path(BASH).is_file():
            self.skipTest("requires bash")
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name)

    def run_shell(self, source, *args):
        return subprocess.run([str(BASH), "-c", source, "fixture", SCRIPT.as_posix(), *args],
                              cwd=self.path, capture_output=True, text=True, timeout=20)

    def test_default_and_explicit_dry_run_never_install(self):
        marker = self.path / "missing-python3-scipy"
        marker.touch()
        for options in [(), ("--dry-run",)]:
            result = self.run_shell(MOCKS, *options)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("missing   python3-scipy", result.stdout)
            self.assertIn("apt-get --no-install-recommends --no-remove install -y python3-scipy", result.stdout)
            self.assertNotIn("iceoryx", result.stdout)
            self.assertIn("installed python3-opencv", result.stdout)
        self.assertEqual(list(self.path.iterdir()), [marker])

    def test_install_rechecks_and_second_install_does_no_apt_work(self):
        for name in ("python3-scipy", "ros-humble-message-filters"):
            (self.path / ("missing-" + name)).touch()
        for _ in range(2):
            result = self.run_shell(MOCKS, "--install")
            self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((self.path / "apt.log").read_text().splitlines(), [
            "--no-install-recommends --no-remove install -y python3-scipy ros-humble-message-filters"])
        checks = (self.path / "verify.log").read_text().splitlines()
        self.assertEqual(len(checks), 2)
        self.assertTrue(checks[0].startswith("/opt/ros/humble/local_setup.bash /usr/bin/python3 install 0 0 "))

    def test_transaction_failure_and_dpkg_readback_failure_propagate(self):
        marker = self.path / "missing-python3-scipy"
        marker.touch()
        (self.path / "apt-error").touch()
        self.assertEqual(self.run_shell(MOCKS, "--install").returncode, 42)
        (self.path / "apt-error").unlink()
        (self.path / "leave-missing").touch()
        result = self.run_shell(MOCKS, "--install")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("still missing", result.stderr)
        self.assertFalse((self.path / "verify.log").exists())

    def test_unreadable_dpkg_database_or_absent_underlay_never_triggers_apt(self):
        broken = self.path / "broken-dpkg"
        broken.touch()
        result = self.run_shell(MOCKS, "--install")
        self.assertEqual(result.returncode, 2)
        self.assertIn("dpkg-query failed", result.stderr)
        broken.unlink()
        (self.path / "no-underlay").touch()
        (self.path / "missing-python3-scipy").touch()
        self.assertNotEqual(self.run_shell(MOCKS, "--install").returncode, 0)
        self.assertFalse((self.path / "apt.log").exists())

    def test_read_only_verification_fails_for_missing_package_and_broken_import(self):
        marker = self.path / "missing-python3-scipy"
        marker.touch()
        self.assertNotEqual(self.run_shell(MOCKS, "--verify").returncode, 0)
        marker.unlink()
        (self.path / "bad-import").touch()
        for action in ("--verify", "--install"):
            self.assertNotEqual(self.run_shell(MOCKS, action).returncode, 0)
        self.assertFalse((self.path / "apt.log").exists())

    def test_profiles_match_retained_layer_manifest_and_optional_consumers(self):
        result = self.run_shell(MOCKS)
        manifest = SCRIPT.parent.parent / "ros2_ws/src/rover_depth_layer/package.xml"
        for tag in ("buildtool_depend", "depend", "test_depend"):
            for item in ET.parse(manifest).findall(tag):
                self.assertIn("installed ros-humble-" + item.text.replace("_", "-"), result.stdout)
        for package in ("python3-scipy", "libxtensor-dev", "libxsimd-dev", "libeigen3-dev", "nlohmann-json3-dev",
                        "ros-humble-rclcpp-components", "ros-humble-yaml-cpp-vendor",
                        "ros-humble-ament-cmake-pytest", "ros-humble-ament-cmake-test",
                        "ros-humble-nav2-smac-planner", "ros-humble-nav2-regulated-pure-pursuit-controller",
                        "ros-humble-nav2-mppi-controller", "ros-humble-nav2-rotation-shim-controller",
                        "ros-humble-stereo-msgs", "ros-humble-message-filters"):
            self.assertIn("installed " + package, result.stdout)
        opts = ("--with-shm", "--with-cyclone", "--with-ess")
        result = self.run_shell(MOCKS, "--verify", *opts)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("verify 1 1", (self.path / "verify.log").read_text())
        for package in ("nav2-smac-planner", "nav2-mppi-controller", "nav2-rotation-shim-controller",
                        "stereo-msgs", "rmw-cyclonedds-cpp", "iceoryx-posh"):
            self.assertEqual(result.stdout.count("installed ros-humble-" + package + "\n"), 1)
        self.assertIn("installed python3-opencv", result.stdout)
        self.assertNotIn("installed ros-humble-isaac-ros-ess", result.stdout)

    def test_invalid_options_exit_before_probing(self):
        for options in [("--install", "--dry-run"), ("--misspelled",)]:
            self.assertEqual(self.run_shell(MOCKS, *options).returncode, 2)
        self.assertEqual(list(self.path.iterdir()), [])

    def test_sources_humble_before_the_selected_system_interpreter_and_propagates_failure(self):
        (self.path / "setup.bash").write_text("export ROS_DISTRO=humble\n", encoding="ascii")
        python = self.path / "probe"
        python.write_bytes(b'#!/bin/bash\n[[ $ROS_DISTRO == humble && $PYTHONDONTWRITEBYTECODE == 1 '
                           b'&& $PYTHONNOUSERSITE == 1 ]] || exit 54\nprintf "%s\\n" "$@" >args\ncat >runtime.py\nexit 7\n')
        python.chmod(0o755)
        call = 'source "$1"; verify_runtime ./setup.bash ./probe verify 0 0 message_filters'
        self.assertEqual(self.run_shell(call).returncode, 7)
        self.assertEqual((self.path / "args").read_text().splitlines(), ["-B", "-", "verify", "0", "0", "message_filters"])
        compile((self.path / "runtime.py").read_text(), "verify_runtime", "exec")
        (self.path / "args").unlink()
        (self.path / "setup.bash").write_text("return 29\n")
        self.assertEqual(self.run_shell(call).returncode, 29)
        self.assertFalse((self.path / "args").exists())

    def test_overlay_probe_loads_both_exports_and_rejects_stale_metadata_or_library(self):
        # Exercise the actual Python passed to /usr/bin/python3 using the shipped
        # XML and fake package indices. Only ROS/Python/native dependencies are mocked.
        (self.path / "setup.bash").write_text("export ROS_DISTRO=humble\n")
        probe = self.path / "probe"
        probe.write_bytes(b"#!/bin/bash\ncat >runtime.py\n")
        probe.chmod(0o755)
        result = self.run_shell('source "$1"; verify_runtime ./setup.bash ./probe verify 0 0')
        self.assertEqual(result.returncode, 0, result.stderr)
        code = compile((self.path / "runtime.py").read_text(), "verify_runtime", "exec")
        modules = {name: MagicMock() for name in ("ament_index_python", "ament_index_python.resources",
                   "ament_index_python.packages", "message_filters", "scipy", "scipy.sparse",
                   "scipy.sparse.csgraph", "sensor_msgs_py", "stereo_msgs", "stereo_msgs.msg")}
        modules["scipy"].__version__ = "fixture"
        modules["scipy"].__file__ = "fixture/scipy"
        xml_for = {"rover_depth_layer": ("nav2_costmap_2d", "layers.xml"),
                   "rover_mppi_critics": ("nav2_mppi_controller", "critics.xml")}
        def resource(key, name):
            category, xml = xml_for[name]
            self.assertEqual(key, category + "__pluginlib__plugin")
            return xml, self.path.as_posix()
        modules["ament_index_python.resources"].get_resource.side_effect = resource
        for name, (_, xml) in xml_for.items():
            shutil.copyfile(SCRIPT.parent.parent / "ros2_ws/src" / name / xml, self.path / xml)
        with patch.dict(sys.modules, modules), patch.object(sys, "argv", ["-", "verify", "0", "0"]), \
                patch("ctypes.CDLL") as load, redirect_stdout(io.StringIO()):
            exec(code, {})
            self.assertEqual([Path(call.args[0]).name for call in load.call_args_list],
                             ["librover_depth_layer.so", "librover_mppi_critics.so"])
            load.side_effect = OSError("missing transitive library")
            with self.assertRaisesRegex(OSError, "transitive"):
                exec(code, {})
            (self.path / "layers.xml").write_text("<library path='old'/>")
            with self.assertRaisesRegex(SystemExit, "Missing plugin export"):
                exec(code, {})


if __name__ == "__main__":
    unittest.main()
