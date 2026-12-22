#!/usr/bin/env bash
# Incremental dependencies for an existing Ubuntu 22.04 / ROS 2 Humble rover.
# The base image, ROS apt source and original navigation stack come from install_ros.sh.
set -eo pipefail

usage() {
    cat <<'HELP'
Usage: bash jetson/install_deps.sh [--dry-run | --install | --verify] [options]
  --dry-run       List installed/missing Debian packages and the exact apt command (default).
  --install       Install missing packages only, then verify the Humble underlay and imports.
  --verify        Read-only checks of the workspace, plugins and packaged NanoDet CPU fallback.
                  Source ros2_ws/install/setup.bash after building and before this check.
  --with-cyclone  Include Cyclone DDS for UDP.
  --with-shm      Include Cyclone DDS and Iceoryx; verify the RouDi executable is available.
  --with-ess      Include public ROS/OpenCV dependencies for Light ESS. At verification time
                  the NVIDIA ESS package and a target-built ESS_ENGINE are required.
HELP
}

# These are prerequisites of the existing Jetson installation. The incremental
# package list cannot provision an operating system or configure an apt source.
check_platform() {
    if [[ ! -r "$1" || ! -x "$2" ]]; then
        echo "Need $1 and $2 from the existing Humble installation." >&2
        return 1
    fi
}

# Run probes in a subshell. Keep Python user-site modules and bytecode out of the
# check; Humble's PYTHONPATH must be preserved for the system Python bindings.
verify_runtime() (
    local setup_file=$1 system_python=$2
    shift 2
    check_platform "$setup_file" "$system_python" || exit $?
    export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
    source "$setup_file" || exit $?
    [[ ${ROS_DISTRO:-} == humble ]] || { echo "Expected ROS_DISTRO=humble." >&2; exit 1; }
    "$system_python" -B - "$@" <<'PY'
import ctypes
import os
import sys
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from ament_index_python.resources import get_resource
from message_filters import Subscriber, TimeSynchronizer
from scipy import ndimage
from scipy.sparse import coo_matrix, csr_matrix
from scipy.sparse.csgraph import dijkstra
from sensor_msgs_py import point_cloud2
from stereo_msgs.msg import DisparityImage
import cv2
import numpy as np
import scipy
import yaml

mode, ess, shm, *ros_packages = sys.argv[1:]
for name in ros_packages:
    get_package_prefix(name)
print(f"System Python {sys.executable}, SciPy {scipy.__version__} ({scipy.__file__}), OpenCV {cv2.__version__}; Humble imports OK.")
if ess == "1":
    get_package_prefix("isaac_ros_ess")
    engine = Path(os.environ.get("ESS_ENGINE", ""))
    for path in (engine, engine.parent / "plugins/aarch64/ess_plugins.so"):
        if not path.is_file() or path.stat().st_size == 0:
            sys.exit(f"Missing ESS engine or plugin at {path}. See docs/03_setup.md.")
if shm == "1":
    from shutil import which
    if not which("iox-roudi"):
        sys.exit("Cannot find iox-roudi in the sourced Humble environment.")
    print("Found iox-roudi. SHM readiness still requires a configured, running daemon in the rover IPC namespace.")
def check_plugins(name, category, expected, base_class):
    exported, prefix = get_resource(category + "__pluginlib__plugin", name)
    for entry in exported.splitlines():
        xml = ElementTree.parse(Path(prefix) / entry)
        for desc in xml.iter("library"):
            types = {c.get("type") for c in desc.findall("class") if c.get("base_class_type") == base_class}
            if desc.get("path") == name and set(expected) <= types:
                library = Path(prefix) / "lib" / f"lib{name}.so"
                ctypes.CDLL(str(library))
                print(f"Verified {', '.join(expected)} in {library}.")
                return
    sys.exit(f"Missing plugin export {expected} in the sourced overlay.")

if mode == "verify":
    from rover_autonomy.people import nanodet_heads
    from rover_autonomy.person_inference import CPU, INPUT_SHAPE, MODEL_NAME, _opencv_backend, _ort_backend
    from rosbag2_py import get_registered_writers

    install = Path(os.environ["ROVER_VERIFY_INSTALL"]).resolve()
    manifests = sorted(install.parent.glob("src/*/package.xml"))
    if not manifests:
        sys.exit(f"No source package manifests beside {install}.")
    for manifest in manifests:
        package = ElementTree.parse(manifest).findtext("name")
        prefix = Path(get_package_prefix(package)).resolve()
        if not prefix.is_relative_to(install):
            sys.exit(f"{package} resolves to {prefix}, outside {install}.")
    print(f"Verified all {len(manifests)} source packages in {install}.")
    for package, name in (("rover_estimation", "estimator_component"),
                          ("rover_lidar", "scan_upright_component"),
                          ("rover_mission_bt", "rover_mission_bt")):
        library = Path(get_package_prefix(package)) / "lib" / f"lib{name}.so"
        ctypes.CDLL(str(library))
        print(f"Loaded {library}.")
    # A stale ament export can survive a missing binary or shared dependency.
    # Loading the class libraries requires neither a running ROS node nor hardware.
    check_plugins("rover_depth_layer", "nav2_costmap_2d",
                  ("rover_depth_layer::RetainedObstacleLayer", "rover_depth_layer::MapDepthLayer"),
                  "nav2_costmap_2d::Layer")
    check_plugins("rover_mppi_critics", "nav2_mppi_controller",
                  ("mppi::critics::SwerveSteerCritic", "mppi::critics::PeopleCritic"),
                  "mppi::critics::CriticFunction")
    if "mcap" not in get_registered_writers():
        sys.exit("MCAP writer is unavailable in rosbag2.")
    model = Path(get_package_share_directory("rover_autonomy")) / "models" / MODEL_NAME
    if not model.is_file() or not model.stat().st_size:
        sys.exit(f"Missing installed NanoDet model: {model}.")
    blob = np.zeros(INPUT_SHAPE, np.float32)
    cv2.setNumThreads(1)
    cpu_backend = f"OpenCV {cv2.__version__}"
    try:
        nanodet_heads(_opencv_backend(cv2, model)(blob))
    except (cv2.error, ValueError) as error:
        print(f"NanoDet OpenCV CPU probe failed: {error}", file=sys.stderr)
        try:
            import onnxruntime as ort
            nanodet_heads(_ort_backend(ort, model, CPU)(blob))
        except Exception as cpu_error:
            sys.exit(f"NanoDet requires a working CPU backend: {cpu_error}")
        cpu_backend = f"ONNX Runtime {ort.__version__}"
    print(f"Verified {model.name} with {cpu_backend} CPU inference and verified the MCAP writer.")
PY
)

installed() {
    local status rc
    if status=$(dpkg-query -W '-f=${db:Status-Status}' "$1" 2>/dev/null); then
        [[ $status == installed ]]
    else
        rc=$?
        if (( rc != 1 )); then echo "dpkg-query failed for $1 (status $rc)." >&2; fi
        return "$rc"
    fi
}

optional_tensorrt() {
    # JetPack 6.2.1 supplies CUDA and TensorRT. NanoDet uses that runtime,
    # plus python3-libnvinfer and libnvinfer-bin if missing. The package ships
    # its model and builds a local plan, with no Python GPU wheel required.
    local mode=$1 package version
    local -a missing=() matching=() apt_cmd=(apt-get --no-install-recommends --no-remove install -y)
    [[ -r /etc/nv_tegra_release && $(dpkg --print-architecture) == arm64 ]] || return 0
    for package in python3-libnvinfer libnvinfer-bin; do
        installed "$package" || missing+=("$package")
    done
    (( ${#missing[@]} )) || { echo "Optional TensorRT bindings and trtexec packages are installed."; return 0; }
    echo "Optional TensorRT packages absent: ${missing[*]} (NanoDet has a CPU fallback)."
    [[ $mode == install ]] || return 0
    # Match the already-installed JetPack runtime rather than upgrading the
    # NVIDIA compute stack as a side effect of installing optional tools.
    if ! installed libnvinfer10 || ! version=$(dpkg-query -W '-f=${Version}' libnvinfer10); then
        echo "TensorRT 10 runtime absent. Skipping optional TensorRT install."
        return 0
    fi
    for package in "${missing[@]}"; do
        if ! apt-cache show "$package=$version" >/dev/null 2>&1; then
            echo "No JetPack APT package for $package=$version. Skipping optional TensorRT install."
            return 0
        fi
        matching+=("$package=$version")
    done
    if (( EUID != 0 )); then apt_cmd=(sudo -- "${apt_cmd[@]}"); fi
    "${apt_cmd[@]}" "${matching[@]}" || echo "Optional TensorRT install failed. Check the JetPack APT source."
}

main() {
    local mode='' cyclone=0 shm=0 ess=0 arg package rc
    local -a ros_packages packages missing=() apt_cmd=()
    for arg do
        case "$arg" in
            --dry-run|--install|--verify)
                [[ -z $mode ]] || { echo "Choose one action." >&2; return 2; }
                mode=${arg#--} ;;
            --with-cyclone) cyclone=1 ;;
            --with-shm) cyclone=1; shm=1 ;;
            --with-ess) ess=1 ;;
            --help|-h) usage; return 0 ;;
            *) echo "Unknown option: $arg" >&2; usage >&2; return 2 ;;
        esac
    done
    mode=${mode:-dry-run}
    # Delta from 2998556 plus the packages needed by the normal colcon build.
    # Budget/tour uses SciPy. Native D455 uses message_filters and sensor_msgs_py.
    # stereo_msgs and the rotation shim are unconditional autonomy manifest deps.
    packages=(build-essential cmake python3-colcon-common-extensions python3-pytest python3-numpy python3-serial
              python3-scipy python3-opencv python3-yaml libxtensor-dev libxsimd-dev libeigen3-dev nlohmann-json3-dev
              libyaml-cpp-dev ros-humble-ros-base ros-humble-navigation2 python3-gi
              gir1.2-gstreamer-1.0 gstreamer1.0-plugins-base
              gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly)
    ros_packages=(realsense2_camera slam_toolbox nav2_bringup rosbag2_py rosbag2_storage_mcap
                  message_filters sensor_msgs_py stereo_msgs ament_cmake ament_cmake_python ament_index_cpp
                  nav2_costmap_2d pluginlib rclcpp rclcpp_components sensor_msgs tf2 tf2_ros yaml_cpp_vendor
                  ament_cmake_pytest ament_cmake_test)
    # The deployed graph uses SmacPlanner2D and Omni MPPI. The workspace also
    # builds the comparison controllers and enables package tests by default.
    ros_packages+=(nav2_smac_planner nav2_regulated_pure_pursuit_controller nav2_rotation_shim_controller
                   nav2_mppi_controller nav2_collision_monitor behaviortree_cpp_v3 ament_cmake_gtest nav2_util)
    if (( cyclone )); then ros_packages+=(rmw_cyclonedds_cpp); fi
    # Plain CMake package: verify its binary via PATH, not the ROS ament index.
    if (( shm )); then packages+=(ros-humble-iceoryx-posh); fi
    if (( ess )); then
        echo "ESS also requires NVIDIA Isaac ROS ESS, a target-built ESS_ENGINE and its plugins/aarch64/ess_plugins.so (docs/03_setup.md)."
    fi
    for package in "${ros_packages[@]}"; do packages+=("ros-humble-${package//_/-}"); done
    command -v dpkg-query >/dev/null || { echo "Package inventory unavailable: need Debian dpkg-query." >&2; return 1; }
    for package in "${packages[@]}"; do
        if installed "$package"; then printf 'installed %s\n' "$package"
        else
            rc=$?
            (( rc == 1 )) || return "$rc"
            missing+=("$package")
            printf 'missing   %s\n' "$package"
        fi
    done
    if (( ${#missing[@]} )); then
        apt_cmd=(apt-get --no-install-recommends --no-remove install -y "${missing[@]}")
        if (( EUID != 0 )); then apt_cmd=(sudo -- "${apt_cmd[@]}"); fi
        printf 'Package transaction:'; printf ' %q' "${apt_cmd[@]}"; printf '\n'
        case "$mode" in
            dry-run) optional_tensorrt "$mode"; return 0 ;;
            verify) return 1 ;;
            install)
                check_platform /opt/ros/humble/local_setup.bash /usr/bin/python3 || return $?
                "${apt_cmd[@]}" || return $? ;;
        esac
        for package in "${missing[@]}"; do
            installed "$package" || { echo "Package still missing after apt: $package" >&2; return 1; }
        done
    else
        echo "All selected Debian packages are installed."
    fi
    optional_tensorrt "$mode"
    [[ $mode != dry-run ]] || return 0
    ROVER_VERIFY_INSTALL="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/ros2_ws/install" \
        verify_runtime /opt/ros/humble/local_setup.bash /usr/bin/python3 "$mode" "$ess" "$shm" "${ros_packages[@]}" || return $?
    if [[ $mode == install ]]; then
        echo "Build the updated rover workspace, source its install/setup.bash, then run --verify with the same options."
    fi
}

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then main "$@"; fi
