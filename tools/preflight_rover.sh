#!/usr/bin/env bash
# Run after vehicle bring-up on the Jetson, parked with motor power isolated.
set -o pipefail
export LC_ALL=C PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd) || exit 1
scratch=$(mktemp -d "${TMPDIR:-/tmp}/rover-preflight.XXXXXXXX") || exit 1
tegra_pid=
cleanup() {
    if [[ -n $tegra_pid ]]; then
        kill "$tegra_pid" 2>/dev/null || true
        wait "$tegra_pid" 2>/dev/null || true
    fi
    rm -f -- "$scratch/cpu.csv" "$scratch/tegrastats.txt"
    # The private scratch directory can also contain ROS CLI logs.
    rm -rf -- "$scratch/ros"
    rmdir -- "$scratch"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
export ROS_LOG_DIR="$scratch/ros"

labels=() results=() failed=0
check() {
    local label=$1
    shift
    printf '\n[%s]\n' "$label"
    labels+=("$label")
    if "$@"; then results+=(GO)
    else results+=(NO-GO); failed=1
    fi
}
summary() {
    local i
    printf '\n%-36s %s\n' 'CHECK' 'RESULT'
    for i in "${!labels[@]}"; do printf '%-36s %s\n' "${labels[i]}" "${results[i]}"; done
    if (( failed )); then echo 'Overall: NO-GO'; else echo 'Overall: GO (parked checks)'; fi
}

platform() {
    uname -m
    grep -E '^PRETTY_NAME=' /etc/os-release
    cat /etc/nv_tegra_release && [[ $(uname -m) == aarch64 ]] &&
        grep -qx 'VERSION_ID="22.04"' /etc/os-release && grep -q '^# R36 ' /etc/nv_tegra_release
}
ros_environment() {
    if [[ ${ROS_DISTRO:-} != humble ]] || ! command -v ros2 >/dev/null; then
        echo "Source /opt/ros/humble/setup.bash and $repo/ros2_ws/install/setup.bash."
        return 1
    fi
    printf 'Humble, ROS_DOMAIN_ID=%s, RMW_IMPLEMENTATION=%s\n' "${ROS_DOMAIN_ID:-0}" "${RMW_IMPLEMENTATION:-default}"
    local prefix
    prefix=$(timeout 10s ros2 pkg prefix rover_drive) || return 1
    [[ $prefix == "$repo/ros2_ws/install" || $prefix == "$repo/ros2_ws/install/rover_drive" ]]
}
power_mode() {
    local value cores
    value=$(timeout 5s nvpmodel -q) || return 1
    cores=$(getconf _NPROCESSORS_ONLN) || return 1
    printf '%s\n%s online cores\n' "$value" "$cores"
    grep -Eq '^NV Power Mode: MAXN(_SUPER)?[[:space:]]*$' <<< "$value" && [[ $cores == 6 ]]
}
disk_space() {
    local available
    available=$(df -PB1 -- "$1" | awk 'NR == 2 {print $4}') || return 1
    [[ $available =~ ^[0-9]+$ ]] || return 1
    printf '%s: %.1f GiB available (minimum 10 GiB)\n' "$1" "$(awk -v n="$available" 'BEGIN {print n / 1073741824}')"
    (( available >= 10 * 1024**3 ))
}
topic_rate() {
    local topic=$1 low=$2 high=$3 output rc=0
    output=$(timeout -s INT -k 2s 10s ros2 topic hz "$topic" --window 1000 --wall-time 2>&1) || rc=$?
    if (( rc != 124 && rc != 0 )); then printf '%s\n' "$output"; return 1; fi
    awk -v low="$low" -v high="$high" '
        /average rate:/ { ++samples; last=$3 }
        END {
            printf "%s Hz, expected %s–%s Hz (%d reports)\n", samples ? last : "no rate", low, high, samples
            exit !(samples >= 3 && last >= low && last <= high)
        }' <<< "$output"
}
active() {
    local value
    value=$(timeout 12s ros2 lifecycle get "$1" --no-daemon) || return 1
    printf '%s %s\n' "$1" "$value"
    [[ $value == 'active [3]' ]]
}
parameter_matches() {
    local value
    value=$(timeout 12s ros2 param get "$1" "$2" --no-daemon --hide-type) || return 1
    printf '%s %s = %s\n' "$1" "$2" "$value"
    [[ $value == "$3" ]]
}
controller() {
    active /controller_server &&
        parameter_matches /controller_server FollowPath.plugin nav2_mppi_controller::MPPIController &&
        parameter_matches /controller_server FollowPath.motion_model Omni
}
recorder_disk() {
    local root
    root=$(timeout 12s ros2 param get /run_recorder log_root --no-daemon --hide-type) || return 1
    disk_space "${root/#\~/$HOME}"
}
sample_load() {
    echo 'Sampling parked load for 120 s. Composed nodes share a process.'
    timeout 125s tegrastats --interval 1000 > "$scratch/tegrastats.txt" 2>&1 &
    tegra_pid=$!
    local rc=0
    timeout -k 5s 135s /usr/bin/python3 "$repo/tools/measure_rover_cpu.py" --seconds 120 --out "$scratch/cpu.csv" || rc=$?
    kill "$tegra_pid" 2>/dev/null || true
    wait "$tegra_pid" 2>/dev/null || true
    tegra_pid=
    return "$rc"
}
cpu_budget() {
    awk -F, '$1 == "TOTAL" { found=1; cores=$6; printf "%.2f / 6 cores (%.1f%%), parked ceiling 3.5 cores\n", cores, cores/6*100 }
        END { exit !(found && cores <= 3.5) }' "$scratch/cpu.csv"
}
temperature() {
    /usr/bin/python3 -B - "$repo/jetson" "$scratch/tegrastats.txt" <<'PY'
import sys
from pathlib import Path

sys.path.insert(0, sys.argv[1])
from jetson_profile import tegra_fields

samples = [tegra_fields(line)["max_temperature_c"] for line in Path(sys.argv[2]).read_text().splitlines()]
temperatures = [sample for sample in samples if sample is not None]
if not temperatures:
    sys.exit("tegrastats did not report temperatures.")
peak = max(temperatures)
print(f"tegrastats peak {peak:.1f} °C across {len(temperatures)} samples (ceiling <85 °C).")
sys.exit(0 if len(temperatures) >= 100 and peak < 85 else 1)
PY
}

check 'JetPack / Ubuntu / arm64' platform
check 'Humble and rover overlay' ros_environment
check 'MAXN power and six cores' power_mode
check 'Workspace SSD space' disk_space "$repo"
check 'Backup SSD space' disk_space "$HOME"
check 'Service active' systemctl is-active rover-capstone.service
if [[ ${results[1]} == GO ]]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$repo/ros2_ws/install/rover_drive/share/rover_drive/config/fastdds_udp.xml"
    if [[ ! -r $FASTRTPS_DEFAULT_PROFILES_FILE ]]; then
        FASTRTPS_DEFAULT_PROFILES_FILE="$repo/ros2_ws/install/share/rover_drive/config/fastdds_udp.xml"
    fi
    check 'APT, build, plugins, CPU model' timeout -k 5s 60s bash "$repo/jetson/install_deps.sh" --verify
    check 'Recorder SSD space' recorder_disk
    check 'LiDAR /scan' topic_rate /scan 8 12
    check 'D455 native depth' topic_rate /camera/camera/depth/image_rect_raw 12 18
    check 'MPU IMU' topic_rate /imu/mpu/data_raw 160 240
    check 'D455 unified IMU' topic_rate /camera/camera/imu 160 440
    check 'Omni MPPI loaded and active' controller
    check 'Collision monitor active' active /collision_monitor
    check 'E4 drive cap' parameter_matches /drive max_drive_raw 70
    check '120-second CPU capture' sample_load
    check 'Parked CPU budget' cpu_budget
    check 'Board temperature' temperature
    check 'TF, recorder and perception' timeout -k 2s 15s /usr/bin/python3 "$repo/tools/preflight_rover_graph.py"
else
    echo 'Live checks require a sourced Humble vehicle overlay.'
fi
summary
exit "$failed"
