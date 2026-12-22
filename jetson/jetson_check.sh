#!/usr/bin/env bash
# Query-only inventory. Leave unavailable commands/permissions visible in the report.
set -u
query() {
    printf '\n[%s]\n' "$*"
    if ! command -v "$1" >/dev/null; then
        printf 'unavailable: %s\n' "$1"
    elif ! "$@" 2>&1; then
        printf 'query unavailable (check installed package and read permissions)\n'
    fi
}
read_file() {
    if [[ -r "$1" ]]; then tr -d '\000' < "$1"; printf '\n'; else printf 'unavailable: %s\n' "$1"; fi
}
printf '[UTC] '; date -u '+%Y-%m-%dT%H:%M:%SZ'
printf '[board] '; read_file /proc/device-tree/model
printf '[L4T] '; read_file /etc/nv_tegra_release
query dpkg-query -W '-f=${Package} ${db:Status-Abbrev} ${Version}\n' nvidia-jetpack nvidia-l4t-core python3-scipy ros-humble-rmw-cyclonedds-cpp ros-humble-cyclonedds
query /usr/bin/python3 -c 'import scipy; print("system Python SciPy", scipy.__version__, scipy.__file__)'
printf '\n[nvpmodel -q --verbose]\n'
active=""
if command -v nvpmodel >/dev/null; then
    if active=$(nvpmodel -q --verbose 2>&1); then printf '%s\n' "$active"
    else printf 'query unavailable: %s\n' "$active"; active=""; fi
else
    printf 'unavailable: nvpmodel\n'
fi
printf '\n[power modes in the active BSP configuration]\n'
if [[ -r /etc/nvpmodel.conf ]]; then
    awk -v active="$active" -f "$(dirname "$0")/power_modes.awk" /etc/nvpmodel.conf
else
    printf 'unavailable: /etc/nvpmodel.conf\n'
    awk -v active="$active" -f "$(dirname "$0")/power_modes.awk" </dev/null
fi
query jetson_clocks --show
printf '\n[online CPUs] '; read_file /sys/devices/system/cpu/online
query free -h
query df -h /dev/shm
for tool in tegrastats iox-roudi; do
    printf '[%s] ' "$tool"
    command -v "$tool" || printf 'unavailable\n'
done
printf '\n[observer environment]\nROS_DISTRO=%s ROS_DOMAIN_ID=%s RMW_IMPLEMENTATION=%s\n' \
    "${ROS_DISTRO:-unset}" "${ROS_DOMAIN_ID:-0}" "${RMW_IMPLEMENTATION:-distribution default}"
query systemctl show rover-capstone.service -p ActiveState -p MainPID -p LimitNICE
