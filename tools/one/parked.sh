#!/bin/bash
# Operator only. Never start a second driver alongside the vehicle service.
set -eo pipefail
prefix=/opt/rover-one
kit=$prefix/kit
root=$prefix/rover-releases
unit=rover-capstone.service
drop=/etc/systemd/system/$unit.d/90-rover-one.conf
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
verified_slot() {
    local id
    id=$(/usr/bin/python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))[sys.argv[2]])' "$prefix/slots.json" "$1") || return 1
    /usr/bin/python3 "$kit/deploy_frozen.py" verify --root "$root" --release "$id" >/dev/null || return 1
    printf '%s\n' "$id"
}
if [[ $1 == start-current ]]; then
    # Invoked by systemd as the existing service user.
    [[ $2 == "$root/current/run_frozen.sh" ]]
    if [[ -f /run/rover-one-manual ]]; then
        # A damaged pilot install must not strand the independent drive.
        id=$(verified_slot previous)
        release="$root/releases/$id"
        unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH
        source /opt/ros/humble/setup.bash
        source "$release/src/ros2_ws/install/setup.bash"
        exec ros2 launch rover_drive layer0.launch.py
    fi
    # The service user cannot repair root-owned activation state. Leave
    # interrupted switches to the parked activation path before startup.
    [[ -L $root/current && ! -e $root/.deploy-transaction.json ]]
    release=$(readlink -e "$root/current")
    [[ $(dirname "$release") == "$root/releases" ]]
    /usr/bin/python3 "$kit/deploy_frozen.py" verify --root "$root" --release "$(basename "$release")" >/dev/null
    exec /bin/bash "$release/run_frozen.sh"
fi
if [[ $EUID != 0 || $2 != PARKED-AUTHORIZED ]]; then
    echo 'Requires the present operator, parked, drive power isolated, and explicit authorization.' >&2
    exit 2
fi
case "$1" in
    install)
        [[ $(uname -m) == aarch64 && ! -e $prefix && ! -e $drop && -f $3 && $4 =~ ^[a-f0-9]{64}$ ]]
        [[ $(sha256sum -- "$3" | cut -d' ' -f1) == "$4" ]]
        tar --no-same-owner -xzf "$3" -C /opt
        /usr/bin/python3 "$kit/release.py" verify
        systemctl stop "$unit"
        install -d "$(dirname "$drop")"
        printf '%s\n' '[Service]' "WorkingDirectory=$prefix" 'ExecStart=' \
          "ExecStart=/bin/bash $kit/parked.sh start-current $root/current/run_frozen.sh" \
          'KillSignal=SIGINT' 'TimeoutStopSec=45' > "$drop"
        systemctl daemon-reload
        echo 'Installed and stopped. Separate authorization required for start.'
        ;;
    manual|previous|one)
        [[ -f $drop ]]
        slot=candidate
        [[ $1 == one ]] || slot=previous
        id=$(verified_slot "$slot")
        systemctl stop "$unit"
        if [[ $1 == manual ]]; then
            touch /run/rover-one-manual
        else
            if [[ $1 == previous && $(basename "$(readlink -e "$root/previous")") == "$id" ]]; then
                /usr/bin/python3 "$kit/deploy_frozen.py" rollback --root "$root"
            else
                /usr/bin/python3 "$kit/deploy_frozen.py" activate --root "$root" --release "$id"
            fi
            rm -f /run/rover-one-manual
        fi
        systemctl start "$unit"
        ;;
    restore-service)
        [[ -f $drop && ! -e $drop.off ]]
        systemctl stop "$unit"
        mv "$drop" "$drop.off"
        systemctl daemon-reload
        echo 'Original service configuration restored, still stopped. Verify its cap before any use.'
        ;;
    *) exit 2 ;;
esac
