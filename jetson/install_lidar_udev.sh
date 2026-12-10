#!/usr/bin/env bash
# /dev/lidar for the LDROBOT D800's CP2102 adapter. Run on the Jetson:
#   ssh -t -i ~/.ssh/id_ed25519_jetson taeholee@rover.local 'sudo bash ~/rover-capstone/jetson/install_lidar_udev.sh'
# install_ros.sh writes the same rule.
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="lidar", GROUP="dialout", MODE="0660", ENV{ID_MM_PORT_IGNORE}="1"' > /etc/udev/rules.d/97-rover-lidar.rules
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty
sleep 1
ls -l /dev/lidar
