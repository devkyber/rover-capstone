#!/usr/bin/env bash
# One-time Jetson setup for rover-capstone (JetPack 6.2.1 / Ubuntu 22.04).
# Run on the Jetson as the normal user:  sudo bash ~/rover-capstone/jetson/install_ros.sh
# Safe to re-run. Does not touch ~/Rover, ~/rover-venv or saved Wi-Fi profiles.
set -euo pipefail
USER_NAME="${SUDO_USER:-taeholee}"
HOME_DIR="$(getent passwd "$USER_NAME" | cut -d: -f6)"
REPO="$HOME_DIR/rover-capstone"

echo "== ROS 2 Humble apt source"
apt-get update
apt-get install -y software-properties-common curl gnupg lsb-release
add-apt-repository -y universe
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" > /etc/apt/sources.list.d/ros2.list
apt-get update

echo "== ROS packages"
apt-get install -y \
  ros-humble-ros-base ros-dev-tools python3-colcon-common-extensions python3-rosdep \
  python3-serial python3-numpy \
  ros-humble-rosbridge-server ros-humble-rosbag2-storage-mcap \
  ros-humble-robot-state-publisher ros-humble-tf2-ros \
  ros-humble-realsense2-camera ros-humble-slam-toolbox \
  ros-humble-navigation2 ros-humble-nav2-bringup

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then rosdep init; fi
sudo -u "$USER_NAME" rosdep update || true

echo "== shell setup"
LINE="source /opt/ros/humble/setup.bash"
grep -qxF "$LINE" "$HOME_DIR/.bashrc" || echo "$LINE" >> "$HOME_DIR/.bashrc"
LINE2="[ -f $REPO/ros2_ws/install/setup.bash ] && source $REPO/ros2_ws/install/setup.bash"
grep -qxF "$LINE2" "$HOME_DIR/.bashrc" || echo "$LINE2" >> "$HOME_DIR/.bashrc"

echo "== SPI access for the MPU-9250"
echo 'SUBSYSTEM=="spidev", GROUP="dialout", MODE="0660"' > /etc/udev/rules.d/98-rover-spi.rules
udevadm control --reload-rules && udevadm trigger || true

echo "== /dev/lidar for the LDROBOT D800 (CP2102 adapter; ModemManager must not probe it)"
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="lidar", GROUP="dialout", MODE="0660", ENV{ID_MM_PORT_IGNORE}="1"' > /etc/udev/rules.d/97-rover-lidar.rules
udevadm control --reload-rules && udevadm trigger --subsystem-match=tty || true

echo "== Wired Ethernet: keep link-local up when no DHCP server (direct laptop cable)"
if nmcli -t -f NAME connection show | grep -qx "Wired connection 1"; then
  nmcli connection modify "Wired connection 1" ipv4.dhcp-timeout infinity ipv4.may-fail yes ipv6.method link-local || true
fi

echo "== Runtime service (installed, enabled; started by the deploy step)"
cat > /etc/systemd/system/rover-capstone.service <<UNIT
[Unit]
Description=Rover capstone drive stack (ROS 2)
After=network-online.target
Wants=network-online.target

[Service]
User=$USER_NAME
WorkingDirectory=$REPO
ExecStart=/bin/bash -lc 'source /opt/ros/humble/setup.bash && source $REPO/ros2_ws/install/setup.bash && exec ros2 launch rover_drive drive.launch.py'
Restart=on-failure
RestartSec=3
KillSignal=SIGINT
TimeoutStopSec=10

[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
systemctl enable rover-capstone.service

echo "== Let $USER_NAME restart the runtime without a password (this service only)"
cat > /etc/sudoers.d/rover-capstone <<SUDO
$USER_NAME ALL=(root) NOPASSWD: /usr/bin/systemctl start rover-capstone.service, /usr/bin/systemctl stop rover-capstone.service, /usr/bin/systemctl restart rover-capstone.service, /usr/bin/systemctl status rover-capstone.service
SUDO
chmod 440 /etc/sudoers.d/rover-capstone
visudo -cf /etc/sudoers.d/rover-capstone

echo "== Power mode MAXN_SUPER (mode 2)"
nvpmodel -m 2 </dev/null || echo "nvpmodel asked for a reboot; reboot later to apply"

echo "== done. Old rover-field.service stays disabled; do not run both runtimes."
