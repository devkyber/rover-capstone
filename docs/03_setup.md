# Setup

## Jetson

The Jetson runs JetPack 6.2.1 (L4T R36.4.4), which is Ubuntu 22.04, so the
ROS 2 distribution is **Humble**. This is the existing install on the old
vehicle's SSD; reflashing is not needed.

The vehicle launch uses the installed `fastdds_udp.xml` profile for ROS
traffic. This keeps live scan, depth and navigation messages on the UDP
transport verified on the field Jetson.

### Moving the old SSD to the new Jetson

The capstone uses a new Jetson Orin Nano Super developer kit with the NVMe
SSD from the old vehicle. Everything installed on Linux moves with the SSD:
OS and kernel, the AX210 driver modules, Wi-Fi profiles, udev rules, the
Jetson-IO SPI setting, users, SSH host keys, `~/Rover` and `~/rover-venv`.
Three things belong to the board instead and must be checked.

| Belongs to the board | Why it matters | What to do |
|---|---|---|
| Boot firmware (UEFI in the module's QSPI flash) | The SSD holds JetPack 6.2.1 (L4T R36.4.4). A board whose firmware is from JetPack 5 will not boot it. | Check the UEFI version on the boot screen (needs 36.x). If it is older, update the firmware first (below). |
| Wi-Fi card (M.2 Key E) | The SSD has drivers for the Intel AX210 (PCI `8086:2725`) built for kernel `5.15.148-tegra`. A new kit ships with a different card. | Move the AX210 from the old board, or the `rover-field` link will not come up. |
| Ethernet and Wi-Fi MAC addresses | The Ethernet MAC changes with the board; the Wi-Fi MAC moves with the AX210 card. | Only matters if the router filters or reserves by MAC. The Jetson's `.200` address is set on the Jetson, not by the router. |

State read on 2026-12-08 after the move: the new board booted the SSD
without a firmware update (hostname `rover`, R36.4.4, kernel
`5.15.148-tegra`, model "Orin Nano … Developer Kit Super"). The board still
has its stock Realtek RTL8822CE Wi-Fi card, which works with JetPack's own
`rtl88x2ce` driver; the AX210 was not moved. `rover-field.service` is
disabled. ROS 2 is not installed yet. Power mode was 25 W; `MAXN_SUPER` is
mode 2.

A direct Ethernet cable from a laptop has no DHCP server, so the Jetson's
"Wired connection 1" keeps retrying and the link drops in and out. Use
Wi-Fi, or set that profile to link-local addressing for direct cables.

**First boot, with a monitor and keyboard attached:**

1. Power off, move the SSD and the AX210 card to the new board, power on.
2. If it boots to the desktop, check:

```bash
cat /etc/nv_tegra_release
```

```bash
uname -r
```

```bash
lspci -nnk | grep -A3 -i network
```

```bash
nmcli connection show --active
```

```bash
ls -l /dev/spidev0.0 /dev/u2d2 /dev/pico
```

Expect `R36 (release), REVISION: 4.4`, kernel `5.15.148-tegra`, the AX210 using
`iwlwifi`, and `rover-field` active once the router is on.

3. Set the power mode to the Super profile (`sudo nvpmodel -q` shows the
   current one; the setting is stored on the SSD but check that the new board
   accepts it).

**If it does not boot** (stops in UEFI or cannot find the SSD), the board
firmware is too old for JetPack 6. Update it once, without touching the SSD:
either flash the QSPI only from an Ubuntu 22.04 PC with NVIDIA SDK Manager
(choose Jetson Linux 36.4.4 and deselect the OS image), or boot the board from
a JetPack 6 microSD card, which updates the firmware on its first boot. A
board still on JetPack 5.0 firmware needs a JetPack 5.1.3 microSD boot first.
Remove the SD card afterwards and boot the SSD again.

Keep the old Jetson board unpowered or without the SSD clone: two machines
with the same hostname, SSH host key and static `.200` address on one LAN will
conflict.

### One-step install

`jetson/install_ros.sh` does everything in this section (ROS 2, packages,
shell setup, SPI permission, wired-link fix, the `rover-capstone` service and
MAXN_SUPER). Copy the repository to `~/rover-capstone` and run it once; it
asks for the sudo password:

```bash
ssh -t taeholee@rover.local 'sudo bash ~/rover-capstone/jetson/install_ros.sh'
```

It also lets the user start, stop and restart only `rover-capstone.service`
without a password, so deploys can restart the runtime. The individual
steps follow for reference.

### ROS 2 Humble

```bash
sudo apt update && sudo apt install -y software-properties-common curl
```

```bash
sudo add-apt-repository universe
```

```bash
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
```

```bash
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list
```

```bash
sudo apt update && sudo apt install -y ros-humble-ros-base ros-dev-tools python3-colcon-common-extensions
```

Packages the baseline uses:

```bash
sudo apt install -y ros-humble-dynamixel-sdk ros-humble-realsense2-camera ros-humble-slam-toolbox ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rosbridge-server ros-humble-rosbag2-storage-mcap ros-humble-robot-state-publisher ros-humble-tf2-ros
```

The D800 LiDAR is read by our own `rover_lidar` package (no vendor driver):
it parses the 47-byte packets (header `0x54 0x2C`, CRC-8 poly `0x4D`) at
921600 baud and publishes `/scan` at 10 Hz with 0.2° bins, a static
`chassis_link → laser` transform and `/rover/lidar_status`. Mount pose and
angle offset are placeholders in `rover_lidar/config/lidar.yaml`.

The launch file also starts the D455 (colour 1280×800 at 30 Hz, its full
sensor; depth 640×480 at 30 Hz; its IMU off), `pico_battery`, which only
listens to the Pico and publishes `/rover/battery`, and `video_link`, which
encodes the colour image to H.264 with x264 in software (the Orin Nano has no
encoder) and serves it on `ws://<jetson>:8001/video`, only while a Station
watches. Video has its own process so encoding never delays drive commands
on port 8000; the Station sends telemetry at 50 Hz. Measured 2026-12-09 with
everything running and one viewer: video about 25 fps at 3.5 Mbit/s,
station_link 18% of one core, the estimator a full core (the largest single
load), about 53% of the six cores in total, 1.2 GB RAM, 6.8 W. Visual odometry is either Isaac ROS Visual SLAM or
RTAB-Map; the choice is open in [08](08_plan.md#open-decisions).

Add to `~/.bashrc`:

```bash
source /opt/ros/humble/setup.bash
```

### Workspace

```bash
cd ~/rover-capstone/ros2_ws && rosdep install --from-paths src --ignore-src -y
```

```bash
cd ~/rover-capstone/ros2_ws && colcon build --symlink-install
```

```bash
source ~/rover-capstone/ros2_ws/install/setup.bash
```

```bash
cd ~/rover-capstone/ros2_ws && colcon test && colcon test-result --verbose
```

The old checkout at `~/Rover` and its `rover-field.service` stay installed
as the manual-drive fallback. Do not run the old runtime and the ROS stack at
the same time: both would open the U2D2.

### Deploy and run

From the laptop, copy the repository and build on the Jetson:

```bash
rsync -az --delete --exclude .git --exclude 'ros2_ws/build' --exclude 'ros2_ws/install' --exclude 'ros2_ws/log' --exclude 'logs/' --exclude 'private/' --exclude '*.local.md' --exclude 'sim/replay/data/' ./ taeholee@rover.local:rover-capstone/
```

```bash
ssh taeholee@rover.local 'source /opt/ros/humble/setup.bash && cd ~/rover-capstone/ros2_ws && colcon build --symlink-install && sudo systemctl restart rover-capstone'
```

Logs: `journalctl -u rover-capstone -f`. The old `rover-field.service` stays
disabled; both runtimes would open the U2D2.

### V22 Scout

The vehicle launch starts the optional bridge when installed. Use
`use_scout:=false` to leave it out. The bridge starts a connection as soon
as it finds the paired key, even with no Station attached. Open the
[Station](../README.md#drive-the-rover) and connect to the rover once. S1
should then show ONLINE, battery voltage and the Jetson–Scout round trip.
The browser never needs the board key.

- Use the [Rover LAN](02_hardware.md#network) with client isolation off
  between bands. The board supplier reports that plugging in USB disables
  Wi-Fi, even with a charging cable. Keep the USB tool and other TCP
  clients disconnected during Wi-Fi use.
- The [client defaults](../ros2_ws/src/rover_scout/v22_scout/jumper.py)
  use `v22-scout.local` on TCP 9000 and the Jetson service user's
  `~/.config/v22/v22.key`. Use the existing paired key with mode 0600.
  Never copy it to the repository, a ROS parameter value or the Station.
  KEY MISSING means the Jetson cannot find that file.
- Where mDNS is unreliable, use a router DHCP reservation and set
  `scout_1.host` under `scout_bridge.ros__parameters` in
  [rover.yaml](../ros2_ws/src/rover_drive/config/rover.yaml). The field
  service uses `scout_1.ip_hint` together with `scout_1.wifi_mac` to
  reuse a known LAN address during reconnects. Each session still needs
  a signed response. Only S1 is configured.
- Use a trusted network. The relay permits Scout commands from the local
  Station page served on localhost or loopback. Set `station_link`'s
  `scout_operator_ip` to restrict them to one laptop IP. Origin and IP
  checks do not authenticate a person. The Station WebSocket is unencrypted.
  Monitor mode disables controls in the page.
- The Scout panel addresses S1 directly. Hold a control with pointer or Enter and release to
  revoke the hold. Use STOP SCOUT for the selected device. Rover E-STOP
  revokes all Scout motion. An accepted command indicates protocol
  acceptance only. Check fresh output feedback. Servo feedback reports
  the commanded angle. With no fresh data, output state is unknown.
- The [client](../ros2_ws/src/rover_scout/v22_scout/link.py) limits input
  authority to 140 ms and expires board data at 160 ms. Neither measures
  time to physical stop. Losing focus or the operator link ends a hold.
  During idle polling the client can drain a delayed response without
  displaying it or extending control. The bridge backs off up to one
  second between retries. TCP and DNS timeouts can add delay. New
  sessions begin with STATUS and never replay an earlier command.
- The sensors panel shows the estimate source. For `v22-exec/2` the ESP32
  computes heading relative to the calibrated origin, elevation and
  trajectory. Predictions require a load reference and valid pose.
  During an E-STOP a focused operator can still calibrate a stationary
  Scout with fresh feedback or cancel an onboard calibration. Starting
  a calibration clears the previous origin and jump history. Reconnecting
  does not reset them. For legacy `v22-exec/1`, the Jetson estimator
  starts over on reconnect and heading needs recalibration.
- SCOUT PATH shows the heading and elevation dials below the controls.
  Toggle 3D or TOP for the same 33 estimated points. X is initial forward,
  Y is right and Z is up. Blue marks the start, gold the estimated path
  and green the predicted landing. The coordinates refer to the initial
  calibration frame. They cannot locate the Scout on the rover map.
  Missing predictions show the board reason. Stale frames clear the plot.
- DISCONNECT on the Scout panel suppresses automatic retries for that unit
  until CONNECT or bridge restart. A pairing or protocol error also needs
  explicit reconnection after correction. Closing the Station alone keeps
  the Jetson collecting data. See [recording](07_data_and_logging.md#scout-data).

#### Scout in the existing Station

Use the usual Station dashboard. Connecting to the Jetson also connects
the [Scout panel](../station/web/scout_link.js). A V22-capable drive
release carries Scout on the primary control socket. For the older
long-run release the dashboard opens port 8002 on the same Jetson
automatically. Check the S1 chip for board authentication even if the
rover says CONNECTED. Rover disconnect ends a hold and closes both links.

For a lab session with the gateway restricted to loopback, forward laptop
loopback port 18002 to the same Jetson's loopback port 8002 over SSH.
On the localhost page set the query parameter `scoutTunnelFor` to the
exact rover address. This override only applies to that address. Omit the
parameter on the field network.

The Jetson user services `rover-v22-bridge` and `rover-v22-station`
run independently of the currently installed drive release. The gateway
accepts connections through loopback and the field address. The standalone
bridge requires fresh rover drive status for motion. It publishes Scout topics, but the other release's recorder does
not include them. Before switching to the integrated capstone launch,
stop and disable both standalone services to avoid two socket owners.

### Motor IDs and directions

With the Ø200 chassis lifted and the drive service stopped, the wheel-spin
diagnostic checks the drive motors one at a time and prints any
`rover.yaml` changes.

```bash
ros2 run rover_drive dxl_direction_test --drive-only
```

Answers: `y` right corner and direction, `r` reversed, `w` another corner
moved, `n` nothing moved. `--only FL` tests one corner. The raw steering
sweep and raw centre command are disabled in the Ø200 profile.

### Steering zero

The drive node keeps each wheel's straight-ahead position in
`rover_drive/config/rover.yaml` (`steer_zero`, `steer_sign`).

The 2026-12-08 build used 2048 as the bare horn's centre mark. The installed
Ø200 profile uses measured straight-ahead zeros from the assembled wheels.

**On an assembled chassis**, set them from the wheels instead:

1. `sudo systemctl stop rover-capstone`
2. `ros2 run rover_drive dxl_check --release-steering` (steering goes limp)
3. Turn each wheel straight ahead by hand.
4. `ros2 run rover_drive dxl_check` and copy the printed `steer_zero` values.
5. Install the updated zeros and start the runtime. With the rover lifted,
   use a small, pure rotation to check the four outward directions in
   [04](04_kinematics_and_flip.md#ø200-steering-limits).

`dxl_check` also lists every ID's model number, mode and hardware error, so
it is the first thing to run when the Station says a servo is missing.

To check assembled Ø200 travel, support the chassis with the wheels free,
stop `rover-capstone.service`, then use
`ros2 run rover_drive dxl_check --release-all` followed by
`ros2 run rover_drive dxl_check --watch-steering --record steering.jsonl`. The watcher requires all
eight servos to report torque off. Start near the calibrated straight
position and move each wheel outward by hand as far as clearance allows.
It displays the angle and software interval and writes each encoder sample.
Press Enter in the terminal to finish and write the observed ranges.
Compare the encoder angles with the clearance at the tyre,
chassis, neighbouring wheels and cables. The watcher issues no position
or velocity writes.

### Device names and permissions

The user needs the `dialout` and `video` groups (already set for the old
vehicle). Stable names come from udev rules: `/dev/u2d2` and `/dev/pico` exist
already; `install_ros.sh` adds `/dev/lidar` for the LiDAR's CP2102 adapter
(`10c4:ea60`). Until that rule is installed the LiDAR is `/dev/ttyUSBn`;
run `lidar_node` with `-p port:=/dev/ttyUSB1` to test it.

The D455 must be on a USB 3 port and cable. The old bench check saw it
enumerate as USB 2.1, which limits it to about 5 fps at 1280×720; check with
`rs-enumerate-devices` before field use.

### SPI for the MPU-9250

SPI0 on the 40-pin header was enabled for the BMI088 and stays enabled:

```bash
ls -l /dev/spidev0.0
```

If the OS is reinstalled, enable it again:

```bash
sudo python3 /opt/nvidia/jetson-io/config-by-function.py -o dt spi1
```

then reboot. The Jetson-IO name is `spi1` although Linux calls the device
`spidev0`. Give the user access to `/dev/spidev0.*` with a udev rule
(`SUBSYSTEM=="spidev", GROUP="dialout", MODE="0660"`).


On the replacement board (2026-12-08) the Jetson-IO overlay listed under
`OVERLAYS` in `/boot/extlinux/extlinux.conf` was **not applied** at boot:
`/proc/device-tree` had no `exp-header-pinmux` node and the MPU-9250 read
`WHO_AM_I 0x00` on every SPI device. `jetson/enable_spi_header.sh` merges
the overlay into the device tree file (`/boot/dtb/rover-hdr40-spi.dtb`) and
points the default `JetsonIO` boot entry at it, keeping a backup of the boot
file:

```bash
ssh -t -i ~/.ssh/id_ed25519_jetson taeholee@rover.local 'sudo bash ~/rover-capstone/jetson/enable_spi_header.sh && sudo reboot'
```

The replacement board's UEFI firmware is 36.5.0 (2026-01-16), newer than the
L4T 36.4.4 on the SSD; it did not apply `OVERLAYS` but does load the `FDT`
file. After the reboot (checked 2026-12-08),
`/proc/device-tree/bus@0/pinmux@2430000/exp-header-pinmux` lists
`hdr40-pin19 … pin26` with function `spi1`, which is `/dev/spidev0.0`.
### Clock

Logs from the old vehicle show folders named `19700101…`, which means the
Jetson clock was unset at boot. Enable NTP on the router LAN
(`sudo timedatectl set-ntp true`), and have the Station send its time when it
connects so runs without internet still get correct timestamps. Every
recording's manifest stores the clock source.

## Laptop

On Windows, double-click [OpenStation.cmd](../station/OpenStation.cmd). In
the **ROVER** field, enter the Jetson address and select **CONNECT**. For
the running local simulator, enter `localhost`.

Normal driving needs Python 3 and Chrome or Edge: `python3 station/station.py
--rover rover.local` serves the Station page on `localhost:8765` (the H.264
decoder only runs on https or localhost) and the page connects to the
Jetson's `station_link` node on port 8000. For development, a laptop with Ubuntu 22.04 + Humble (or
a VM) can run RViz and replay bags. The hardware-free tests run on any
computer with Python 3.9+ and NumPy:

```bash
cd ros2_ws/src/rover_core && PYTHONPATH=. python3 -m unittest discover -s test -p 'test_*.py'
```

## Access

SSH aliases (`rover` over Wi-Fi, `rover-usb` over USB) and the Jetson key
are set up on the operator's laptop as described in devkyber/rover-contest
`docs/11_jetson_bringup.md`. Passwords are never written in this repository.

### USB-C link

When the Jetson has booted Linux, its USB-C port appears on the laptop as a
USB network adapter (Jetson at `192.168.55.1`, laptop gets `192.168.55.100`)
plus a serial console. If the laptop sees no new network adapter or serial
port, Linux has not started: the board is off, still in UEFI (see the boot
firmware check above), in recovery mode, or the cable is charge-only. A board
in recovery mode shows up as an NVIDIA USB device (vendor `0955`) instead.
