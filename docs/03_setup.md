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

[10-restart.conf.example](../jetson/systemd/rover-capstone.service.d/10-restart.conf.example)
restarts the stack 3 s after its launch process dies; nodes inside it already
respawn. It changes no ordering. The rover has to boot without Wi-Fi, so also
check that `systemctl cat rover-capstone.service` shows no
`network-online.target` dependency.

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

The [one-step installer](../jetson/install_ros.sh) includes the base tools and
uses [install_deps.sh](../jetson/install_deps.sh) for the build and runtime
inventory. DynamixelSDK is vendored in the drive package.

The D800 LiDAR is read by our own `rover_lidar` package (no vendor driver):
it parses the 47-byte packets (header `0x54 0x2C`, CRC-8 poly `0x4D`) at
921600 baud and publishes `/scan` at 10 Hz with 0.2° bins, a static
`chassis_link → laser` transform and `/rover/lidar_status`. Mount pose and
angle offset are placeholders in `rover_lidar/config/lidar.yaml`.

The launch file also starts the D455, `pico_battery`, which only
listens to the Pico and publishes `/rover/battery`, and `video_link`, which
encodes the colour image to H.264 with x264 in software (the Orin Nano has no
encoder) and serves it on `ws://<jetson>:8001/video`, only while a Station
watches. Video has its own process so encoding never delays drive commands
on port 8000; the Station sends telemetry at 50 Hz. Measured 2026-12-09 with
everything running and one viewer: video about 25 fps at 3.5 Mbit/s,
station_link 18% of one core, the estimator a full core (the largest single
load), about 53% of the six cores in total, 1.2 GB RAM, 6.8 W. Those figures predate
the synchronized depth filters. Visual odometry is either Isaac ROS Visual SLAM or
RTAB-Map; the choice is open in [08](08_plan.md#open-decisions).

Add to `~/.bashrc`:

```bash
source /opt/ros/humble/setup.bash
```

### D455 depth and mount

The [drive launch](../ros2_ws/src/rover_drive/launch/drive.launch.py) keeps the D455
IR projector on and requests synchronized depth and RGB. Both follow the Station
camera rate in [rover.yaml](../ros2_ws/src/rover_drive/config/rover.yaml), currently
15 Hz. The independent LiDAR and IMU keep their own rates.

The vehicle profile uses 640×480 native stereo and the D4 High Density preset.
The viewer applies edge-preserving spatial smoothing, temporal smoothing and
hole filling. Temporal smoothing can leave a trail at moving edges, and
hole filling can interpolate across a drop. The native obstacle-processing
stride lives in [depth.yaml](../ros2_ws/src/rover_autonomy/config/depth.yaml).

In a synchronized RGB/depth frameset the ROS wrapper publishes original stereo on
`/camera/camera/depth/image_rect_raw` and filtered metric depth on
`/camera/camera/aligned_depth_to_color/image_raw`. Display the latter with the
colour image in RViz or another RGB-D viewer. Vehicle free-space evidence requires
a native image with a matching aligned CameraInfo capture stamp. This distinction
also handles partial framesets during stream startup. Use the production
vehicle profile for a physical D455. The standalone autonomy entry point
expects externally supplied, unfilled depth like the simulation adapter.
The wrapper's frame callback
and option enumeration document the streams and the preset IDs.
[Humble wrapper source](https://github.com/realsenseai/realsense-ros/blob/4.59.2/realsense2_camera/src/base_realsense_node.cpp#L530-L601)
and [D400 preset enumeration](https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_option.h).

The installed level mount is represented by `mount_rpy_deg` in
[depth.yaml](../ros2_ws/src/rover_autonomy/config/depth.yaml). A stationary remount
trial can compare level with **8° down**, retaining the 180° roll. Enter the
physically measured pitch in the second element. A roll flip then points the lens
8° up. Check both orientations before choosing a permanent mount.

With the lens 0.105 m above the floor, a floor patch at horizontal distance `x`
from the lens is seen at `atan(0.105 / x)` below horizontal. At 0.30 m
and 2.00 m this gives 19.3° and 3.0° for **either mount pitch**. With a nominal
58° vertical field, the top of a 0.25 m target at 0.40 m is 19.9° above
horizontal, giving an upper bound of 29° − 19.9° = 9.1° down. The 8° trial
leaves 1.1° of margin. Its extreme rays reach 37° below and 21° above horizontal,
so the upper ray reaches 0.259 m above the floor at 0.40 m. Use the actual
profile intrinsics for the jig. A pixel at row `v` has image-down angle
`atan((v − cy) / fy)`; with a 180° mount roll, increasing `v` points toward
the top of the chassis.

For down-pitch `p`, floor optical depth is `Z = x cos(p) + 0.105 sin(p)`.
At 0.30 m even the maximum possible optical depth is 0.318 m. The D455's
specified Min-Z is 0.320 m at 640×480 and 0.350 m at 848×480. At 8° down the
corresponding closest horizontal distances are about 0.308 and 0.339 m. A
software Min-Z of 0.40 m would move the limit to 0.389 m. Lens-to-bumper offset
must also be considered for stopping. The 2 m target is in view, but reflectivity,
texture and grazing incidence still determine whether stereo gets a return.
[RealSense D400 datasheet, table 4-12](https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf#page=84)

For a parked comparison, label a flat shiny strip, a matte reference and board
edges at known ranges. Keep illumination and placement fixed while alternating
presets and profiles. Save the active parameters and a short synchronized clip
from an already running camera (use a fresh output directory for each trial).

```bash
ros2 param dump /camera/camera > d455-settings.yaml
timeout -s INT 30s ros2 bag record -s mcap -o bench_rgbd \
  /camera/camera/depth/image_rect_raw /camera/camera/depth/camera_info \
  /camera/camera/aligned_depth_to_color/image_raw /camera/camera/aligned_depth_to_color/camera_info \
  /camera/camera/color/image_raw /camera/camera/color/camera_info \
  /tf_static /tf /rover/depth_status /rover/lidar_status \
  /depth/obstacles /depth/low_marks /depth/floor /depth/clear /depth/floor_support
```

Compare native valid fraction, obstacle height error, false free space and RGB
edge registration against the labelled scene. For the CPU decision, sample
`tegrastats --interval 1000` and `/rover/lidar_status` with the normal Station and
navigation workload, both with and without recording. Include p95 image age and
scan rate alongside fill rate.

#### CUDA acceleration for native D455 depth

JetPack 6.2.1 supplies CUDA 12.6. The C++ depth producer builds Orin kernels
when CMake finds the toolkit. At runtime it probes the GPU and uses the
Eigen/OpenMP backend if the probe or a CUDA stage fails. Check the backend on
`/rover/depth_status` and in the startup and fallback logs. CUDA parity and
full-stack timing still need target verification.
[JetPack 6.2.1](https://developer.nvidia.com/embedded/jetpack-sdk-621)
[Native producer and parity procedure](06_autonomy.md#native-depth-producer)

To compare the Python reference with CuPy on Jetson, use the same Python 3.10
as Humble and keep NumPy on the 1.x ABI for the Humble Python extensions.
[CuPy 13.6 installation](https://docs.cupy.dev/en/v13.6.0/install.html)

```bash
python3 -m venv --system-site-packages ~/venvs/rover-cupy
~/venvs/rover-cupy/bin/python -m pip install 'numpy>=1.22,<2' 'cupy-cuda12x==13.6.0'
~/venvs/rover-cupy/bin/python -c 'import cupy as cp; print(cp.__version__, cp.cuda.runtime.getDeviceCount(), (cp.ones(2) + 1).get())'
```

For the `depth_obstacles_reference` executable, source Humble and the rover workspace and prepend
`$HOME/venvs/rover-cupy/lib/python3.10/site-packages` to `PYTHONPATH` in
the launch environment. An installed ROS executable with a system-Python
shebang needs that path even if the venv is active. The reference falls back
to NumPy if its CuPy probe or a CUDA processing stage fails.

#### NVIDIA nvblox on JetPack 6

Use the native Humble packages from Isaac ROS **release-3.2** on Jetson Orin
with JetPack 6.1 or 6.2. Confirm the CUDA driver is installed by JetPack and
add NVIDIA's release-3 APT source for Ubuntu 22.04. From that source, select
a 3.2.x metapackage and check the runtime package versions after install.
[NVIDIA platform matrix](https://nvidia-isaac-ros.github.io/v/release-3.2/repositories_and_packages/isaac_ros_nvblox/index.html),
[NVIDIA APT setup](https://nvidia-isaac-ros.github.io/v/release-3.2/getting_started/isaac_apt_repository.html)

```bash
sudo apt update
nvblox_version=$(apt-cache madison ros-humble-isaac-ros-nvblox | awk '$3 ~ /^3\.2\./ {print $3; exit}')
test -n "$nvblox_version" && sudo apt install "ros-humble-isaac-ros-nvblox=$nvblox_version"
dpkg-query -W ros-humble-nvblox-ros ros-humble-nvblox-msgs ros-humble-nvblox-nav2

source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-up-to rover_autonomy
source install/setup.bash
ros2 pkg executables nvblox_ros
ros2 pkg prefix nvblox_nav2
cd ..
```

The autonomy launch checks for the executable and a visible CUDA device.
On a CPU-only host the normal retained depth pipeline supplies the costmaps
and retains its usual topics. With CUDA, the mapper starts automatically.
The release-3.2 costmap plugin consumes `/nvblox_node/static_map_slice` in an
independent grid at `/nvblox_shadow/costmap`. The physical camera keeps its
existing driver, native depth stream and optical-frame TF.
[Map and resource limits](06_autonomy.md#gpu-depth-map)

For an offline comparison on a CUDA-equipped Humble machine, copy the
`20261210-151147_boot` archive including its main bag, native clips and
configuration, then run from the sourced repository root. Use the system
Python ABI to match Humble's `rclpy`.

```bash
python3 -m venv --system-site-packages /tmp/rover-nvblox-replay
/tmp/rover-nvblox-replay/bin/pip install mcap-ros2-support lz4 zstandard
/tmp/rover-nvblox-replay/bin/python tools/compare_nvblox.py \
  /path/to/vehicle_runs/20261210-151147_boot --output /tmp/nvblox-151147.json
```

The tool starts the same mapper in a loopback ROS domain and starts each
clip with empty maps. It pairs rectified depth with the clip's validated
static intrinsics at the image stamp. The clips record CameraInfo sparsely.
The boot bag supplies interpolated odometry and the recorded
chassis-to-optical transform chain. On a machine without Humble/CUDA the
same tool can run through `uv run --offline` with the same arguments. Its
JSON includes CPU results and the reason GPU measurements are unavailable.

The report counts occupied 5 cm cell observations on RGB-labelled chair
legs at capture and 0.5–3 s later, and records which witnesses left the
usable camera field. Delayed witnesses can be seen again during the window.
Native floor conflicts and coincidence with CPU-retained lips are stereo
agreement checks. Ground-truth scoring takes an independent set of labelled
rectangles via `--survey-labels`. Each JSON list entry has `clip`,
`kind` (`low_object`, `drop_lip` or `empty_floor`), `start_ns`, `end_ns`
(depth exposure stamps), and `bounds_odom_m` ([xmin, ymin, xmax, ymax]).
Use empty floor labels to count false marks and drop labels to count occupied
lip cells. Compare `paired_cpu_marks` and `gpu_marks` over the same
`paired_cell_samples`, with `gpu_unknown` reported independently.
The tool uses paced playback and a back-projection acknowledgement to audit
integration. Measure production latency and memory separately.
[Comparison tool](../tools/compare_nvblox.py),
[recorded evidence and rollout decision](08_plan.md#c2-gpu-depth-memory)

#### Optional Light ESS stereo on Orin Nano

The standalone ESS experiment uses NVIDIA's **Isaac ROS 3.2 Update 1 or later in the 3.2 series**
for Ubuntu 22.04, Humble and JetPack 6.2 on the Orin Nano Super. Match the Isaac environment to the
installed L4T, CUDA and TensorRT versions. On the machine that will run inference,
prepare the release's developer workspace and clone `isaac_ros_common` on branch
`release-3.2` under `${ISAAC_ROS_WS}/src`. Mount this rover workspace in the
container and source its built Humble overlay there. [3.2 release notes](https://nvidia-isaac-ros.github.io/v/release-3.2/releases/index.html)
and [NVIDIA ESS installation and model guide](https://nvidia-isaac-ros.github.io/v/release-3.2/repositories_and_packages/isaac_ros_dnn_stereo_depth/isaac_ros_ess/index.html).

```bash
cd "${ISAAC_ROS_WS}/src/isaac_ros_common"
./scripts/run_dev.sh
# Inside the matching Isaac ROS container
sudo apt-get update
sudo apt-get install ros-humble-isaac-ros-ess ros-humble-isaac-ros-ess-models-install python3-opencv
# After reviewing and accepting NVIDIA's model terms, build the engine for this GPU
ros2 run isaac_ros_ess_models_install install_ess_models.sh --eula
export ESS_ENGINE="${ISAAC_ROS_WS}/isaac_ros_assets/models/dnn_stereo_disparity/dnn_stereo_disparity_v4.1.0_onnx/light_ess.engine"
test -s "$ESS_ENGINE"
test -s "$(dirname "$ESS_ENGINE")/plugins/aarch64/ess_plugins.so"
```

For an authorized parked capture, use the standalone RealSense wrapper to
record both factory-rectified Y8 images at the native Z16 resolution and
rate, with their CameraInfo and extrinsics. Keep the emitter on and check
USB 3 profile negotiation. Feed the capture to the standalone ESS launch
below. IR bandwidth, GPU load and detection accuracy await measurement.
[RealSense stream options](https://github.com/realsenseai/realsense-ros/blob/4.59.2/realsense2_camera/launch/rs_launch.py)
and [stereo CameraInfo projection](https://github.com/realsenseai/realsense-ros/blob/4.59.2/realsense2_camera/src/base_realsense_node.cpp#L804-L814).

The adapter samples up to one synchronized pair every 120 ms, crops both IR
images centrally to 5:3 and resamples to 480×288 for Light ESS. It replicates Y8
into the three RGB channels and transforms both projection matrices by the same
crop/resize. The side bands (848-wide profile) or top/bottom bands (640-wide)
are outside ESS coverage. The confidence cutoff is `ess_confidence:=0.4`.
The adapter checks the calibrated left focal length and right projection
baseline against each output before converting disparity to optical metres.
Invalid estimates remain NaN. A delayed or unmatched result cannot supply a
costmap observation. The supplemental obstacle layer uses the native pipeline's
elevation geometry and requires the configured number of consecutive exposures
to agree in odometry. Its snapshot expires after one second. The D4 supplies
drop, floor-support and clearing evidence.
[Rover stereo adapter](../ros2_ws/src/rover_autonomy/rover_autonomy/ess_node.py)
and [ESS input and confidence contract](https://nvidia-isaac-ros.github.io/v/release-3.2/repositories_and_packages/isaac_ros_dnn_stereo_depth/isaac_ros_ess/index.html#ros-2-interfaces).

On the Windows development PC, single-threaded pair preparation including
both ROS image and CameraInfo messages took 2.17/3.45 ms (median/p95) at
640×480 and 2.68/4.83 ms at 848×480 over 100 warm iterations. These times
cover CPU crop, resize, mono replication and packing. Measure DDS transfers,
inference, geometry, end-to-end sensor age and LiDAR rate on the Orin.

For a later comparison, capture these additional topics in the same native run.
Input image streams must retain original headers. Also record the native depth
image, its `/camera/camera/depth/camera_info`, `/depth/floor_support`, `/cmd_vel/autonomy_selected`,
`/local_costmap/published_footprint`, `/tf` and `/tf_static`.

```text
/camera/camera/infra1/image_rect_raw   /camera/camera/infra1/camera_info
/camera/camera/infra2/image_rect_raw   /camera/camera/infra2/camera_info
/depth/ess/image_rect                 /depth/ess/camera_info
/depth/ess/obstacles
```

To run ESS later on an existing IR bag, use separate terminals in the same
inference environment. In each set `ROS_DOMAIN_ID=44` and
`ROS_LOCALHOST_ONLY=1` in the environment. Start the adapter and output recorder
before playback. Only the first four camera topics above and TF are needed for inference.

```bash
ros2 launch rover_autonomy ess.launch.py ess_engine_file:="$ESS_ENGINE" use_sim_time:=true
ros2 bag record -s mcap -o ess_results /depth/ess/image_rect /depth/ess/camera_info /depth/ess/obstacles
ros2 bag play native_run --clock --topics /tf /tf_static \
  /camera/camera/infra1/image_rect_raw /camera/camera/infra1/camera_info \
  /camera/camera/infra2/image_rect_raw /camera/camera/infra2/camera_info
# Once playback and the output recording finish, from the repository root
python3 tools/compare_ess_bag.py native_run --ess-bag ess_results
```

The [comparison tool](../tools/compare_ess_bag.py) uses `mcap-ros2-support`,
NumPy and PyYAML on the analysis machine. It joins original capture stamps,
reports valid fractions for each source's own field of view and counts extra
hazard cells in the same base-frame patch. For a common-view comparison it uses
both capture-time rectified camera models and recorded static transforms. Each
native return is projected onto the ESS grid, retaining the nearest D4 optical
Z per target pixel. The denominator is the number of ESS pixel centres visible
in D4 across the entire configured comparison range. The tool reports each
source's valid fraction there, joint coverage and median/p95 absolute optical-Z
disagreement with D4 (rounded to 1 mm) over jointly valid pixels. Missing
calibration or a missing transform is reported in the output. D4 provides
a measured stereo reference with its own errors. The tool reapplies the current swept-motion
policy to the recorded command, first with native evidence, then with the ESS
hazards added. This estimates potential additional stops. Closed-loop planner
latency, obstacle truth and target-board accuracy require separate measurements.

#### Packaged people detector

Autonomy starts the D455 people node automatically. The model is the Apache-2.0
416×416 NanoDet export from OpenCV Zoo. The workspace includes the offline export
script and license. When the ONNX is absent, supply a local copy of the full
upstream file and run the exporter with Python's `onnx` installed before building
the workspace. The exporter verifies the source SHA-256 and writes a checked,
fixed-input graph to the package source without changing its weights.
The ROS build installs the model with its license and attribution. Runtime does
not fetch files. [Upstream model and license](https://github.com/opencv/opencv_zoo/tree/main/models/object_detection_nanodet)
· [Model provenance](../ros2_ws/src/rover_autonomy/models/NOTICE)
· [Offline exporter](../tools/export_people_onnx.py)

```bash
python3 tools/export_people_onnx.py /path/to/object_detection_nanodet_2022nov.onnx
```

JetPack 6.2.1 includes CUDA 12.6, TensorRT 10.3 and cuDNN 9.3. The node first
tries the system TensorRT Python bindings and CUDA 12's `libcudart.so.12`. It
uses `trtexec` when it needs to build a plan. The parked baseline below
reported TensorRT for people. Check the current image with the service's
system Python and library environment. [JetPack 6.2.1 compute stack](https://developer.nvidia.com/embedded/jetpack-sdk-621)

```bash
dpkg-query -W libnvinfer10 python3-libnvinfer libnvinfer-bin cuda-cudart-12-6
/usr/bin/python3 -c 'import ctypes, tensorrt; ctypes.CDLL("libcudart.so.12"); print(tensorrt.__version__)'
```

The installer requests missing `python3-libnvinfer` and `libnvinfer-bin` at
the exact version of the installed `libnvinfer10`. For runtime version
`10.3.0.30-1+cuda12.5`, the downloads are
`python3-libnvinfer_10.3.0.30-1+cuda12.5_arm64.deb` and
`libnvinfer-bin_10.3.0.30-1+cuda12.5_arm64.deb`, plus any dependencies APT
finds missing. TensorRT uses the packaged ONNX, with no pip GPU wheel needed.
[NVIDIA Jetson APT packages](https://repo.download.nvidia.com/jetson/)

The first start builds
an FP16 engine and caches it under `${XDG_CACHE_HOME:-$HOME/.cache}/rover-capstone/people`
using the model SHA-256 and TensorRT version. Allow up to three minutes for the
first build. It runs in the separate people process and can contend for CPU and
RAM. Layer 0 and the Nav2 lifecycle manager start independently, and LiDAR still
provides the controller's moving tracks. A failed build or GPU probe falls
through to ONNX Runtime CUDA when a compatible **aarch64** wheel is already present
for the Humble Python ABI, CUDA and cuDNN. The last tier is single-threaded CPU,
using ONNX Runtime if present or the packaged OpenCV dependency. The
[backend code](../ros2_ws/src/rover_autonomy/rover_autonomy/person_inference.py)
caps GPU inference at 5 Hz and CPU inference at 1 Hz.
[ONNX Runtime CUDA provider](https://onnxruntime.ai/docs/execution-providers/CUDA-ExecutionProvider.html)

Check the startup backend and `ms` on `/people/detections` alongside controller
cadence. A missing model or failed startup probe leaves vision unavailable and
logs an error. The current image's package inventory, sustained GPU use and CPU
headroom need a matched run.
See [how LiDAR and vision interact](06_autonomy.md#passing-moving-people).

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

#### Dependency delta from the previous vehicle build

The `2998556` source already contained MPPI, the steering critic and the
collision monitor. The deployed vehicle used RPP. Treat the target package
inventory as unknown until `install_deps.sh --dry-run` on the Jetson.

| Area | Dependency or artifact to check against the vehicle image |
|---|---|
| Nav2 and plugins | `ros-humble-nav2-mppi-controller`, `ros-humble-nav2-collision-monitor`, Smac and Nav2 costmap/util, `ros-humble-pluginlib`, rclcpp and tf2. `libxtensor-dev` and `libxsimd-dev` must match the Humble MPPI build. Nav2's APT dependencies supply its library closure, including `tf2_geometry_msgs`, `tf2_eigen`, Benchmark and OpenMP. RPP and rotation shim remain in the inventory for comparisons. |
| Workspace C++ | `rover_mppi_critics` adds PeopleCritic alongside the steering critic. `rover_depth_layer` builds the retained and map-depth layers. `rover_mission_bt` links `ros-humble-behaviortree-cpp-v3`, also used by Humble Nav2. `rover_estimation` and `rover_lidar` build and load C++ estimator and scan relay components. The build uses `rclcpp_components`, `ament_cmake_python`, `ament_index_cpp`, Eigen, nlohmann JSON, `yaml_cpp_vendor` and `libyaml-cpp-dev`. Default test builds need ament gtest/pytest/test and Python pytest. |
| Native depth and recording | APT `python3-scipy`, `python3-opencv`, `python3-yaml`, Humble `message_filters`, `sensor_msgs_py` and `stereo_msgs`. The existing RealSense package must expose aligned/native depth and the unified camera IMU. `rosbag2_py` and the MCAP storage plugin support the recorder. The existing Station video path needs Python GI, the GStreamer typelib, and the base, bad (`h264parse`) and ugly (`x264enc`) plugin sets. |
| People model and optional inference | The [NanoDet ONNX](../ros2_ws/src/rover_autonomy/models/object_detection_nanodet_2022nov.onnx) is deployed with `rover_autonomy`. OpenCV is the CPU fallback. [TensorRT and ONNX Runtime](#packaged-people-detector) are detected automatically. A compatible `onnxruntime` or `onnxruntime-gpu` wheel in the service's Python 3.10 environment is optional. Install only one of them. `onnx` is used by the offline exporter. |
| GPU depth and mapping | The [native D455 producer](#cuda-acceleration-for-native-d455-depth) selects CUDA when available and uses Eigen/OpenMP as its CPU backend. [Isaac ROS nvblox](#nvidia-nvblox-on-jetpack-6) is an independent GPU mapper. Bring-up skips it when its ROS package, executable or CUDA device is absent. |

The dependency script owns the exact APT inventory. Its verification checks
the sourced workspace, both costmap classes, both MPPI critics, C++ component
libraries, the MCAP writer and one forward pass through the installed ONNX
on the CPU. Verification tries OpenCV first, then ONNX Runtime if present.

#### Source deployment and parked preflight

Run the Jetson blocks in the same Bash shell. The normal runtime unit launches the
physical drive. With motors powered it can turn all four steering axes to neutral
on start or bus reconnection. Starting or restarting that service with motors
powered, energising the motors, and sending a motion command each require the
user's go-ahead. The [native controller](../ros2_ws/src/rover_drive/cpp/drive.cpp)
defines the alignment sequence.

1. **Stage the reviewed worktree from the laptop.** Run from the worktree root
   using a shell with `rsync`. Use a fresh stage path. The transfer includes
   reviewed uncommitted files in the three source trees.

   ```bash
   set -e
   rover=taeholee@rover.local
   stage="rover-incoming/preflight-$(date +%Y%m%d-%H%M%S)"
   git status --short --branch
   git log -1 --oneline
   ssh "$rover" "mkdir -p '$stage'"
   rsync -azR --exclude=.git --exclude=private/ --exclude='*.local.md' \
     --exclude=__pycache__/ --exclude=.pytest_cache/ \
     ./ros2_ws/src ./jetson ./tools "$rover:$stage/"
   printf 'Jetson stage: %s\n' "$stage"
   ```

2. **Park, close the current run and back up the workspace on the Jetson.**
   Secure the stationary rover and isolate motor power while keeping the Jetson
   and sensors powered. Set `stage` to `$HOME/` followed by the path printed
   on the laptop. Check available space for the backup and
   clean build.

   ```bash
   set -e
   repo="$HOME/rover-capstone"
   : "${stage:?Set stage to the absolute Jetson staging directory}"
   test -s "$stage/ros2_ws/src/rover_autonomy/models/object_detection_nanodet_2022nov.onnx"
   test -f "$stage/tools/preflight_rover.sh"
   df -h "$HOME" "$repo"
   du -sh "$repo/ros2_ws"
   sudo systemctl stop rover-capstone.service
   mkdir -p -m 700 "$HOME/rover-backups"
   backup=$(mktemp -d "$HOME/rover-backups/deploy-XXXXXXXX")
   tar -C "$repo" -czf "$backup/workspace.tar.gz" ros2_ws/src jetson tools
   tar -C "$repo" -dzf "$backup/workspace.tar.gz"
   systemctl cat rover-capstone.service > "$backup/service.txt"
   printf '%s\n' "$stage" > "$backup/incoming-stage"
   printf 'Rollback archive %s/workspace.tar.gz\n' "$backup"
   ```

3. **Preserve vehicle calibration and promote the staged sources.** Compare the
   two `rover.yaml` files, especially wheel radius,
   zeros, signs and steering limits. Retain measured board-specific changes in
   the staged configuration and record the diff in the backup. Keep the shipped
   E4 cap in `drive.ros__parameters.max_drive_raw` in the staged copy, matching
   [the owner configuration](../ros2_ws/src/rover_drive/config/rover.yaml).
   The cap scales all four wheel goals together across navigation,
   recovery and teleop. Read the calibrated radius from the staged file and
   confirm the resulting `max_speed` in drive status.
   It takes effect when the drive starts; preflight verifies the E4 cap.
   [Wheel command scaling](../ros2_ws/src/rover_drive/cpp/swerve.cpp)

   ```bash
   cfg=ros2_ws/src/rover_drive/config/rover.yaml
   calibration=("$cfg" ros2_ws/src/rover_estimation/config/estimation.yaml
       ros2_ws/src/rover_lidar/config/lidar.yaml ros2_ws/src/rover_autonomy/config/depth.yaml)
   for f in "${calibration[@]}"; do
     if test -f "$repo/$f"; then diff -u "$repo/$f" "$stage/$f" || test "$?" -eq 1; fi
   done
   (cd "$stage" && "${EDITOR:-nano}" "${calibration[@]}")
   for f in "${calibration[@]}"; do
     if test -f "$repo/$f"; then diff -u "$repo/$f" "$stage/$f" || test "$?" -eq 1; fi
   done > "$backup/vehicle-config.diff"
   python3 -c 'import sys,yaml; v=yaml.safe_load(open(sys.argv[1]))["drive"]["ros__parameters"]["max_drive_raw"]; sys.exit(0 if type(v) is int and v == 70 else "Expected max_drive_raw: 70")' "$stage/$cfg"
   for tree in ros2_ws/src jetson tools; do
     rsync -a --delete --exclude=.git --exclude=private/ --exclude='*.local.md' \
       --exclude=__pycache__/ --exclude=.pytest_cache/ "$stage/$tree/" "$repo/$tree/"
   done
   ```

   Field bags and maps outside these three source directories stay in place.
   The rsync exclusions protect `private/` and `*.local.md` within the deployed
   trees, and the verified archive preserves the previous sources. Bring across any additional active vehicle calibration
   identified during comparison before building.

4. **Install dependencies and build with the service stopped.** Review the
   report first. Build all packages so both C++ plugins and the Python nodes
   come from this release. Moving aside the old build and install spaces prevents
   stale plugin libraries from qualifying a new build.

   ```bash
   cd "$repo"
   bash jetson/install_deps.sh --dry-run
   bash jetson/install_deps.sh --install
   mkdir -p "$backup/previous/ros2_ws"
   for tree in ros2_ws/build ros2_ws/install; do
     if test -e "$repo/$tree"; then mv "$repo/$tree" "$backup/previous/$tree"; fi
   done
   cd "$repo/ros2_ws"
   unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
   source /opt/ros/humble/setup.bash
   MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --executor sequential
   source install/setup.bash
   bash "$repo/jetson/install_deps.sh" --verify
   colcon test --executor sequential --return-code-on-test-failure
   colcon test-result --verbose
   ```

   `rover_drive` now uses `ament_cmake` for the native node and the existing
   Python console commands. Both launch profiles and `layer0.launch.py` use
   `drive_node_cpp`. Check `ros2 pkg executables rover_drive` for that binary
   and the Station executable. The Python `drive_node` entry point is the
   reference. Use a clean install prefix when switching revisions so the
   launch graph and installed executables come from the same build.

   Budget 8–20 minutes for a cold build on the 8 GB Orin Nano in MAXN_SUPER
   with two compile jobs, and 2–8 minutes for an incremental build. These are
   planning estimates before APT, tests and first TensorRT startup. The
   highest-risk ARM64 step is compiling and loading `rover_mppi_critics`
   against the installed Humble MPPI/xtensor/xsimd ABI. The Eigen-heavy
   estimator compilation is the other likely build-time and RAM bottleneck.

5. **Restart and check the parked sensors.** With motor power isolated, restart
   the service and leave the Station idle. A disconnected motor bus can report
   drive unavailable during this sensor-only check. If motor power is connected,
   obtain the user's go-ahead for steering alignment **before** restarting.
   Use the same ROS domain and RMW as the service. Run the read-only preflight
   once the nodes and sensors have come up.

   ```bash
   cd "$repo"
   sudo systemctl restart rover-capstone.service
   set -o pipefail
   bash tools/preflight_rover.sh | tee "$backup/preflight.txt"
   ```

   The script prints the observed rates, TF connections, recorder subscriptions,
   live depth processing and NanoDet backend, lifecycle and drive settings. It measures 120 s of
   parked process CPU as a fraction of six cores and samples temperature via
   `tegrastats`. The GO table fails for an unavailable required check, disk
   headroom below 10 GiB, parked load above the [3.5-core budget](06_autonomy.md#vehicle-cpu-budget),
   or temperature reaching 85 °C. If NanoDet is still building the first engine,
   check the journal and rerun after inference begins. At rest the controller
   may issue no velocity commands. Validate MPPI's active-loop deadline and CPU
   headroom on an authorised run using the [Jetson profiler](#jetson-compute-measurements).

   **Pre-drive check (`tools/preflight.py`).** With the full stack running and
   the sources sourced, `python3 tools/preflight.py [--seconds 10]` samples the
   live graph for about 20 s and prints one PASS/FAIL table; it exits 1 on any
   FAIL. It only subscribes, reads TF and queries lifecycle state: it never
   publishes a command or touches the E-STOP. It checks sensor, drive, battery,
   collision-cloud and `map`→`odom` (at least 8 Hz) rates, `/map`, drive status
   (ready, no bus failures, steering straight, E-STOP released, effective
   `max_drive_raw` of 70), the four Nav2 lifecycle nodes, mission readiness,
   flip state (`--expect inverted` for a flipped start), free log disk, recorder
   growth, CPU and temperature. Every threshold is a constant at the top of the
   script with its reason. Limits: steering "near commanded" assumes the wheels
   are parked straight, because the drive does not publish its commanded angle;
   the cap is inferred from the status `max_speed`, not read as a parameter.

6. **First low-speed autonomy test — user's go-ahead required.** With the
   chassis secured and hands clear, obtain approval to energise the motors and
   let steering align. Confirm Station reports drive and navigation ready and
   the running drive reports a limit of 30. Complete the
   [Layer 0 safety checks](#layer-0-safety-checks) before the ground run.
   Obtain approval for the ground run.
   In a clear, level area, mark the physical start. Use Station **GO TO** for a
   point about 0.5 m straight ahead on observed free floor. Keep E-STOP in reach.
   Check the stop and the recorded wheel and odometry speeds. Then request
   **HOME** and measure the actual endpoint from the mark. Record the boot-run
   directory, contacts, intervention, and home error. This first check calls
   for zero contacts and a return within 0.30 m. Keep the low limit until a
   subsequent speed increase is approved.

#### Layer 0 safety checks

Start with motor power isolated and navigation idle. Use read-only ROS topic
inspection to confirm the `drive` node, `/rover/drive_status`, latched E-STOP
delivery and the local commissioning parameter. Check the E-STOP and battery
reports from the Station and Pico. Complete the same-path software checks
with the simulated bus. After specific authorization, repeat the checks below
on a secured chassis with its wheels clear and an operator at the motor power
cutoff, before any ground motion. Startup steering alignment requires clearance.

- **E-STOP.** Verify a latched stop inhibits startup or clears an active source.
  Confirm zero wheel goals and encoder spin settling. Confirm release alone
  holds zero and a fresh command is required. During startup alignment, E-STOP
  releases steering torque. Out-of-range feedback during a latched stop also
  releases torque.
- **Link loss.** Drop the Station command stream while a stick command is held.
  Confirm `teleop_timeout`, zero wheel goals and feedback settling. Repeat with
  the monitored navigation command stream and check `nav_timeout`. Read the
  watchdog deadlines from [the deployed drive parameters](../ros2_ws/src/rover_drive/config/rover.yaml).
  Check the Station link and motor bus separately. With the U2D2 disconnected,
  Layer 0 can only attempt zero and torque release. Keep the physical power
  cutoff available and verify that bus recovery requires new commands.
- **Battery.** With a controlled test feed and the actual pack kept within its
  operating range, verify that fresh, sustained low cell readings stop navigation
  and manual control still works. Confirm stale readings and gaps reset the
  pending timer, and that fresh recovery readings clear the latch only after
  the configured interval. Require new navigation input after clear. A missing
  Pico report alone leaves the last latch state in force.

Measure matched parked and active `drive` process CPU and wheel feedback rate
with the [Jetson profiler](#jetson-compute-measurements). The port removes Python
work from the drive loop and sleeps while waiting for serial data. Expect lower
CPU use, with the USB and servo response still contributing to cycle latency.
The drive loop runs on the CPU and keeps the existing command and status cadence.

#### Rollback

Keep motor power isolated. Use the exact archive path printed in step 2, so an
unrelated newer backup cannot be selected. Run in a fresh Jetson Bash shell.
This restores the previous source, rebuilds its symlink install and restarts
the service only after the build succeeds. Bags, maps and APT packages stay in
place.

```bash
set -e
repo="$HOME/rover-capstone"
read -r -p 'Rollback archive path: ' archive
tar -tzf "$archive" >/dev/null
sudo systemctl stop rover-capstone.service
failed=$(mktemp -d "$(dirname "$archive")/failed-XXXXXXXX")
for tree in ros2_ws/src ros2_ws/build ros2_ws/install ros2_ws/log jetson tools; do
  if test -e "$repo/$tree"; then
    mkdir -p "$failed/$(dirname "$tree")"
    mv "$repo/$tree" "$failed/$tree"
  fi
done
tar -C "$repo" -xzf "$archive"
tar -C "$repo" -dzf "$archive"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/humble/setup.bash
cd "$repo/ros2_ws"
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --executor sequential
sudo systemctl restart rover-capstone.service
systemctl is-active rover-capstone.service
```

Restarting the restored service with motors powered requires the same
steering go-ahead.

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

## Jetson compute measurements

### Parked vehicle baseline, 2026-12-11

The Jetson Orin Nano has six Cortex-A78AE cores. With the `vehicle` profile
and all features active, the parked rover used **5.1–5.2 cores** with a load
average of 21. While driving, 2-minute windows showed 130–240 controller
10 Hz deadline warnings and about 33 failures to transform the robot pose
into the plan frame. The planner and behavior tree timed out, goals were
reissued and the rover twitched.

| Process | Cores | Process | Cores |
|---|---:|---|---:|
| rover_localization | 0.41 | flip_localization | 0.38 |
| depth_obstacles | 0.36 | escape (backup_selector) | 0.33 |
| station_link | 0.30 | mission | 0.28 |
| camera | 0.28 | ros2_bag_record | 0.28 |
| people (TensorRT) | 0.26 | localization_health | 0.24 |
| lidar | 0.24 | imu_mpu | 0.23 |
| drive | 0.21 | bt_navigator | 0.20 |
| controller_server | 0.17 | planner_server | 0.16 |
| behavior_server | 0.15 | smoother_server | 0.14 |
| collision_monitor | 0.14 | lifecycle_manager | 0.11 |
| slam_toolbox | 0.11 | | |

These process samples are 30 seconds long. The bare rclpy receive probe
reported the following percentages of one core per subscribing process.

| Probe | Rate | Core % |
|---|---:|---:|
| `/tf` raw subscription | 52 Hz | 13.6 |
| `TransformListener` | same TF stream | 17.2 |
| `/imu/mpu/data_raw` | 200 Hz | 19.6 |
| `/odometry/local` | 48 Hz | 8.5 |
| `/rover/wheel_states` | 48 Hz | 7.0 |
| Depth image | 26 Hz | 8.5 |
| `/scan` | 10 Hz | 1.8 |
| Costmaps or map | observed rate | <1.1 |
| Idle node | — | 0.7 |

Localization health received about 4 of 10 scans per second under load
with the default queue. A depth of 20 recovered the scan stream. Keep the
estimator's 40 ms pose and TF period. The timer change in `bbd6b1e` reports
parked CPU falling from 5.17 to **4.28 cores**. Compare delivery ages with
source stamps when measuring overrun recovery.

### CPU budget for the consolidated graph

The C++ MPU publisher is independent. The physical D800 component shares
the localization process with the upright scan relay and estimator. C++
localization health uses one dynamic TF callback to monitor map correction
and fill its own buffer. The current Python role processes each share a TF
listener. The standalone C++ selector also has its own TF buffer. Station
pose lookup is limited to 10 Hz. Capture
time transforms and the velocity samples used by depth and recovery
remain on the estimator stream. Sensor queues absorb brief executor
delays and the existing source age checks still apply.

The following planning arithmetic predates the role split and native selector.

| Change | Planning arithmetic, in cores |
|---|---:|
| Five fewer Python listeners among flip localization, mission, depth, recovery, Station and people | 5 × 0.08–0.12 = 0.40–0.60 |
| Move localization health, including its second raw TF callback | 0.14–0.16 estimated current cost − 0.04–0.08 native = 0.06–0.12 |
| Move MPU publishing and FIFO polling | 0.23 − 0.04–0.08 = 0.15–0.19 |
| Move LiDAR parsing and tyre masking into `rover_localization` | 0.24 − 0.05–0.08 = 0.16–0.19 |
| Total | 0.77–1.10 saved from 4.28, projecting 3.18–3.51 parked |

The 0.172-core listener figure is from the bare probe at 52 Hz. The table
assumes 0.08–0.12 core at the lower TF rate and excludes the timer's
already measured saving. The current health cost and new native costs
are estimates. The health row includes both of its old TF subscriptions.
DDS participant consolidation and GPU acceleration have no assigned saving.
Drive and the depth pipeline run in Python. The
acceptance targets remain at most **3.5 cores parked** and sustained **10 Hz
control while driving**. Measure both with the complete package, including
the recorder and the same viewer load. [Decision and limits](08_plan.md#jetson-cpu-budget-decision)

For a CPU-only table from an already running stack on Linux, use the
[per-node sampler](../tools/measure_rover_cpu.py) described in the
[vehicle CPU budget](06_autonomy.md#vehicle-cpu-budget).

On the Jetson, source the installed workspace in the same ROS domain and middleware as the running stack. From the repository root, capture the board inventory and profile a repeatable segment with the same camera, recorder and Station viewer load.

```bash
mkdir -p logs/jetson-profile/mppi-baseline
bash jetson/jetson_check.sh | tee logs/jetson-profile/mppi-baseline/board.txt
bash jetson/jetson_profile.sh --seconds 300 --controller-hz 10 --out logs/jetson-profile/mppi-baseline
```

The inventory queries JetPack/L4T, the system Python SciPy import and Debian package, clocks, online CPUs and RAM. It reports whether MAXN SUPER is available, its ID, whether it is active and whether it occupies ID 2. An unreadable mode table yields an unknown result unless the active query identifies the mode. [Inventory](../jetson/jetson_check.sh), [NVIDIA power-mode queries](https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/SD/TestPlanValidation.html)

The default profile lasts five minutes. Use `--seconds 600` for ten. Compare per-process CPU and RSS in `cpu.csv`, board-wide `tegrastats.log` and `summary.json`. CPU 100% means one logical core. Composed nodes share a PID. Stock `ros2 topic hz` rotates six-second windows over the scan, MPU-9250 IMU, D455 depth image and eight command topics. Its readings and times go in `topic_hz.log`. One CLI reader runs at a time. A continuous observer samples lightweight CameraInfo and command streams. Arrival gaps include IMU FIFO bursts and observer overhead. [Profiler](../jetson/jetson_profile.py), [Humble CLI](https://github.com/ros2/ros2cli/blob/humble/ros2topic/ros2topic/verb/hz.py)

Repeat the parked segment and an identical active mission. Check CPU p95, power, temperature, sensor gaps and FIFO/CRC counters. Use the configured controller frequency for command gaps. Nav2 logs missed control loops independently. A null warning count indicates insufficient evidence of an active controller and log publisher. Measurement of the consolidated graph is pending. [Humble controller loop](https://github.com/ros-navigation/navigation2/blob/humble/nav2_controller/src/controller_server.cpp)

For a DDS trial in an isolated shell, export `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`.
For UDP unset `CYCLONEDDS_URI`. For Iceoryx SHM point it at the Cyclone XML.
SHM requires a compatible Humble Cyclone build, RouDi in the same IPC
namespace and memory pools sized for the payload. Check endpoint QoS, Keep
Last depth and RouDi introspection. Variable-length image, scan and
PointCloud2 messages still require serialization.
[Cyclone XML](../ros2_ws/src/rover_drive/config/cyclone_shm.xml) · [Humble RMW restrictions](https://github.com/ros2/rmw_cyclonedds/blob/humble/shared_memory_support.md)

For an isolated sensor scheduling trial, verify online CPU IDs and the
permitted affinity. Apply scheduling to the test processes and verify
`nice` and `affinity` in the resulting `cpu.csv`.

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
are set up on the operator's laptop as described in devkyber/Rover
`docs/11_jetson_bringup.md`. Passwords are never written in this repository.

### USB-C link

When the Jetson has booted Linux, its USB-C port appears on the laptop as a
USB network adapter (Jetson at `192.168.55.1`, laptop gets `192.168.55.100`)
plus a serial console. If the laptop sees no new network adapter or serial
port, Linux has not started: the board is off, still in UEFI (see the boot
firmware check above), in recovery mode, or the cable is charge-only. A board
in recovery mode shows up as an NVIDIA USB device (vendor `0955`) instead.
