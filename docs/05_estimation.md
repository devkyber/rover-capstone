# Estimation

Two layers, as in most mobile robots:

| Layer | Frame it publishes | Rate | Job |
|---|---|---|---|
| Local ESKF (`rover_estimation`) | `odom → base_link → chassis_link`, `/odometry/local`, flip state | 200 Hz filter, 50 Hz output | Smooth, continuous motion estimate that never jumps |
| Global SLAM ([06](06_autonomy.md#driving-on-either-face)) | `/pose` and, through the landing adapter, `map → odom` | Pose after processed scans, TF at the configured period when scans advance | Correct drift against the map and match the first usable scan after landing |

The vehicle launch starts both by default. The estimator and upright scan
relay are C++ ROS 2 components in `rover_localization` in both vehicle and
simulation launches. They share one executor and use intra-process delivery
for the upright scan, flip state and dynamic TF. Consumers in other
processes receive the same DDS topics. Static TF retains its transient-local
QoS. The Python filter remains the replay reference and supplies the C++
tuning defaults at build time. Launch still limits OpenBLAS and OpenMP to
one thread for the NumPy nodes. See the
[vehicle CPU budget](06_autonomy.md#vehicle-cpu-budget) for timing and attribution.

The local estimator was written for this vehicle: MPU-9250 on the Jetson,
four swerve modules, a chassis that drives on either face. LiDAR velocity
updates use the upright scan relay shared with autonomy. The filter uses
wheel and MPU updates while that stream is unavailable.

## Pieces

| File | Job |
|---|---|
| [`imu_node.cpp`](../ros2_ws/src/rover_imu/cpp/imu_node.cpp) | Drains the MPU-9250 FIFO and reads the AK8963 over I²C or SPI. Publishes sensor-axis `/imu/mpu/data_raw` with the accelerometer offset applied and `/imu/mpu/mag` ([wiring](02_hardware.md#mpu-9250-on-the-jetson-header)) |
| [`eskf.cpp`](../ros2_ws/src/rover_estimation/cpp/eskf.cpp) and [`eskf.py`](../ros2_ws/src/rover_estimation/rover_estimation/eskf.py) | C++ filter and Python reference for 15-state prediction and measurement models |
| `rover_estimation/estimator.py` | Update order, filter noise and sensor consistency gates (`EstimatorConfig`) |
| `rover_estimation/lidar_odometry.py` | Bounded point-to-line scan matcher and measurement covariance (`LidarOdomConfig`) |
| [`estimator_node.cpp`](../ros2_ws/src/rover_estimation/cpp/estimator_node.cpp) | ROS topics, capture-time TF retry, odometry, flip state and Station status |
| `rover_estimation/config/estimation.yaml` | IMU mounting (`imu_rpy_deg`, `imu_position`) and frame names |

Wheel geometry, wheel radius and the flip axis are read from
`rover_drive/config/rover.yaml`, so the drive node and the estimator cannot
disagree about them.

## Numerical equivalence

Build and run the estimator package tests on Humble. The synthetic C++
comparison exercises both settled faces, both configured flip axes and a
continuous roll from upright to inverted, an inverted crab segment and a
roll back upright.
It also covers LiDAR velocity and slip, calibrated heading, camera gyro
fusion and fallback, an IMU gap and reset.
For a recorded run, use the same comparison executable with the bag inputs.

```bash
uv run --offline ros2_ws/src/rover_estimation/test/check_cpp_equivalence.py \
  --cpp ros2_ws/build/rover_estimation/estimator_equivalence \
  --runs /path/to/vehicle_runs --run 20261210-151147_boot
```

The comparison checks pose, twist, biases, every covariance element,
innovation scores, flip state and counters after each filter input. To
include auxiliary IMU samples, put the calibration YAMLs used for the run
in its `config/` directory alongside the copied estimator settings. Bags
with recorded upright scans use them with capture-time TF. For older bags,
the field replay reconstructs upright scans from recorded raw scans,
vehicle poses and the wheel-echo model. This comparison measures filter
equivalence on the supplied events. Live ordering and TF delivery require
a ROS graph test.

Before calibration-driven fusion was added, the two field bags below
supplied 277,667 filter inputs in total. Both
used reconstructed upright scans. Innovation gates, state transitions and
fusion counters matched. The synthetic cases cover the settled inverted
state, which did not occur in these two recordings.

| Run | IMU inputs | Wheel inputs | Upright scan inputs | Accepted LiDAR updates | Max position difference per axis |
|---|---:|---:|---:|---:|---:|
| `20261210-151147_boot` | 117,432 | 29,241 | 5,613 | 1,358 | 9.53e-13 m |
| `20261209-205043_boot` | 96,761 | 23,933 | 4,687 | 469 | 3.34e-14 m |

## State

All at the IMU point, odom frame unless noted:

| State | Size | Meaning |
|---|---|---|
| `p` | 3 | Position, m |
| `v` | 3 | Velocity, m/s |
| `q` | 4 (3 in the error) | Attitude `chassis_link → odom`; full 3D, so upside down is an ordinary attitude |
| `bg` | 3 | Gyro bias, chassis frame |
| `ba` | 3 | Accelerometer bias, chassis frame |

The attitude error is a small rotation in the chassis frame,
`R_true = R · Exp(δθ)`. Prediction integrates the bias-corrected gyro and
accelerometer:

```text
a_w = R (a_m − ba) + g          g = (0, 0, −9.81)
p  += v dt + ½ a_w dt²
v  += a_w dt
q   = q ⊗ Exp((ω_m − bg) dt)
```

## Updates and when they run

Every IMU sample is first rotated into `chassis_link` with `imu_rpy_deg`.

| Update | Measurement model | Runs when |
|---|---|---|
| Alignment | Tilt from the mean calibrated accelerometer, gyro bias from the mean gyro, residual accel bias along the measured up vector | 1 s of steady IMU data at start and on Station **NEW RUN** |
| Wheel velocity | `h = Rᵀ v` against the swerve WLS twist `(vx, vy, 0)` moved to the IMU point (`+ ω × r_imu`) | Every `/rover/wheel_states` (50 Hz) while a face is down (not TRANSITION or ON_SIDE) and the roll/pitch rate is under 30 °/s (`tip_rate_skip`) |
| Zero velocity (ZUPT) | `v = 0` | IMU still for 0.4 s **and** every drive servo below 0.05 rad/s (or no wheel data in 0.5 s) |
| Zero rate (ZARU) | mean gyro = `bg` | Same as ZUPT. This is what tracks gyro-bias drift |
| Gravity | mean accelerometer = `Rᵀ (0, 0, g) + ba` | Same as ZUPT; corrects roll and pitch at every stop |
| Velocity hold | `v = 0`, σ 0.02 m/s | No wheel data for 0.5 s, IMU moving or not. The IMU alone cannot measure translation (double integration drifts metres per minute), so position is held and reported as not valid (`position_valid: false`); the Station then shows attitude only |
| Tipping hold | `v = 0`, σ 0.10 m/s (`flip_vel_sigma`) | Flip state TRANSITION or ON_SIDE, or roll/pitch rate over 30 °/s. A flip turns the chassis in place, so the speed from before the flip must not keep integrating |
| LiDAR velocity | Planar base-origin velocity in `base_link`, with covariance from the scan match ([LiDAR velocity](#lidar-velocity)) | Accepted `/scan_upright` pairs after alignment, on a settled face and with fresh wheel and IMU data |
| Magnetometer heading | horizontal field direction in odom stays at its first quiet calibrated reading | A matching calibration, a fresh field sample and the strength, dip and heading checks below |
| D455 angular rate | Blend the camera and MPU rates in chassis axes for attitude prediction | A matching characterization and a fresh sequence of agreeing samples |

For alignment and standstill detection, the IMU buffer keeps the sample
immediately before the start of the time window. This lets a quiet interval
span the required duration even when the sensor timestamps fall between
checks. An IMU gap starts a new window.

During **initial alignment**, a parked chassis may have a narrow vibration
peak at the frequency in [EstimatorConfig](../ros2_ws/src/rover_estimation/rover_estimation/estimator.py).
An acceleration spread above the normal limit and below twice that limit
keeps a candidate window. It needs a full alignment interval of at least
100 samples, no gap over 10 ms, and quiet gyro, gravity magnitude and
available wheel feedback. The [native estimator](../ros2_ws/src/rover_estimation/cpp/estimator.cpp)
fits a sine and cosine of that frequency to each centred acceleration axis.
The remaining standard deviation must be below half the normal limit
and every absolute residual below the normal limit. A high-spread prefix
remains subject to the fit until it leaves the window. Alignment uses
the original means. Once aligned, the ordinary raw standstill checks apply.

This check cannot establish rest by itself. Missing wheel data gives no
evidence about translation. A small, sustained rotation during alignment
can still bias the gyro estimate. Keep the vehicle stationary at startup.

The wheel twist comes from [`body_twist`](04_kinematics_and_flip.md#odometry-path)
with the contact sign of the settled face, so the same code works inverted.
The vertical component (velocity along the chassis normal ≈ 0) is what keeps
roll and pitch correct while driving.

Wheel-update noise grows with speed (`0.04 + 0.10·|v|` m/s). It is multiplied
by 4 when the WLS residual exceeds 0.05 m/s or the wheel yaw rate disagrees
with the gyro by more than 0.5 rad/s, and the update is skipped above a
0.20 m/s residual (a wheel lifted or sliding). A chi-square gate rejects
outliers; after five rejections in a row the filter assumes it, not the
wheels, has drifted, reopens its velocity uncertainty and accepts the wheels
again.

### MPU level calibration

The hardware driver subtracts the offset in
[`mpu_accel.json`](../ros2_ws/src/rover_imu/config/mpu_accel.json) in sensor
axes. The FIFO channel order, gyro and magnetometer stay in sensor axes.
`/imu/mpu/data_raw` carries offset-corrected specific force with no attitude
estimate. The driver echoes the applied offset in `/imu/mpu/status` so a bag
can recover the input to this correction. The estimator rotates the sensor
vectors into `chassis_link` with
[`estimation.yaml`](../ros2_ws/src/rover_estimation/config/estimation.yaml).
The same physical rotation applies on either face. Simulation produces
samples in the configured sensor axes and has no hardware offset to remove.

At alignment the ESKF attributes the remaining acceleration magnitude
error to bias along the measured up axis. Its
[`EstimatorConfig`](../ros2_ws/src/rover_estimation/rover_estimation/estimator.py)
sets the prior uncertainty of the residual accelerometer bias. At rest one
gravity vector constrains the combination of tilt and bias. The calibrated
prior limits how far the filter can move along that ambiguity as it fuses
wheel motion and gravity. A restart or a stop on a grade still reports
the grade.

For a new mounting or sensor, record stationary MPU, MPU status and wheel
samples on a verified level surface with each face down. Choose quiet
intervals after the chassis settles. The average of the two sensor-frame
gravity vectors estimates the sensor offset. Their half-difference gives
up in the sensor frame. Gravity identifies roll and pitch. Set yaw from
the installed board axes. From the repository root on Linux:

```bash
PYTHONPATH=ros2_ws/src/rover_estimation uv run --offline \
  --with numpy --with pyyaml --with mcap-ros2-support --with lz4 --with zstandard \
  python -m rover_estimation.level_calibration \
  --estimation-config ros2_ws/src/rover_estimation/config/estimation.yaml \
  --upright /path/to/upright.mcap 5 20 --inverted /path/to/inverted.mcap 5 20
```

Times are seconds from the first MPU sample in each bag. Repeat either face
argument to check multiple captures. The
[`fitter`](../ros2_ws/src/rover_estimation/rover_estimation/level_calibration.py)
checks wheel motion, IMU variance, capture coverage and gravity magnitude.
It prints settings and the residual roll and pitch of each capture. Use
`--reuse-bias` with the offset JSON for a mount-only refit from upright
captures with the same sensor. Check the residuals on a separate level
capture before updating the configuration files. A floor with unknown
grade and a shifted mount or sensor can produce the same one-face reading.

### Calibrated magnetic heading and camera gyro

The offline [calibration tool](../tools/calibrate_imus.py) generates the
rover-local YAML read at estimator startup. File names, frames, units and
validation live in [imu_calibration.py](../ros2_ws/src/rover_estimation/rover_estimation/imu_calibration.py).
Capture and validation steps are in [TEST_DAY](07_data_and_logging.md#test_day-imu-calibration).

The magnetic correction is `m = R_ci · A · (raw − offset)` in microtesla.
The hard-iron offset translates the measured ellipsoid and the soft-iron
matrix maps it to a sphere. The first fresh, quiet, settled reading within
the calibrated field norm sets the odom heading and vertical field fraction.
The update checks those field properties, the horizontal component and the
heading innovation. It skips tipping. Odom yaw stays relative to alignment.
Motor current and nearby steel can change the field at the same heading.
Evaluate that disturbance on a separate powered run before assessing drift.

The D455 camera-to-MPU rotation is fitted from time-matched angular rates
about three axes. Let `w_c` be the camera's bias-corrected gyro rotated into
`chassis_link` and `w_m = gyro_mpu − bg`. Attitude prediction uses
`(1 − α) w_m + α w_c` for each accepted pair. The ESKF scales its MPU bias
Jacobian by `1 − α`. The weight comes from measured camera sample noise and
MPU prediction noise. It is capped at one half, and the filter retains the
MPU process noise to allow for timing error and common vibration. Each
camera sample participates in at most one MPU prediction. Missing, stale or
disagreeing data reverts to MPU prediction.

The MPU still supplies accelerometer prediction, standstill and alignment.
Both calibrated observations apply on either face with fixed physical
mounting transforms. Near a landing, time skew and vibration may cause the
gyro cross-check to reject otherwise valid messages. Compare the recorded
status counters and errors against independent headings before assessing drift.

### LiDAR velocity

The matcher registers the newer scan into the older base frame using each
scan's capture-time `base_link ← laser_upright` transform. This accounts for
the LiDAR's offset when the chassis rotates in place. Wheel translation and
gyro yaw over the same interval seed point-to-line ICP. A near-range cut
excludes residual tyre returns from this matcher and robust weights reduce
the effect of unmatched surfaces. A bounded bearing-bin search and fixed
iteration cap keep the computation on one CPU thread.

The final inliers give a Hessian `JᵀJ` over planar translation and yaw.
The fit rejects a nearly singular Hessian, as with two ideal parallel
walls. In a partly constrained scene it suppresses steps along the weak
eigenvector and inflates variance along that direction.
Overlap, residual and physically plausible motion checks also apply.

The SE(2) log divided by the time between sweep midpoints gives mean body
velocity and yaw rate. The matcher compares yaw with the bias-corrected gyro
over that interval. The scan innovation along measured travel is
`uᵀ(v_scan − v_wheels)`, where `u` is the direction of the interval-mean
wheel velocity in `base_link`. The ESKF uses the same direction for the
base-origin velocity Jacobian, including the IMU offset. The projected
covariance `uᵀΣu` keeps the match's directional uncertainty and its noise
floor for correlated returns and sweep distortion. The gyro supplies yaw.
The simulator casts all rays at its stamped pose, so the estimator uses
that stamp directly for simulated scans.

At rest, during rapid changes in wheel velocity or with stale, degenerate
or rejected pairs, estimation continues on wheel and IMU updates. The
midpoint represents the sweep as a whole. Individual beams can still shift
during a turn, and moving objects and poor overlap can reduce accuracy.
Sustained disagreement on accepted pairs raises `lidar_slip` telemetry.
The flag expires without fresh comparisons and wheel weights follow the
usual wheel residual and gyro checks. A long scan gap reseeds the matcher
with the next fresh scan. An IMU gap, turnover or estimator reset clears
the pair and slip history.

See [B2](08_plan.md#b2-lidar-odometry-into-the-eskf) for the field replay
and rollout status.

Missing or late data: a gap of more than 0.1 s between IMU samples skips
that interval and inflates the covariance. Without IMU data the estimator
publishes no pose and no flip state; the drive node then falls back to the
Station's INVERTED button within 1 s.

### Wheel radius and LiDAR range check

The `20261211-231055_C_radius_2p5m` bag contains one straight 0.06 m/s teleop
pass. Trapezoidal integration of `/rover/wheel_states` by header stamp gives
24.394, 24.365, 24.358 and 24.383 rad at FL, FR, RL and RR. The mean is
24.375 rad (3.879 output turns), or 2.535 m with the radius in
[rover.yaml](../ros2_ws/src/rover_drive/config/rover.yaml). Integrating the
body-frame [swerve twist](04_kinematics_and_flip.md) with measured steering
and steering rates gives 2.535 m along the forward axis and 3 mm along the
lateral axis.

The bag reports XH430-V350-R model 1040. All recorded drive rates are integer
steps of the driver's Present Velocity conversion. Steering angles are on the
4,096-count output position grid. The servo's internal 353.5:1 gear train is
already reflected in the output units. The bag records drive velocity and
steering position, so it cannot verify independent drive position deltas or
the output-to-wheel ratio. [Drive conversion](../ros2_ws/src/rover_drive/rover_drive/controller.py),
[ROBOTIS XH430-V350-R manual](https://emanual.robotis.com/docs/en/dxl/x/xh430-v350/)

Each of the 723 `/scan` messages has 1,800 bins at 0.2°, with 1,757 finite
returns at the median. On the 720 scans with captured bearings, the selected
beam is within 0.101° of its bin centre. The median 100.56 ms revolution
implies about 2,172 native firings at the datasheet's sample rate before
binning. The bag records binned returns, so the native count is an estimate.
The 23:44 boot capture has a scan with 258 finite returns. The first 100
scans in the subsequent `20261212-003303_D_pass_E1_blocked` bag have the same
grid and 1,734–1,778 finite returns. The continuity check rejects turns with
large packet gaps before publishing onto this grid. Neither run logs the
build SHA. [Packet and turn assembly](../ros2_ws/src/rover_lidar/cpp/ld_protocol.hpp),
[STL-27L datasheet, §§4.1 and 7.2](https://resources.ampheo.com/static/datasheets/morpheus-tek/stl-27l.pdf)

Point-to-point ICP on `/scan_external`, using measured bearings where present,
excludes ranges below 0.50 m and above 12 m. Chaining scans over the motion
with zero initial translation and yaw gives 2.505, 2.546 and 2.530 m at
strides of one, three and five scans. Reversing the same chains gives
2.508, 2.543 and 2.532 m. These are consistent with the reported 2.555 m at
the scale of a few centimetres. A separate fit of the forward wall in raw
scans during stationary windows finds 4.130 m before and 1.545 m after, a
2.585 m change. It uses the same visible plane at both endpoints with a
15 mm inlier trim, so it bypasses ICP chaining but still uses LiDAR range.
The run has no surveyed wall offsets or synchronized ground-truth endpoints.
The farther wall range exceeds the datasheet's 2 m accuracy test interval.
Forcing the reported ICP result to the owner's approximate 2.45 m tape
distance would multiply scan distances by about 0.959. The bag cannot
establish that correction or distinguish tape endpoint error, wheel slip,
and range bias. The two distances imply rolling radii of about 0.1048 m
(ICP) and 0.1005 m (tape). [Calibration decision](08_plan.md#open-decisions)

For the next calibration run:

1. Park on level ground. Place a matte flat target at surveyed perpendicular
   distances from the LiDAR optical centre, for example 0.5, 1, 1.5, 2, 3
   and 4.5 m. Record the tape readings with stationary `/scan` and beam
   bearings. Fit a plane to near-normal returns at each distance. Compare
   fitted offsets to tape and estimate the slope and intercept of measured
   versus true distance. Repeat a distance and change target angle to test
   whether the fit generalizes beyond one view.
2. With the rover loaded, mark the start and end of a level 10 m straight
   track. Use a plumb reference at the same chassis datum and record both
   endpoints with stationary scans and event markers. Repeat in both travel
   directions and on both faces. Capture sign-corrected drive Present
   Position alongside wheel rates without changing servo mode. Check counts
   against one marked physical wheel turn to confirm the output-to-wheel
   ratio, and compare position deltas with trapezoidal velocity integrals.
3. Divide the surveyed displacement by the mean wheel angle after checking
   the four wheels for slip. Compare each pass with stationary wall-offset
   differences and ICP at several scan strides. Use the repeated tape
   measurements to select the rolling radius. Apply a LiDAR correction only
   if independently measured range bias repeats on held-out distances and
   improves the displacement check there.

### Moving LiDAR clusters

The [people tracker](../ros2_ws/src/rover_autonomy/rover_autonomy/moving_obstacles.py)
clusters adjacent upright-scan returns and registers them with the laser pose
at capture time in `odom`. `map` can jump at loop closure, so the tracker fits
velocity in the continuous local frame. Each axis has a position and velocity
state. For an interval `dt`, it predicts `position + dt × velocity`, propagates
covariance with acceleration noise, and corrects both states using the measured
cluster position. Association compares each measurement to the predicted position.

The tracker requires consistent motion in both halves of the recent history
and LiDAR returns beyond the old and new locations in the opposite scans.
This differentiates moving returns from a changing view of a wall or a chair.
Occlusion, missing far returns, merged clusters, and odometry error limit this
test. Each snapshot carries a capture timestamp, projected position, velocity,
observed cluster radius and remaining lifetime per verified mover. The tracker
owns the prediction horizon and matches optional camera confirmations to fresh
LiDAR tracks. See [passing moving people](06_autonomy.md#passing-moving-people)
for how the controller uses these estimates.

## Through a flip

1. The chassis starts to roll or pitch faster than 30 °/s: wheel updates stop
   (wheels leaving the floor spin freely) and velocity is held loosely at zero.
   The gyro rate passes 120 °/s or the up vector leaves both faces (40° tilt):
   the flip state goes to TRANSITION (or ON_SIDE).
   In simulation a 2 s flip at 0.15 m/s left 4 cm of position
   error instead of 11 cm without the hold (`test_flip_while_driving_does_not_carry_speed`).
2. A face is down for 0.3 s: the state becomes UPRIGHT or INVERTED. Position
   and velocity uncertainty is inflated, because the landing is not modelled.
3. With INVERTED, `base_link ← chassis_link` becomes a 180° rotation about the
   flip axis, the drive contact sign becomes −1, and wheel updates resume.
4. `scan_upright` resumes the upright scan stream after its settling interval.
   The first usable scan can correct `map → odom` against the existing map
   while the filter continues publishing local odometry. See the [match and
   mission limits](06_autonomy.md#driving-on-either-face).

The wheels keep receiving commands through all of this.

## Outputs

| Output | Content |
|---|---|
| `/odometry/local` | `odom → base_link` pose, base-frame twist, covariance from the filter |
| TF | `odom → base_link` and `base_link → chassis_link` (identity or the flip rotation) |
| `/rover/flip_state` | State, mapping in use, up-z at 20 Hz while the IMU is fresh |
| `/rover/estimation_status` | Diagnostic JSON at 10 Hz with alignment, stillness, flip, biases, wheel slip, LiDAR update, NIS, counts and pose |

The Station shows the attitude, the 2D path and ALIGNING progress from the
status. **NEW RUN** publishes `/rover/estimation/reset`: hold the rover still
for a second afterwards.

### Pose used for final approach

The [mission pose controller](06_autonomy.md#precise-final-approach) compares the
requested pose with `map → base_link`. This combines the ESKF's locally smooth
`odom → base_link` with the landing adapter's `map → odom` correction. Position error is rotated
into the upright `base_link` before computing velocity, and yaw uses the shortest
signed angle. A SLAM correction can move the estimated pose while the wheels
are stationary. The goal tolerance measures agreement in the map frame, and
physical arrival error also depends on SLAM bias, wheel slip and the home pose
estimate.

## Global localization health

The autonomy launch monitors the `scan_topic` and frames from
[`slam.yaml`](../ros2_ws/src/rover_autonomy/config/slam.yaml). With the rover's
root namespace, Humble's SLAM Toolbox publishes `/pose` as
`PoseWithCovarianceStamped` after a processed scan in mapping and localization.
The covariance comes from the scan match. Raw match response and optimized
pose-graph covariance are internal to SLAM Toolbox.
[Humble SLAM Toolbox source](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_common.cpp)

`/rover/localization_health` is a 5 Hz `std_msgs/String` JSON report with
`state`, `observed_state` (before recovery hysteresis), `reasons`, `stamp_s`,
the upright scan rate, input ages, translational and wrapped yaw jumps,
the last threshold-triggering jump, and match covariance age and sigmas.
`xy_sigma_m` is the square root of the largest eigenvalue of the planar
covariance block. Unknown numbers are `null`. TF freshness requires an
advancing stamp. The monitor also compares transform values between packets
with equal stamps. Input age uses the older of header time and receipt. The
healthy state can miss gradual drift or a wrong match with small covariance.
The adapter advances the public TF stamp with upright scans between fitted
poses. `map_odom_age_s` measures delivery of that edge, and
`covariance_age_s` measures time since the last native fit. Compare both when
diagnosing lag. The [run F timing comparison](06_autonomy.md#moving-slam-timing)
also shows why bag receipt and the live monitor can give different ages.

The defaults and ROS parameter names live in
[`HealthLimits`](../ros2_ws/src/rover_autonomy/rover_autonomy/localization_health.py).
Degraded can come from a correction step, scan or TF age, a low upright scan
rate, or recent high match covariance. Larger steps and longer gaps indicate
lost localization. A brief hold preserves jump evidence across the publish
interval and promotion requires sustained improvement. Covariance expires
so a stationary rover awaiting another processed scan can continue on scan
and TF evidence. Mission recovery uses the default loss age for its brief
map-edge grace, with separate scan and pose checks. The covariance thresholds
are provisional. See
[mission behaviour](06_autonomy.md#localization-during-exploration).

### Inverted scan health

The landing adapter checks the first native SLAM handoff after a turnover
against the carried map pose at the native scan's capture time. It holds
native updates during the independent landing fit and rejects a handoff
outside the translation and heading bounds in the
[adapter](../ros2_ws/src/rover_autonomy/rover_autonomy/flip_localization_node.py).
Wheel and IMU odometry continues through the handoff. Its displacement
while the rover is being handled can still accumulate in the map pose.
Run G separates that odometry component from a much larger rejected-fit
candidate. [Run G evidence](08_plan.md#vehicle-step-g-flip-and-retrace)

The same report adds an `inverted` object after an inverted landing. It carries
the landing stamp, the decision and reason, the B5 inlier fraction when B5
accepts a match, and scan statistics. Valid returns are finite and within
the reported sensor range. Floor hits are the fraction of valid returns
consistent with a downward ray ending near the floor. The report also gives
the 10th, 50th and 90th range percentiles.

The monitor reverses the upright relay's bearing reindexing so it can project
each return in the physical laser plane. At capture time it gets laser height
from TF relative to the axle and the configured axle clearance. For range
`r` and unit ray vertical component `d_z`, the return height is
`h_laser + r d_z`. The floor band shrinks as the sensor approaches the
ground, so shallow wall returns still need to be close to an actual floor
intersection. This assumes a local flat floor near wheel height. Ramps,
uneven terrain and uncertain axle clearance can confound the floor fraction.
The CPU samples one scan per health report. A recent B5 fit or recent
post-landing SLAM pose with no active jump or high-covariance warning is the
fit evidence. A trusted fit stays eligible while the robot remains within
SLAM's travel thresholds and the current inputs remain good. The fitted
pose is a proxy for working scan matching and can miss
map errors. The upright scan and TF still reach their existing consumers.

The [thresholds](../ros2_ws/src/rover_autonomy/rover_autonomy/inverted_health.py)
are provisional. Across 26 stationary, inverted scan poses in the lab
raycaster with simulated noise, valid returns were 97.4–98.4% with normal
LiDAR and 6.0–21.2% under the [scenario fault](09_simulation.md#inverted-lidar-occlusion).
Normal median ranges were 1.70–2.50 m and the flat scans had zero floor hits.
The floor cutoff uses synthetic downward rays. The 17 boot bags, two depth
clips and three depth samples under `vehicle_runs` contained no settled
inverted segment. Live inverted thresholds need vehicle data.

### Field bag threshold replay

[`replay_localization_health.py`](../tools/replay_localization_health.py)
runs the live classifier from MCAP timestamps at 5 Hz, from the first
evidence of both autonomy inputs until the last raw scan. Of 17 boot bags
in `vehicle_runs`, seven contained `map → odom` and an upright-scan receipt
proxy. `scan_upright` sends `base_link → laser_upright` immediately before
publishing the scan with the same stamp. The other ten bags contained raw
scans only for this analysis. No bag contained `/pose` covariance. Each scored
run starts with a degraded recovery interval. Depth samples duplicate parts
of boot bags and the two depth clips carry neither required health input.

| Boot run | Max upright gap | Max map correction (m / °) | Ticks OK / degraded / lost | Episodes OK / degraded / lost |
|---|---:|---:|---:|---:|
| 20261209-202814 | 0.229 s | 0.040 / 1.39 | 1056 / 10 / 0 | 1 / 1 / 0 |
| 20261209-203202 | 0.263 s | 0 / 0 | 521 / 10 / 0 | 1 / 1 / 0 |
| 20261209-203402 | 0.419 s | 0 / 0 | 1232 / 10 / 0 | 1 / 1 / 0 |
| 20261209-203823 | 0.353 s | 0.262 / 2.55 | 2385 / 25 / 0 | 2 / 2 / 0 |
| 20261209-204639 | 0.404 s | 0.263 / 4.99 | 1113 / 26 / 0 | 2 / 2 / 0 |
| 20261209-205043 | 0.346 s | 0.045 / 6.19 | 2384 / 10 / 0 | 1 / 1 / 0 |
| 20261210-151147 | 4.623 s | 7.367 / 21.09 | 2321 / 396 / 191 | 26 / 20 / 8 |

All seven scored runs had median upright rates of 10 Hz. Mean raw scan
rates across the 17 boots were 9.83–9.96 Hz. The bag replay measures trigger
frequency. Live covariance, actual pose error during those jumps, and Nav2's
mission response require separate measurements.

## Why our own ESKF and not `robot_localization`

`robot_localization` fuses generic odometry and IMU messages well, but it
cannot gate updates by contact or flip state, swap kinematics when inverted,
use the slip residual, or learn the gyro bias at every stop. Writing the
filter here keeps those decisions in one readable file (`estimator.py`).

## What is and is not tested

`test_estimator.py` drives a simulated rover through the estimator with
ideal and noisy IMU readings: alignment and bias learning at rest, no
alignment while moving, starting upside down, straight and sideways runs,
a full circle, driving inverted, a roll-over in the air, and NEW RUN. Each
ends within 0.1 m and 2° of the simulated truth.

Vehicle accuracy depends on real vibration, wheel slip, servo latency,
the IMU mounting and noise values. The magnetometer and
SLAM can provide a heading reference. The [scan-pair update](#lidar-velocity)
uses gyro yaw to check the match before fusing translation along measured travel.
