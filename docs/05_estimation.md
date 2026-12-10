# Estimation

Two layers, as in most mobile robots:

| Layer | Frame it publishes | Rate | Job |
|---|---|---|---|
| Local ESKF (`rover_estimation`) | `odom → base_link → chassis_link`, `/odometry/local`, flip state | 200 Hz filter, 50 Hz output | Smooth, continuous motion estimate that never jumps |
| Global SLAM (`slam_toolbox`, planned) | `map → odom` | scan rate | Correct drift against the map; relocalize after a flip |

The local estimator was written for this vehicle: MPU-9250 on the Jetson,
four swerve modules, a chassis that drives on either face. Nothing in it is
tuned from the old skid-steer rover; its numbers are starting values until
recordings from this chassis exist.

## Pieces

| File | Job |
|---|---|
| `rover_imu/mpu9250.py`, `imu_node.py` | Reads the MPU-9250 FIFO at 200 Hz (I²C `/dev/i2c-7`, or SPI) and the AK8963 at 100 Hz; publishes `/imu/mpu/data_raw`, `/imu/mpu/mag` in the sensor frame ([wiring](02_hardware.md#mpu-9250-on-the-jetson-header)) |
| `rover_estimation/eskf.py` | The 15-state error-state filter: prediction and the measurement models. No ROS, no vehicle knowledge |
| `rover_estimation/estimator.py` | Decides which update runs, with what noise: alignment, standstill, wheel odometry, flip, gaps. Owns every gate (`EstimatorConfig`) |
| `rover_estimation/estimator_node.py` | ROS wiring: topics, TF, `/rover/flip_state`, status JSON for the Station |
| `rover_estimation/config/estimation.yaml` | IMU mounting (`imu_rpy_deg`, `imu_position`) and node switches |

Wheel geometry, wheel radius and the flip axis are read from
`rover_drive/config/rover.yaml`, so the drive node and the estimator cannot
disagree about them.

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
| Alignment | Tilt from the mean accelerometer, gyro bias from the mean gyro, yaw = 0 | 1 s with every gyro sample under 2 °/s, accelerometer steady, wheels stopped. At start and on Station **NEW RUN** |
| Wheel velocity | `h = Rᵀ v` against the swerve WLS twist `(vx, vy, 0)` moved to the IMU point (`+ ω × r_imu`) | Every `/rover/wheel_states` (50 Hz) while a face is down (not TRANSITION or ON_SIDE) and the roll/pitch rate is under 30 °/s (`tip_rate_skip`) |
| Zero velocity (ZUPT) | `v = 0` | IMU still for 0.4 s **and** every drive servo below 0.05 rad/s (or no wheel data in 0.5 s) |
| Zero rate (ZARU) | mean gyro = `bg` | Same as ZUPT. This is what tracks gyro-bias drift |
| Gravity | mean accelerometer = `Rᵀ (0, 0, g) + ba` | Same as ZUPT; corrects roll and pitch at every stop |
| Velocity hold | `v = 0`, σ 0.02 m/s | No wheel data for 0.5 s, IMU moving or not. The IMU alone cannot measure translation (double integration drifts metres per minute), so position is held and reported as not valid (`position_valid: false`); the Station then shows attitude only |
| Tipping hold | `v = 0`, σ 0.10 m/s (`flip_vel_sigma`) | Flip state TRANSITION or ON_SIDE, or roll/pitch rate over 30 °/s. A flip turns the chassis in place, so the speed from before the flip must not keep integrating |
| LiDAR velocity | `h = Rᵀ v` against the PL-ICP scan-matching velocity `(vx, vy, 0)`, σ 0.02 m/s, same chi-square gate as the wheels ([LiDAR velocity](#lidar-velocity)) | Each `/scan` (10 Hz) matched against the scan 0.2 s earlier, when the match passes its checks and the chassis is not tipping. `use_lidar_odometry` (default true) |
| Magnetometer heading | horizontal field direction in odom stays at its value at alignment | Off (`use_mag: false`) until a hard/soft-iron calibration on the chassis exists; gated by field strength |

For alignment and standstill detection, the IMU buffer keeps the sample
immediately before the start of the time window. This lets a quiet interval
span the required duration even when the sensor timestamps fall between
checks. An IMU gap starts a new window.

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

### LiDAR velocity

Wheels measure what the tyres do. When the chassis is wedged they keep
turning, and the wheel twist reports motion that is not happening.
`lidar_odometry.py` measures the room instead. It matches each scan (about
300 beams) against the one 0.2 s earlier with point-to-line ICP, starting from
the wheel twist. Point-to-point ICP recovered only 60 % of a 2 cm step in a
test room, because after a move the beams land on other spots of the same
wall. A match is used only if it passes all of these checks:

- 60 % of the points are within 5 cm after convergence, with an RMS under 2 cm;
- the speed is under 1 m/s;
- the scene is not degenerate. The eigenvalue ratio of the summed surface
  normals `Σ n nᵀ` must be at least 0.05; in a corridor all the normals point
  across it and the ratio is near 0.

Worked example: in a 4 × 3 m room, moving forward at 0.10 m/s, the walls shift
2 cm in 0.2 s, and ICP returns t = (0.020, 0.000), so v = (0.10, 0.00) m/s. If
the rover is wedged with its wheels turning at 0.1 m/s, the scans are
identical. ICP returns v ≈ 0 and pulls the filter's velocity back toward it.

The checks are unit tests on synthetic scans (`test_lidar_odometry.py`); the
noise and acceptance rate on the D800 are not yet measured.

Missing or late data: a gap of more than 0.1 s between IMU samples skips
that interval and inflates the covariance. Without IMU data the estimator
publishes no pose and no flip state; the drive node then falls back to the
Station's INVERTED button within 1 s.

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
4. SLAM keeps the same map: `scan_upright` republishes the scan in an upright
   frame once the face has settled for 1 s ([06](06_autonomy.md#driving-on-either-face)).

The wheels keep receiving commands through all of this.

## Outputs

| Output | Content |
|---|---|
| `/odometry/local` | `odom → base_link` pose, base-frame twist, covariance from the filter |
| TF | `odom → base_link` and `base_link → chassis_link` (identity or the flip rotation) |
| `/rover/flip_state` | State, mapping in use, up-z; the drive node follows it while it is fresh |
| `/rover/estimation_status` | JSON: aligned, alignment progress, still, flip, biases, slip residual, NIS per update, counts, pose |

The Station shows the attitude, the 2D path and ALIGNING progress from the
status. **NEW RUN** publishes `/rover/estimation/reset`: hold the rover still
for a second afterwards.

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

That shows the equations and the update logic are consistent. It does not
show accuracy on the vehicle: real vibration, wheel slip, servo latency,
the IMU mounting and the noise values are all untested. Yaw is unobserved
without the magnetometer or SLAM and drifts with the gyro bias between stops.
