# Kinematics and flip

The [Layer 0 command implementation](../ros2_ws/src/rover_drive/cpp/swerve.cpp)
ports the command equations from the
[Python swerve reference](../ros2_ws/src/rover_core/rover_core/swerve.py).
The estimator uses the odometry equations. The
[drive equivalence test](../ros2_ws/src/rover_drive/test/check_drive_equivalence.py)
compares raw goals and drive telemetry against the Python node.

## Frames

- `chassis_link`: fixed to the body. x forward, y left, z up when the rover
  sits on its "top-up" face. Wheel pivots, steering angles and sensor mounts
  are always given in this frame.
- `base_link`: upright frame for planners and the operator. Equal to
  `chassis_link` when upright; rotated 180° about the flip axis when
  inverted.

The flip axis (roll about x, or pitch about y) depends on how the chassis
tips over and is still open ([08](08_plan.md#open-decisions)). The code
supports both.

## Flip state

| State | Meaning | Mapping used |
|---|---|---|
| UPRIGHT | Top face up | Upright |
| INVERTED | Bottom face up | Inverted |
| ON_SIDE | Neither face down (gravity within about 25° of the chassis plane) | Last settled face |
| TRANSITION | Tumbling, or a new face not yet held for 0.3 s | Last settled face |

The classifier reads the gravity "up" direction in `chassis_link` (from the
ESKF attitude, or the accelerometer at rest before the filter is ready).
A face counts as down when `|up_z| > cos 40°`, and must stay down for 0.3 s
before the mapping switches; rotation faster than 120 °/s holds the old
mapping. These numbers are in `FlipConfig` and are starting values to tune
on the vehicle.

At startup or re-alignment, the still-window gravity fit selects the face
by its vertical sign, including on a slope outside the classifier's settled
band. That selection has its own source stamp even while state is TRANSITION.

**The flip state never stops the wheels.** It only selects frames and signs.

What actually turns the chassis over is worked out in
[09](09_simulation.md#tip-over-and-flip-physics-mujoco-study): it slides on
a slope long before it could tip (static tip angle 68–76°), and it lands
inverted when it drives off a drop of about 0.3 m or more.
On a side or a steep slope the wheels keep driving with the last mapping, so
the rover can push itself over or climb out. In autonomous mode, Layer 4 may
choose a recovery manoeuvre while on a side; manual driving always works.
Drive selects the newest delivered confirmation from the estimator or operator
by source time, with operator priority for equal timestamps. The
[`FlipState` contract](../ros2_ws/src/rover_interfaces/msg/FlipState.msg) retains
the last face decision's time through ON_SIDE, TRANSITION and report dropouts.
Thus settlement between reports still changes the mapping. A restarted
estimator's unconfirmed default cannot replace it. Operator clicks use stamped
[`FaceCorrection`](../ros2_ws/src/rover_interfaces/msg/FaceCorrection.msg), so
late latched delivery cannot undo newer evidence. Before any confirmation,
Layer 0 uses the upright mapping. Simultaneous loss of drive and all face
evidence cannot recover the physical face until a confirmation arrives. All
sources use the rover host's steady clock and boot epoch, independently of
ROS time. Alignment selects and stamps a face even when a slope remains in
TRANSITION. A ROS clock rewind restarts estimator alignment while retaining
the face evidence; the source clock continues forward. Missing stamps and
other-boot messages cannot replace a selected face.

Station ping/pong maps browser `performance.now()` to the rover steady clock;
the click is stamped before WebSocket transmission. Receipt and DDS replay
  do not refresh it. Clock samples up to 200 ms use the midpoint, with up to
  100 ms error from asymmetric delay. Slower samples below the link watchdog
  timeout use the conservative end of the interval: evidence can be as old
  as one round trip, but cannot be dated in the future. Events within that
  uncertainty can be ordered incorrectly. A click without a recent usable
  sample remains pending until synchronization. The Station retries the same
  timestamped correction until drive telemetry acknowledges its timestamp,
  boot epoch and requested face. INVERTED displays PENDING or ACKNOWLEDGED;
  the ON/OFF value remains the actual reported mapping, which newer IMU
  evidence can replace. Reconnects retain the pending correction; explicit
  disconnect, another rover address or a changed boot epoch display cancellation
  and require another click. Drive commands continue independently.
  This is a software ordering regression
check, not vehicle motion qualification.
None of these states gates or limits wheel commands.

The central LiDAR is close to the floor when the chassis is inverted, where
the floor, wheels or terrain can
obscure useful returns. Autonomy uses the
[post-landing localization check](05_estimation.md#inverted-scan-health)
to choose between continuing and [retracing the driven route](06_autonomy.md#retrace-home).

## Sign table

What changes when the chassis is inverted, written in `chassis_link`:

| Quantity | Roll flip (about x) | Pitch flip (about y) |
|---|---|---|
| Forward speed `vx` | same | reversed |
| Sideways speed `vy` | reversed | same |
| Yaw rate `wz` | reversed | reversed |
| Steering angle | from the chassis-frame twist (no extra sign) | same |
| Wheel spin for a given ground speed | reversed (contact on the other side of the tyre) | reversed |
| LiDAR scan, camera image | handled by the TF tree; image rotated 180° for display | same |
| Which chassis wheel is "front-left" in the world | FR | RL |

## Swerve equations

For wheel *i* with steering pivot `s_i`, contact offset `d_i = (0, e_i)`
along its axle, steering angle `δ_i` and wheel radius `r`:

```text
p_i = s_i + R(δ_i) d_i                           contact point
u_i = v + ω_z J p_i + δ̇_i J R(δ_i) d_i           contact velocity
t(δ_i) · u_i = c · ω_i · r                       rolling (c = +1 upright, -1 inverted)
n(δ_i) · u_i = 0                                 no side slip
J = [[0, -1], [1, 0]],  t = (cos δ, sin δ),  n = (-sin δ, cos δ)
```

On this chassis each tyre touches the ground `e = 107 mm` outboard of its
steering axis (measured 2026-12-09): `e = +0.107` for the left wheels and
`−0.107` for the right wheels at `δ = 0`. Because `J R(δ) d = −e t(δ)`, the
offset never changes the steering angle (`n · J R d = 0`); it only adds
`−e (ω_z + δ̇)` to the rolling speed. The tyre swings around its axis when the
body yaws or the wheel steers, so it has to roll even when steering in place.

### Command path

`wheel_commands(twist, wheels, r, previous, inverted, axis)`:

1. Rotate the base-frame twist into `chassis_link` (sign table).
2. For each wheel, the pivot velocity `u = (vx − ω_z y, vy + ω_z x)` gives the
   heading `atan2(u_y, u_x)` and speed `|u|`.
3. Pick between the heading and heading + 180° with reversed spin, whichever
   is inside the steering limits and closer to the previous angle. With ±90°
   limits every direction is reachable. A heading up to `seam` (12°) past a
   limit is driven at the limit (the projection, at most 1 − cos 12° = 2 %
   lost) instead of flipping the wheel to the other end. Without this seam
   hysteresis a heading wobbling across ±90° while driving sideways swung the
   wheel about 180° each time. This is the "discontinuity plane" of modules
   with limited steering range ([arXiv 2510.19054](https://arxiv.org/abs/2510.19054)).
4. Hold: if the wheel's speed is below `steer_hold_speed` (0.02 m/s) or the
   new heading is within `steer_deadband_deg` (6°) of the previous angle,
   keep the previous angle and drive the component of `u` along it,
   `u_x cos δ + u_y sin δ` (at most 1 − cos 6° = 0.5 % lost).
5. Spin `= c · (speed − e (ω_z + δ̇)) / r`, where `δ̇` is the measured steering
   rate. At zero speed the previous angle is held and only the swing term
   remains.

Why step 4: a planner's command wanders a little every cycle, and at low
speed a small sideways wobble is a large heading change: 0.02 m/s across
0.05 m/s is 22°. On 2026-12-09 the steering servos chased that noise, 1,821°
of steering per metre driven under Nav2 on the rover and 1,227°/m in the
lab simulation (`sim/analyze_run.py`).

The drive controller holds back the translation part while a wheel is still
turning to its heading (`cos` of the heading error), but not the swing part:
rolling with the swing is what keeps the steering scrub-free. E-STOP zeroes
both.

### Ø200 steering limits

Viewed from the top of the chassis, counterclockwise is positive and 0° points
straight ahead. The tyre centre moves along x by `−e sin δ` relative to its
pivot. With the configured offsets, the front-left and rear-right modules
open clockwise. The front-right and rear-left open counterclockwise. All
four wheels use the same configured outward and inward travel. The December
10 torque-off sweep records the angles reached by hand on each wheel.
The drive rounds the endpoints toward 0° to whole encoder counts and reports
them as `steer_limits_deg`. These bounds are in `chassis_link` for either face.
Wheel spin can reverse to roll along the other direction of a permitted steering line.

[`rover.yaml`](../ros2_ws/src/rover_drive/config/rover.yaml) enables
`steer_asymmetric_limits` independently of the rolling radius. A radius of
0.100 m or more enables the bounds as well. The drive controller holds steering
and sends zero drive speed if a requested twist has no permitted steering
line on any module. It reports the cause in `/rover/drive_status` under
`steering_blocked`. At startup, steering moves toward straight ahead while
the propulsion motor torque is off. The drive enables propulsion after all
four steering servos settle. Startup targets straight ahead from the measured
position, including positions outside the driving limits. A timeout releases
steering torque. After the automatic retry budget in the
[drive controller](../ros2_ws/src/rover_drive/cpp/drive.cpp) is exhausted, an
operator E-STOP release resets it. Station displays `STEERING ALIGNING`
while centering and `STEERING LIMIT` if alignment fails. During driving the
encoder feeds steering alignment and odometry. The controller continues to
generate wheel-speed and bounded steering goals when the encoder reads
outside the limits. E-STOP releases torque if holding the measured angle
would require steering correction. The straight-ahead zeros and physical
clearance still need to match the assembled vehicle.

After a failed bus transfer while driving, the drive sends zero wheel speed
and retries on the open bus. Station reports `MOTOR BUS RETRY` while this
retry is active. Three consecutive failed cycles, or failure to send zero
wheel speed, trigger torque release and reconnection. Station reports
`MOTOR BUS FAULT` until the drive comes back up. The drive then requires a
fresh command. E-STOP skips the retry if a bus error occurs.
The native Linux adapter waits for data from the U2D2 and uses the same
Protocol 2.0 sync read and sync writes as the reference.
[ROBOTIS packet format](https://emanual.robotis.com/docs/en/dxl/protocol2/)

The servo diagnostics disable their raw steering sweeps in the Ø200 profile.
Use a pure rotation, a stop, then straight motion to approach a diagonal
destination if the configured ranges block direct motion. The current Omni planner can request
mixed twists that the drive layer has to stop.

### Odometry path

`body_twist(measurements, wheels, r, inverted, axis)` uses Present Position,
Present Velocity of the steering servo and Present Velocity of the drive
servo. Four wheels give eight equations for three unknowns `(vx, vy, ω_z)`,
solved by weighted least squares. The RMS residual is a slip indicator: one
wheel spinning freely or skidding makes it jump. Setting a wheel's weight
to 0 (for example a fast-spinning wheel at low current, meaning it has lost
contact) removes it; two wheels are the minimum.

## Worked example

Pivots at x = ±0.15 m, y = ±0.12 m, r = 0.055 m (placeholder geometry used in
the tests). Command: 0.3 m/s forward while turning left at 0.5 rad/s.

Upright, front-left wheel: `u = (0.3 − 0.5·0.12, 0.5·0.15) = (0.24, 0.075)`,
so steering 17.35° and spin 0.2514 / 0.055 = 4.57 rad/s.

| Wheel | Upright steer, spin | Inverted (roll) steer, spin |
|---|---|---|
| FL | 17.35°, 4.57 rad/s | −11.77°, −6.69 rad/s |
| FR | 11.77°, 6.69 rad/s | −17.35°, −4.57 rad/s |
| RL | −17.35°, 4.57 rad/s | 11.77°, −6.69 rad/s |
| RR | −11.77°, 6.69 rad/s | 17.35°, −4.57 rad/s |

Upright, the right wheels are on the outside of a left turn, so they spin
faster. Inverted about x, chassis FR is now on the world's left side and
becomes the slow inner wheel; every spin is reversed because the ground
touches the other side of the tyre. The test suite checks that the odometry
path recovers the same twist in both cases.
