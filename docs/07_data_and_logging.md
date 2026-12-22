# Data and logging

## One run, one folder

`run_recorder` (rover_drive) writes every run to the Jetson SSD:

```text
~/rover-capstone/logs/runs/<YYYYMMDD-HHMMSS>_<name>/
  run.json        run identity, effective parameters, bag counts and gaps
  config/         installed YAML, behavior tree snapshots and recorder QoS
  bag/            rosbag2, MCAP storage
  recorder.log    ros2 bag's own output
  video_*.mp4     camera recordings made during this run
```

A run starts when the runtime starts (`..._boot`) and on every Station
NEW RUN, which closes the previous run and uses the RUN name box as
`<name>`. STOP LOG closes the bag until the next NEW RUN.
`ros2 bag info <run>/bag` lists what is inside.

The main bag uses MCAP with `zstd_fast` chunk compression. It keeps the IMU,
magnetometer, wheel states, odometry, TF, drive command stages, E-STOP, flip
state, battery and status topics. With autonomy running it also captures
maps, plans, mission commands, status and decisions. Simulation bags include
simulated truth and go to `logs/sim_runs/`. See [09](09_simulation.md) for
simulation reports and analysis.

| Evidence | Topics and cadence |
| --- | --- |
| Laser inputs | `/scan`, `/scan_external`, `/rover/lidar_beam_bearings` and `/scan_upright` at scan cadence, about 10 Hz on the vehicle. The original bearing array shares the raw scan stamp. |
| Depth evidence | `/depth/obstacles`, `/depth/low_marks`, `/depth/guard`, `/depth/collision`, `/depth/clear`, floor support, drop lips and reobservation outputs at their source cadence. The guard can also refresh retained evidence. `/depth/objects` reports changes. The main bag keeps depth samples, CameraInfo and extrinsics, and the dense `/depth/floor` cloud is a live diagnostic. [Depth producer cadence](06_autonomy.md#vehicle-cpu-budget) |
| Run and configuration changes | `/parameter_events`, `/rover/estimation/reset`, recorder and clip commands, and `/rover/event_marker` on events. `/rover/recorder/status` at 1 Hz. |
| Depth evidence | `/depth/obstacles`, `/depth/low_marks`, `/depth/guard`, `/depth/collision`, `/depth/clear`, floor support, drop lips and reobservation outputs at their source cadence. The guard can also refresh retained evidence. `/depth/objects` reports changes. The main bag keeps depth samples, CameraInfo and extrinsics, and the dense `/depth/floor` cloud is a live diagnostic. [Depth producer cadence](06_autonomy.md#vehicle-cpu-budget) |
| Run and configuration changes | `/parameter_events`, `/rover/estimation/reset`, recorder and clip commands, and `/rover/event_marker` on events. `/rover/recorder/status` at 1 Hz, with byte totals sampled every 5 s after the bag opens and refreshed at close. |
| Compute and link | `/rover/platform_status` at 1 Hz. `/rover/station_link_status` carries the browser's last ping RTT at about 1 Hz per connected control page plus connection, disconnection and browser reconnect reports. Station batches these for publication once a second and includes the rover's receipt time. |
| Sampled costmaps | `/rover/recording/local_costmap` and `/rover/recording/global_costmap` retain the original `OccupancyGrid` header, frame, resolution, origin and cells. Comparison runs also record RPP lookahead diagnostics when published. [Sampling cadence](06_autonomy.md#vehicle-cpu-budget) |

The full [main bag allowlist](../ros2_ws/src/rover_drive/rover_drive/recording_topics.py)
also covers the swept approach footprint on `/rover/collision_footprint` and
the final approach request on `/cmd_vel/final_approach`.
Streams require an active publisher and DDS discovery. Check the topic counts
for each run.

### Run identity and close statistics

`run.json` opens with resolved bring-up arguments, recording modes, wall and
monotonic time, the Linux boot ID, and the system clock sync result when
available. Supply `ROVER_BUILD_GIT_SHA` and/or `ROVER_BUILD_ID` in the runtime
environment when a deployment has a release identity. A checkout-backed
symlink install can report the current source SHA and tracked changes under
`ros2_ws/src`. A copied install without an explicit build ID may have no
recoverable SHA.

The recorder copies and hashes installed source YAML, including controller and
planner overlays. It samples effective ROS parameters using read-only requests
for up to 20 seconds. The boot bag starts these requests after a 10-second
delay to let Nav2 configure. The manifest includes each node's sample time and
identifies parameter services that were absent or had no reply. It archives the
behavior tree XML reported by Nav2, including a launch-generated tree, and
hashes a selected saved map's pose graph, data and home file, plus raster files
if present. The D455's profiles come from its parameters and its firmware from
the camera's existing device-info service when available. The IMU and LiDAR
drivers expose configuration and status without firmware revision strings.
Use the bag's parameter events to inspect changes after a node was sampled.

On close, `run.json` records the recorder's exit status, actual bag message
counts and the longest nonnegative gap between consecutive bag timestamps
per topic in write order. It counts backward timestamp steps separately.
Gaps between bag start or stop and the nearest message are outside this measure,
and topics with fewer than two messages have a null gap. A cleanly closed bag
can still have silent topics, DDS losses or recorder drops. A power cut can
leave `close_status` as `open`. If the recorder has counts but cannot verify
the MCAP message indexes, it keeps the counts and reports unavailable gaps.
The recorder uses lower CPU scheduling priority and reads only the indexes at
close, without decompressing recorded sensor payloads.

### Recording budget

For an ordinary lab run, plan on **about 7–10 MB/min of additional MCAP data**
after compression, excluding video, clips and opt-in native depth or IR.
Recompressing the archived 10 December raw scan payloads gave about 4.1 MB/min
as a proxy for one more scan stream. The new bearings are about 4.4 MB/min
before compression. Depth low-mark cloud size varies with the scene. Budget
less than 0.2 MB/min for the 1 Hz platform and link reports and occasional
markers, plus a small parameter and config snapshot per run. This estimate
uses archived data and configured rates. Measure the combined workload on
the field profile during the parked check, including the now-recorded D455 IMU.

Both production profiles record bounded costmap samples. At the configured sizes
and sample rates, the 4 × 4 m local grid and a 20 × 20 m global grid contribute
about 2.3 MB/min together before compression. The recorder caps serialized
samples at 16 KiB local and 256 KiB global, bounding grid payloads to about
4.1 MB/min before compression. Larger grids are skipped and tallied in
`costmap_oversize_drops`. This makes the default useful on lab-sized maps.
The recorder uses best-effort copies and leaves Nav2's grid rates
independent of recording.

`/rover/platform_status` reports per-core busy percentages, RAM and swap
capacity and availability, readable thermal zones and CPU policy frequencies,
thermal cooling states and disk free space. Its write rate is for the block
device containing the run folder and can include other processes. CPU load
and write rate need two samples. Unreadable counters are unavailable.
`reported_throttling` reflects recognized cooling devices with a nonzero
state. Firmware-only or unreadable throttling may be absent.

To diagnose a stall, align `/cmd_vel_nav` (controller or behaviour),
`/cmd_vel_smoothed`, `/cmd_vel/autonomy_selected` (normal or recovery), and
`/cmd_vel/nav` (after collision monitoring) by bag time. Compare the last
two with `/rover/escape_event`, the command source in `/rover/drive_status`
and measured `/rover/wheel_states`. Treat a silent topic as missing evidence,
and distinguish requested speed from measured chassis motion. Older bags can
lack the intermediate command topics.

Raw D455 depth images (about 553 MB/min uncompressed at 640×480, 16-bit, 15 Hz) are
recorded only in a **depth run**: Station NEW RUN with "depth" in the name
(for example `floor_depth`), or `{"action": "new_run", "name": ..., "depth":
true}`. Keep a depth run to a minute or two of the scene you want to replay
offline; recording depth through a whole evening on 2026-12-09 filled 45 GB.

The main bag always requests `/camera/camera/imu`, the D455 gyro and
accelerometer united with the camera's header timestamp. It also records
moving-person tracks and localization health when published. Keep full-rate
rectified IR for short standalone ESS captures. See [ESS setup](03_setup.md#optional-light-ess-stereo-on-orin-nano).
The run bag keeps colour calibration and the aligned-depth CameraInfo stamps
used to identify synchronized framesets. The `/depth/floor_support` grid
records the ground evidence behind a speed cap or hazard stop. Colour is kept as video
and in event clips. A short [camera comparison](03_setup.md#d455-depth-and-mount) can capture
both depth streams with RGB. Measured 2026-12-09 with the rover still and
no depth: about 0.25 MB/s uncompressed (11 s, 4,326 messages, 2.8 MB).

### Test-day logging

1. During the parked check, start a named run in Station and hold still for
   estimator alignment. Wait for the recording badge and verify live TF
   and the streams required by the case. Check on-disk rate, per-core
   headroom, write rate and temperatures with the intended Station workload.
2. Start a fresh named run for each case. From a sourced ROS shell in the
   same ROS domain, mark observed contacts, near-misses, false stops,
   clear controls and takeovers as they happen. Include measured clearance,
   target or photo ID when available. The operator defaults to the shell
   user and can be set explicitly.

   ```bash
   ros2 run rover_drive mark_event contact "left front tyre, chair leg B" --operator spotter
   ```

   Markers are `std_msgs/String` JSON with `kind`, `note`, `operator` and the
   sender's wall-clock `stamp_ns`. Use the bag receipt time for alignment if
   the shell's clock is uncertain. A marker labels the main bag. Match an
   event clip using its `/rover/clip_event` time window.
3. Use STOP LOG and wait for the run to close. Check `run.json` and
   `ros2 bag info <run>/bag` for required topic counts, latched TF, unexpected
   gaps and failed closes. Copy the entire run folder, including configuration,
   clips and any separately collected survey or truth evidence.

### TEST_DAY IMU calibration

Use separate named captures on the fully assembled rover. Secure the chassis
for hand rotations and keep the drive disarmed during calibration capture.
Run powered comparisons during separately authorized checks. Save bag folders,
measured headings and the resulting YAML together. Repeat after replacing or
remounting either IMU or changing nearby ferrous hardware.

1. After warm-up, record a parked bag with both IMUs, stationary for at least
   10 s. Check header rates and gaps in both streams. Use a separate longer
   stationary capture to compare cold and warm bias.
2. Record one slow-rotation bag with a full yaw sweep upright and inverted.
   Include tilted rotations through roll and pitch to span the magnetic field
   in three dimensions and excite all three gyro axes. Use a clear area away
   from steel objects and keep the electrical and mounting configuration
   representative. Two flat sweeps alone leave parts of both fits unobservable.
3. Copy the captures to the offline analysis computer. The tool accepts a run
   folder, a bag folder or an MCAP file. Write candidate files alongside the
   copied captures.

   ```bash
   uv run tools/calibrate_imus.py mag path/to/rotation_run --output mpu9250_mag.yaml
   uv run tools/calibrate_imus.py d455 path/to/parked_run path/to/rotation_run --output d455_gyro.yaml
   ```

4. Record independent upright and inverted headings, stationary holds, slow
   turns and a controlled turnover. Check magnetic error and heading jumps
   against measured headings with drive electronics under the intended load.
   Check D455/MPU frame agreement, header skew, gaps and residuals on turns
   and during landing. Keep the fit, stationary noise and bias reports with
   the captures. The reported accelerometer offset is relative to the MPU
   at rest. The tool characterizes the gyro for fusion.
5. For an authorized deployment, place accepted files in
   `~/rover-capstone/private/calibration/` for the user running ROS, then
   restart the runtime. Check `mag_calibration`, `d455_calibration`,
   `mag_ref`, `d455_gyro` and the counters in `/rover/estimation_status`.
   Verify gyro fallback by replaying a missing or disagreeing camera stream.
   Use a fresh named run with both files installed to measure heading drift,
   pose continuity and command behavior against the reference measurements.

### Event clips

`clip_recorder` keeps the last 30 s of D455 depth (thinned to 5 Hz) and
colour (2 Hz) in memory, about 150 MB. It writes them, plus 10 s after, as an
MCAP clip when something worth learning from happens:

- the operator drives during a mission (an intervention);
- E-STOP;
- `escape` fires;
- the mission manager gives a goal up;
- `/rover/clip/command` `{"reason": ...}`.

Clips go to `<run>/clips/<HHMMSS>_<reason>/`. The run's own bag holds the
small topics for the same window. There is at most one automatic clip a
minute, and every trigger and save is on `/rover/clip_event`. This is the
practice of fleet data engines: record densely only around events, so an
evening costs megabytes of bag plus a few clips instead of 45 GB.

Retained vehicle data: `logs/vehicle_runs/<run>/` on the Mac holds the
2026-12-09 runs without depth images (`sim/analyze_run.py` reads them), and
`logs/vehicle_runs/depth_samples/` short depth clips at 5 Hz for replaying
the depth layer.

## Score a run

From the repository root, pass a vehicle run directory or MCAP to
[score_run.py](../tools/score_run.py). For a simulated trial, pair the scenario
JSON with its boot bag and ROS launch log.

```bash
python3 tools/score_run.py logs/vehicle_runs/<run> --output field-score.json
python3 tools/score_run.py trial.json --bag <run>/bag --launch-log launch.log --output sim-score.json
```

Bag reading needs a sourced ROS 2 workspace or the Python packages `mcap` and
`mcap-ros2-support`. Each score includes its measurement source. Stopped and
turning percentages share the observed motion time, including stops and
excluding long telemetry gaps. A field bag supplies estimated distance to home
and the mapped area. A coverage percentage also needs an independent reachable
floor reference in the same map frame (`--coverage-reference`). Unobserved
metrics appear as `null` with the required evidence listed under `unavailable`.

`final_distance_from_home_m` reports the last observed distance, including a
recording that ends mid-return. `home_error_m` requires a completed or failed
return and measures the endpoint of that leg. A later active mission supersedes
the earlier result. `drive_interventions` counts teleop or E-STOP episodes during
autonomy. `mission_interruptions` counts recorded requests that replace, pause
or cancel an active mission and have a corresponding status change. A scenario
runner can issue the same request as the Station. `interventions` sums both
counts when the recording provides both sources.

`observation.command_chain` follows the command through steering projection,
smoothing, the escape/terrain selector, the collision monitor and the drive.
For each stage, `moving_to_zero` counts comparable moving requests whose
observed outputs were all zero. Translation and rotation both count as motion.
The denominator is `comparable_moving`. Each input owns the outputs recorded
before the next input, up to 100 ms. Mixed outputs, possible recovery overrides
and windows with no fresh output are reported separately. `zero_sequences`
groups consecutive such requests, and `by_mission` separates the outbound
and return legs when a fresh mission status exists.

Topic totals include zero requests already emitted by Nav2. The controller
and behaviors share that publisher topic. A recovery command also appears on
the selected topic, so summing topic or stage counts would double-count it.
When the optional axis topic is absent, the score reports only the raw-to-smoothed
span. A missing stage has a `null` verdict. Legacy scenario reports without
trial timestamps use the bag interval recorded in `bag_window_ns`.

`zero_context` identifies nearby, recognized diagnostics. Each diagnostic
can match at most one explicit zero within 25 ms. An escape event or a controller
collision warning can identify a reported condition at that instant. Subsequent
zeros without a fresh report remain unattributed. A slowdown message alone
does not explain a full stop. Timestamp pairs are observational because
`Twist` has no sequence identifier. The recorder includes `/rosout` and the
optional behavior command to support this analysis.

`drive_writes` uses the most recent successful normal wheel-velocity write
sampled by the 5 Hz drive status. A write contributes once, within 250 ms of
its timestamp. The card reports whether the accepted input requested motion
and whether all wheel setpoints were zero. Fault retries, actual wheel motion
and full-rate bus traffic require different evidence. Older bags report a
`null` wheel-write count and retain available drive-status flags.

### Compare recorded vehicle and simulation runs

[run_report.py](../tools/run_report.py) reads the main MCAP segments in each
run folder and uses `run.json` for run identity and close status. It writes
one JSON per run and `summary.md` with run, goal and stop-cause tables.

```bash
uv run --offline tools/run_report.py logs/vehicle_runs --output logs/vehicle_report
uv run --offline tools/run_report.py path/to/rover-integration/logs --output logs/sim_report
```

You can also pass one run folder. The report keeps readable prefixes of
incomplete segments and flags the read errors. Archive discovery skips event
clips and standalone depth samples. Missing observations are `null` in JSON
and shown as a dash in the tables. Pass `--start-ns` and `--end-ns` to select
a half-open receipt-time window, for example to compare only the new data in
a cumulative capture. Simulation case folders can supply a nearby
`launch.log`, or an explicit `--launch-log` for one run. Log events must
overlap the bag window, and recorded diagnostic streams take precedence.

Mission states and targets come from `/rover/mission_status`. Each goal
reports its observed outcome, time from the first recorded target to a
recorded success, and the map-pose distance to the target at the last or
terminal status. Receipt delays and missing status messages can affect
those times. Heartbeat gaps are counted per goal and excluded from the
active-goal motion and command denominators after 1.5 s of silence.

Distance and mean speed integrate planar odometry speed across the
[scorecard's observed intervals](../tools/score_run.py). Active-goal stop
time requires both translation and rotation below the scorecard's still
thresholds. Integrated absolute odometry yaw rate per metre highlights
turning, and the ratio is omitted for travel under 5 cm. The report carries
the observed odometry seconds so a short observed interval remains visible.

Sensor rate is measured between the first and last recorded receipt for
each stream. The separate bag-wide rate includes time before and after
that stream was observed. Header age is bag receipt time minus the source
stamp, so future-dated SLAM transforms can have negative ages. The rates
for native and sampled depth images are separate. These timings measure
what reached the recorder and can differ from what reached a subscriber.

Command stages report exact zero samples and consecutive observed zero
time during goals. Command gaps over 250 ms break the duration estimate.
Collision monitor actions and source rejections come from its recorded
`/rosout` messages. Parked roll, pitch and yaw summarize estimator still
holds of at least two seconds by face. Battery readings use the first and
last fresh Pico cell voltages. CPU summaries use available platform
busy percentages per core.

#### Align vehicle runs on a mission goal

[run_compare.py](../tools/run_compare.py) takes two or more run folders with
main MCAP bags and archived `config/rover.yaml`. It reuses `run_report`,
`stop_causes` and `replay_gates` and writes a side-by-side Markdown table,
per-run JSON, aligned time plots and pose tracks:

```bash
uv run tools/run_compare.py logs/vehicle_runs/<run1> logs/vehicle_runs/<run2> --output logs/comparison
```

Time zero is the first GOTO, or the first observed goal when no GOTO exists.
The table covers that mission until its state changes, including temporary
reobservation targets. The plots retain the whole recording on a common time
axis. Truncated bags contribute only their readable prefix. `journal.txt`
supplies navigation and monitor events within the bag's time span; duplicate
rosout copies are excluded. Behavior request headings and selector-chosen
escape headings are labelled separately.

Costmap counts use cell centres in front/left/right strips extending 1 m
from the archived drive footprint, excluding corners and the interior.
Merged grids cannot establish LiDAR-versus-depth attribution; separate
named layer grids are used only when recorded. Tyre candidates use archived
CAD cylinders and measured steering. A conservative unrestricted steering
sweep is also reported. Processed cloud overlaps use XY because heights can
be flattened; sampled depth is reconstructed in 3D with its CameraInfo and
recorded optical transform. Envelope overlap does not identify an object,
and zero overlaps in sampled depth do not establish an unobstructed view.
Missing transforms, calibration and steering are counted rather than filled.

#### Stop-cause attribution

`stop_causes` uses simulator ground-truth velocity when available and local
odometry otherwise. Its denominator is observed time below 0.02 m/s during
a known target, including turns in place and explicitly retained targets
during pauses. It skips motion gaps over 0.5 s and caps a mission heartbeat
at 1.5 s. The existing goal-stopped metric also requires low yaw speed.
The attribution assigns each bag-relative second the cause with the most
supporting low-speed time and gives it that second's observed low-speed
duration. Partial seconds keep their fractional duration. The JSON includes
candidate durations for mixed seconds, plus rotating time and overlapping
command and cap context. The Markdown table gives seconds and percent of
observed low-speed time per primary cause.

Arbitration and current command evidence take precedence over earlier
planner or controller failures. A monitor attribution requires a recorded
selected translation request followed within 100 ms by a zero or a
compatible scaled output below 0.02 m/s. When the startup log identifies
scan and depth as the only sources, a rejection within 25 ms of the output
can implicate the other source. This is a timing inference about monitor
returns. Physical clearance and false returns require independent evidence.
Humble's stale-source warning means that source was excluded from the
polygon calculation. A stale monitor stop requires a separately logged
invalid-source stop. [Humble monitor implementation](https://github.com/ros-navigation/navigation2/blob/humble/nav2_collision_monitor/src/collision_monitor_node.cpp)

Controller and planner diagnostics provide up to one second of local
context. When the shared Nav2 topic carries zero without a specific
diagnostic, its cause remains unresolved. The tool uses recovery lifecycle
events and requests, reported pauses and precise approach, wheel feedback
and drive status where present. A positive percentage speed cap can overlap
a stall without establishing that it reduced translation below 0.02 m/s.
`latency` marks symptoms such as a stale input or expired command.
`logic` marks an observed planning, recovery, approach, steering or limiting
decision. `mixed`, `geometry`, `operator` and `unresolved` preserve the
limits of what can be inferred about CPU, policy and physical obstacles.
[Open findings](08_plan.md#what-causes-the-stop-and-go-driving)

### Replay a reported shoe impact

Copy the complete run directory from storage, including `bag/`, `clips/` and
the recorded `config/`. The operator reported two events near 14:31:03 and
14:31:29 KST in the 2026-12-10 14:09:50 run. Inventory the copied recording
first, then replay one independently labelled stationary shoe per event.
These offline commands read the bag and save a report with the run scorecard.

```bash
run=logs/vehicle_runs/20261210-140950_boot
python3 tools/shoe_replay.py "$run" --inventory --output shoe-inventory.json
python3 tools/shoe_replay.py "$run" --event shoe-143103.json --output result-143103.json
python3 tools/shoe_replay.py "$run" --event shoe-143129.json --output result-143129.json
```

For the 14:09:50 run, the inventory includes an event template for each
reported second, its overlap with the odometry clock, and available depth
exposures. Check the clock alignment against the field record, save each
template under the filename above, and fill its independently measured ROI.
Use the exact copied directory name for `run` in the event JSON. Set
`target`, `provenance`, `frame` (`odom` on the vehicle), `center_xy_m`,
`size_xy_m`, `yaw_rad` and `z_bounds_m` from independent scene evidence.
Specify the approach window with `start_ns` and `end_ns` on the bag clock.
Use `impact_ns` only when the timestamp can be registered to that clock.
Annotate the shoe before contact, when its location was still fixed.

Native clips can establish the first *observed* return and confirmed obstacle
in the labelled volume. Reduced boot samples have a separate result because
intervening native exposures were discarded. A LiDAR beam passing above a low
shoe may supply no matching endpoint. The report distinguishes recorded travel
to a sustained stop from a braking-model estimate at a moving approach.
Gaps in odometry or a vehicle still moving at impact leave the measured
stopping distance unavailable. [Replay tool](../tools/shoe_replay.py) ·
[Historical event notes](d455_replay.md)

### Regression gates

[replay_gates.py](../tools/replay_gates.py) turns the recorded vehicle runs
into named pass/fail cases. It reuses `run_report.py` for goals, stop time,
command zeros and the `map -> odom` rate, then reads the mission status,
`/plan`, the Nav2 footprint, depth mark clouds, flip state and wheel states
in a second pass. All 29 archived runs take about 70 s on a laptop.

```bash
uv run --with mcap --with mcap-ros2-support --with numpy \
    python tools/replay_gates.py logs/vehicle_runs --output gates/
```

It writes one JSON per run, `gates.json` and `summary.md`, with one table
row per run followed by the gate verdicts. The exit status is 1 if any gate
fails. A truncated MCAP contributes its readable prefix and is marked
`partial`. The bars are constants at the top of the script, taken from the
[all-features release bar](08_plan.md#integrated-exploration-regression).

| Gate | Passes when one run shows |
|---|---|
| 0 never hit | every shoe case keeps the Nav2 footprint off the labelled shoe |
| 1 arrive | a GOTO reached, with little active time inside 0.15 m of the goal before DONE |
| 2 return home | a RETURN that reports home reached |
| 3 explore + return | EXPLORE followed by home reached |
| 4 flipped return | a face change, then wheel motion soon after the first goal, then home reached |

Gates 1–4 also need the stop-time bar in the same run. Runs without
goal-active time leave that bar unjudged.

Shoe cases report whether any `/plan` pose entered the shoe disc, the
minimum signed clearance between the shoe disc and the published footprint
in `map`, and the first depth mark (`/depth/low_marks`, `/depth/obstacles`,
`/depth/objects`) within 0.15 m of the disc, with its lead over the first
contact or closest approach. The shoe positions are not surveyed. The
operator placed the shoe about 1 m ahead of the rover, so the label sits
1.35 m from the pose before the first goal, toward that goal. The
around-shoe run's persistent low-mark cluster agrees with that placement.
The E2 run recorded no depth points at all, so its label rests on the
operator's report alone. Clearance therefore also carries the map pose
error. Flip cases report the time from the face change to the first encoder
wheel rate above the still threshold. That interval includes operator delay,
so the gate uses the time from the first active post-flip goal instead.

On the 2026-12-09 to 2026-12-12 vehicle runs, all five gates fail. E2
footprint overlapped the shoe label by 0.34 m and 23 of 149 plans crossed
it. The around-shoe run cleared it by about 1 cm after depth marked it.
D reached its GOTO and home but stayed stopped 77% of goal time. G never
moved a wheel after its flip. No run returned home after exploring.

## Video

The Orin Nano has no hardware H.264 encoder. `video_link` uses software x264
for Station playback on port 8001 and the fragmented MP4 recorder. NVIDIA's
`nvjpegenc` supplies JPEG images. [Orin Nano software encode](https://docs.nvidia.com/jetson/archives/r36.4.4/DeveloperGuide/SD/Multimedia/SoftwareEncodeInOrinNano.html)
· [NVIDIA JPEG encode](https://docs.nvidia.com/jetson/archives/r36.4/DeveloperGuide/SD/Multimedia/AcceleratedGstreamer.html#image-encode-examples-using-gst-launch-1-0)

The [vehicle video profile](../ros2_ws/src/rover_drive/config/rover.yaml) uses
640 × 360 at 8 fps and 0.9 Mbit/s, about 6.8 MB/min. RECORD on the Station saves the same stream to
`video_<HHMMSS>.mp4` in the current run folder (or `logs/video/` with no run
open) until STOP & SAVE. The MP4 is fragmented every second, so a power cut
loses at most the last second; frame timestamps are the encoder's, so the
file plays at real speed. When RECORD runs without a viewer, the target frame
rate halves at the same resolution. Opening a viewer restores the configured
rate. The RGB subscriber and pixel processing are demand driven. With a viewer
or RECORD active, the callback takes serialized RGB at the camera cadence and
deserializes only frames due for the encoder.

## Clock

Bag receipt timestamps use the recording host's system clock. For comparisons
with external video, pose or event logs, verify the clocks or measure their
offset using a shared marker. See [03 Setup](03_setup.md#clock).

## Storage

Runs stay on the Jetson's NVMe and are copied off after a session. They are
not committed to Git (`runs/`, `bags/` and `logs/` are ignored). Selected runs
that matter for development get a short note in the manifest saying what
they show and with which commit.
