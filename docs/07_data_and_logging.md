# Data and logging

## One run, one folder

`run_recorder` (rover_drive) writes every run to the Jetson SSD:

```text
~/rover-capstone/logs/runs/<YYYYMMDD-HHMMSS>_<name>/
  run.json        name, start/stop time and duration, recorded topics
  config/         rover.yaml, estimation.yaml, lidar.yaml as they were in force
  bag/            rosbag2, MCAP storage
  recorder.log    ros2 bag's own output
  video_*.mp4     camera recordings made during this run
```

A run starts when the runtime starts (`..._boot`) and on every Station
NEW RUN, which closes the previous run first and uses the RUN name box as
`<name>`. STOP LOG closes the run; nothing is logged until the next NEW RUN.
`ros2 bag info <run>/bag` lists what is inside.

One `rosbag2` recording holds every topic with a shared clock, so replay and
estimator testing use the same data the robot saw. Recorded now: IMU,
magnetometer, wheel states, `/odometry/local`, `/tf`, `/tf_static`, `/scan`,
drive commands, E-STOP, flip state and every `/rover/*_status` topic plus
`/rover/battery`; with autonomy running also `/map`, `/plan`, mission
commands and status, and every `/rover/decision`; in simulation also the
truth topics `/sim/ground_truth`, `/sim/status` and `/sim/world`
(simulation runs go to `logs/sim_runs/`, scenario reports to
`logs/sim_results/`, [09](09_simulation.md)). The depth layer's outputs
(`/depth/obstacles`, `/depth/floor`) and the camera calibration are always in
the bag; the bag uses MCAP with zstd chunk compression (`zstd_fast`).

To diagnose a stall, align `/cmd_vel_nav` (controller or behaviour),
`/cmd_vel_smoothed`, `/cmd_vel/autonomy_selected` (normal or recovery), and
`/cmd_vel/nav` (after collision monitoring) by bag time. Compare the last
two with `/rover/escape_event`, the command source in `/rover/drive_status`
and measured `/rover/wheel_states`. Treat a silent topic as missing evidence,
and distinguish requested speed from measured chassis motion. Older bags can
lack the intermediate command topics.

Raw D455 depth images (640×480, 16-bit, 30 Hz, about 1 GB per minute) are
recorded only in a **depth run**: Station NEW RUN with "depth" in the name
(for example `floor_depth`), or `{"action": "new_run", "name": ..., "depth":
true}`. Keep a depth run to a minute or two of the scene you want to replay
offline; recording depth through a whole evening on 2026-12-09 filled 45 GB.
Raw colour images are never in the bag (1280×800 RGB is about 90 MB/s); the
colour camera is kept as video. Measured 2026-12-09 with the rover still and
no depth: about 0.25 MB/s uncompressed (11 s, 4,326 messages, 2.8 MB).

### Scout data

The capstone bag records `/scout/status`, `/scout/result` and `/scout/raw`
when the [V22 bridge](01_architecture.md#v22-scout-transport) is running.
NEW RUN rotates the bag and STOP LOG ends capture without disconnecting
the device. Raw capture is stored in the bag, with no independent file
writer on the control path. Control and keepalive requests are excluded.

Each raw JSON record contains the device ID, session, Jetson receipt
times, queue drop count and verified decoded board frame before model
processing. The board sequence and board clock are local to the device.
For `v22-exec/2` the frame carries current sensor readings and onboard
estimates. There is no continuous IMU sample block. Monitor the boot ID
across reconnects. The board keeps up to four jumps in RAM until reboot
or a new calibration. The legacy `v22-exec/1` IMU rows contain the board
microsecond tick, idle flag, acceleration in g and angular velocity in
degrees per second, each in XYZ order. The field long-run recorder
[does not subscribe to these topics](03_setup.md#scout-in-the-existing-station).
Use session boundaries, sequence gaps, `imu_gap` and queue drops when
checking continuity. A live connection does not prove that a run recorded
every sample.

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

## Video

The Orin Nano has no hardware video encoder. `video_link` encodes the D455
colour image (1280×800) to H.264 in software, about 25 fps at 3.5 Mbit/s,
for the Station on port 8001. RECORD on the Station saves the same stream to
`video_<HHMMSS>.mp4` in the current run folder (or `logs/video/` with no run
open) until STOP & SAVE. The MP4 is fragmented every second, so a power cut
loses at most the last second; frame timestamps are the encoder's, so the
file plays at real speed. Recording keeps encoding on with no Station
watching, and closing the browser does not stop it.

## Clock

All timestamps come from the Jetson clock. A run whose manifest says the
clock was not synchronised can still be replayed, but its wall-clock times
must not be matched to other devices. See [03 Setup](03_setup.md#clock).

## Storage

Runs stay on the Jetson's NVMe and are copied off after a session. They are
not committed to Git (`runs/`, `bags/` and `logs/` are ignored). Selected runs
that matter for development get a short note in the manifest saying what
they show and with which commit.
