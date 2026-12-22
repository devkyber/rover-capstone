# Architecture

## Goals that shape it

1. **Keep working through a flip.** The chassis is symmetric. After a roll
   or pitch over it keeps the same map, position and goal and drives on.
2. **The wheels always run.** On a side, on a slope or mid-tumble, the
   wheels keep taking commands. Flip state changes signs and frames only.
3. **Fuse every sensor available.** Each source is a gated update to one
   estimator, so losing one degrades accuracy instead of stopping the rover.
4. **Autonomy is extensible.** The baseline is simple, but the interfaces
   leave room for terrain judgement, Scout images and decisions about whether
   to go.

## Layers

Each layer depends only on the ones below it. Layer 0 runs with nothing above
it, so manual driving always works.

```mermaid
flowchart BT
    L0["Layer 0 · Drive and safety<br/>dynamixel_driver, swerve_controller, pico_battery, teleop mux"]
    L1["Layer 1 · Estimation<br/>rover_imu, rover_estimation (ESKF + flip), SLAM"]
    L2["Layer 2 · Navigation<br/>Nav2: costmaps, planner, controller"]
    L3["Layer 3 · World model<br/>layered map: geometry, terrain, semantics, Scout observations"]
    L4["Layer 4 · Mission and decision<br/>behaviour tree + pluggable assessors"]
    L0 --> L1 --> L2 --> L3 --> L4
```

| Layer | Owns | Must not |
|---|---|---|
| 0 Drive and safety | Dynamixel bus, swerve command mapping, command priority, battery reading | Depend on estimation or anything above |
| 1 Estimation | Attitude, velocity, local pose (`odom`), flip state, global pose (`map`) | Command the wheels |
| 2 Navigation | Path to a goal around known obstacles | Decide whether a goal is worth reaching |
| 3 World model | What is where, and how passable it looks | Plan paths |
| 4 Mission | Which goal, go/no-go, recovery after a flip | Talk to hardware directly |

## Nodes and topics (baseline)

```mermaid
flowchart LR
    subgraph Jetson
      DXL["dynamixel_driver"] -- "/rover/wheel_states" --> EST
      MPU["rover_imu"] -- "/imu/mpu/data_raw, /imu/mpu/mag" --> EST
      RS["realsense2_camera"] -- "/camera/imu, color, depth" --> EST
      RS -- "color" --> VO["visual odometry"]
      LID["rover_lidar"] -- "/scan" --> SLAM["slam_toolbox"]
      VO -- "/vo/odom" --> EST
      EST["rover_estimation<br/>ESKF + flip"] -- "/odometry/local, TF odom→base_link→chassis_link" --> SLAM
      EST -- "/rover/flip_state" --> SW
      SLAM -- "TF map→odom, /map" --> NAV["Nav2"]
      NAV -- "/cmd_vel/nav" --> MUX["cmd mux"]
      MUX -- "/cmd_vel" --> SW["swerve_controller"]
      SW -- "/rover/wheel_commands" --> DXL
      PICO["pico_battery"] -- "/battery" --> BR
      SCOUT["scout_bridge"] -- "raw records, /scout/*" --> BAG["rosbag2 recorder"]
      BR <-->|"Scout commands, status and results"| SCOUT
      BR["station_link (WebSocket :8000)"]
    end
    Station["Laptop Station (browser)"] <-- "WebSocket" --> BR
    BR -- "/cmd_vel/teleop" --> MUX
```

Topic names are the intended contract; each driver node documents its own
parameters when it is written. `cmd mux` gives teleop priority over Nav2 so an
operator can always take over.

What exists now (2026-12-09): the cmd mux and swerve controller live inside
`drive_node` (`/cmd_vel/teleop` wins for 1 s over `/cmd_vel/nav`); the
D455 IMU and visual odometry are not used. The V22 bridge was added later.
Layers 2–4 are `rover_autonomy` (slam_toolbox, Nav2 and `mission_node`,
[06](06_autonomy.md)). `rover_sim` replaces the servos and sensors with
models so the same nodes run without the vehicle ([09](09_simulation.md)).

## V22 Scout transport

[Station relay](../ros2_ws/src/rover_drive/rover_drive/station_scout.py)
and [bridge](../ros2_ws/src/rover_scout/rover_scout/bridge.py) communicate
locally using volatile JSON `std_msgs/String` messages. The relay never imports
the device client. The vehicle launch tolerates an absent bridge. The simulator
launch does not start it.

| Direction | Contract |
|---|---|
| Browser to relay | Existing `/control` WebSocket, `type=jumper`, `api=v22`, target, session, increasing request ID, action and echoed bridge timestamp |
| Relay to bridge | `/scout/command` carries press, KEEP and END in order with a server-assigned socket ID. The same request ID identifies a hold until release. |
| Bridge to relay | `/scout/status` feeds `telemetry.jumper.scouts`. `/scout/result` becomes `jumper_result` for the original socket identity and request. |
| Bridge to board | One authenticated V22X1 TCP worker per Scout. Only the bridge owns the socket. It polls without a browser and sends keepalives only for active output. |

The bridge consumes the rover E-STOP and fresh drive status. New positive
control requires fresh input from the owning socket. The echoed monotonic
timestamp limits how long delayed traffic can extend a hold. A blocked
viewer has its own writer and only one pending telemetry sample. The
bridge records full [Scout data](07_data_and_logging.md#scout-data)
separately from browser summaries. See [connection limits](03_setup.md#v22-scout).

## Frame tree

```text
map ─(slam_toolbox)→ odom ─(rover_estimation)→ base_link ─(flip)→ chassis_link ─(static)→ laser, camera_link, imu_mpu, ...
```

- `chassis_link` is fixed to the body. All sensor mounts are static
  transforms from it, measured once from CAD.
- `base_link` is the upright frame planners and operators use. Upright it
  equals `chassis_link`. Inverted, `base_link ← chassis_link` is a 180°
  rotation about the flip axis, published by `rover_estimation` from the
  flip state.
- Because the sensors hang off `chassis_link`, a flip automatically
  mirrors the LiDAR scan and the camera into the right place for SLAM and
  Nav2. No driver needs to know about the flip.

Details and the sign table are in [04 Kinematics and flip](04_kinematics_and_flip.md).

## Where things run

| Machine | Runs |
|---|---|
| Jetson Orin Nano Super | Every ROS node, the bag recorder, the web bridge. ROS DDS traffic stays on the Jetson. |
| Laptop | Station page in a browser, talking WebSocket to the bridge. Optional RViz for development. |
| Pico 2 on the PDB | Battery measurement only (INA226), reported over USB serial. |
| Scout ESP32 boards | Their own firmware; the Jetson connects over the LAN and records raw data. |

Keeping DDS on the Jetson avoids Wi-Fi multicast and discovery problems; the
laptop needs no ROS install for normal driving.
