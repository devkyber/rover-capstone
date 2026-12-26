# Indoor navigation trials

The four-wheel rover used wheel encoders, an IMU and 2D LiDAR to estimate motion. The navigation stack updated the occupancy grid as the rover moved. Depth observations helped the controller select a path around nearby obstacles.

## Corridor and lobby

| Route | Travel | Autonomous travel | Maximum displacement | Final mapped free space |
| --- | ---: | ---: | ---: | ---: |
| Corridor | 57.34 m | 57.34 m (100%) | 21.04 m | 137.2 m² |
| Corridor and lobby | 91.37 m | 90.00 m (98.5%) | 36.22 m | 502.8 m² |

These are the two trials that reached farthest from their starting points. Each used a fresh map. The analysis spans the first exploration command through the end of the last exploration segment, including stops.

**Travel** integrates estimated planar speed while wheel motion was commanded, capped at 0.175 m/s for the analysis. Autonomous travel counts the portions under navigation control. **Displacement** is the straight-line distance from the start. **Free space** counts cells classified as free in the final map at 0.05 m per side. A turn into the lobby exposed a larger area to the sensors.

[Download the two trial summaries](navigation.csv)

## Return through obstacles

Three completed returns on the indoor column course ended 6.10, 5.54 and 4.41 cm from the start in map coordinates. The position tolerance was 8 cm, with no final heading constraint. These are on-board estimates for selected completed returns. An independent survey would be needed to quantify absolute positioning accuracy.

[Compare the three return paths and times](returns.csv) · [Sensor fusion](../../05_estimation.md) · [Exploration and planning](../../06_autonomy.md)

## Reproduction and scope

The trial summaries correspond to Tables 14 and 15 of the team report. The private archive retains the five original drive recordings and analysis inputs. The [field snapshots](../../11_handoff.md) identify the software variants used during testing. The [ramp comparison](../ramp-2026-12-17/README.md) covers a separate terrain experiment.
