# Ramp comparison · 17 December 2026

These four intervals are the corrected field comparison. The two segments
in the 07:39 external video were successive attempts on the same tall-lug
wheels. The 07:39 interval below is the retry. The 08:30 observation is a
separate first ascent on the tall-lug design.

| Start (KST) | Tread | Net planar odometry at 8 s | Estimated body pitch at 8 s |
|---|---|---:|---:|
| 06:57 | Straight, 4 mm × 50 | 0.564 m | −28.7° |
| 07:39 | Tall, 8 mm × 28 | 0.550 m | −36.4° |
| 07:58 | Shaped, 4 mm × 50 | 0.626 m | −32.7° |
| 08:30 | Tall, 8 mm × 28 | 0.555 m | −33.9° |

The forward command defines elapsed time zero. The traces retain pauses.
Planar net displacement comes from local odometry and pitch comes from
the body attitude estimate. External video timing was estimated from
motion because the camera and rover had no common clock. The starts and
conditions varied, so this comparison cannot rank tread designs by
traction or independently establish distance travelled.

![Net planar odometry and body pitch for the four recorded ramp intervals](ramp-comparison.png)

- [Comparison traces](design_traces.csv) in metres and degrees.
- [Run windows and estimated alignment](design_sync.json). The comparison
  arrays select zero-based positions from the recorded runs.
- [Alignment and image-motion checks](sync_checks.json). Image displacement
  is in pixels at the logged image size.
