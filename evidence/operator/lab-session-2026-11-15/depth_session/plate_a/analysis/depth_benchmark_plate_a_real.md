# Depth benchmark on the specimen

`tools/depth_benchmark.py`, label: **saved real frames**. Height-map cell 0.25 mm, bursts of 8, matcher window - px.

## Real captures

| Strategy | pose | cell mm | surface RMSE mm | main: cross-sections with data | main: depth ratio | main: depth >= 70 % | main: detected length | branch: detected | false groove mm² |
|---|---|---|---|---|---|---|---|---|---|
| /home/boosterk1/Projects/rebot_crack_vision/data/depth_session/plate_a/h30/burst | fiducials | 1.35 | 0.6313 | 1.0 | 0.071 | 0.0 | 0.2075 | 0.0 | 216.88 |
| /home/boosterk1/Projects/rebot_crack_vision/data/depth_session/plate_a/h25/burst | fiducials | 1.15 | 0.5543 | 1.0 | 0.088 | 0.0 | 0.3899 | 0.0 | 247.31 |
| all 2 registered runs fused | fiducials | - | 0.553 | 1.0 | 0.166 | 0.0 | 0.2704 | 0.0 | 178.69 |

