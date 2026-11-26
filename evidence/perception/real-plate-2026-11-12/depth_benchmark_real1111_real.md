# Depth benchmark on the specimen

`tools/depth_benchmark.py`, label: **saved real frames**. Height-map cell 0.25 mm, bursts of 8, matcher window - px.

## Real captures

| Strategy | pose | cell mm | surface RMSE mm | main: cross-sections with data | main: depth ratio | main: depth >= 70 % | main: detected length | branch: detected | false groove mm² |
|---|---|---|---|---|---|---|---|---|---|
| scan_print02/run_001 | fiducials | 1.15 | 0.6229 | 1.0 | 0.064 | 0.0 | 0.0 | 0.0 | 68.77 |
| scan_spec02/run_001 | fiducials | 0.65 | 0.2192 | 1.0 | 0.106 | 0.0 | 0.2484 | 0.18 | 4.23 |
| scan_spec03/run_001 | fiducials | 0.9 | 0.2906 | 1.0 | 0.104 | 0.0 | 0.2264 | 0.0 | 26.73 |
| scan_spec04/run_001 | fiducials | 0.9 | 0.3165 | 1.0 | 0.102 | 0.0 | 0.1667 | 0.0 | 79.38 |
| stop_spec01_0/run_001 | fiducials | 1.1 | 0.8055 | 1.0 | 0.064 | 0.0 | 0.0 | 0.0 | 179.08 |
| stop_spec02_0/run_001 | fiducials | 1.1 | 0.8625 | 1.0 | 0.049 | 0.0 | 0.0 | 0.0 | 199.65 |
| stop_spec03_0/run_001 | fiducials | 1.1 | 0.6871 | 1.0 | 0.047 | 0.0 | 0.0 | 0.0 | 30.25 |
| stop_spec03_1/run_001 | fiducials | 1.1 | 0.5105 | 1.0 | 0.063 | 0.0 | 0.1384 | 0.0 | 26.62 |
| stop_spec03_2/run_001 | fiducials | 1.1 | 0.7795 | 1.0 | 0.068 | 0.0126 | 0.2044 | 0.0 | 134.31 |
| stop_spec04_0/run_001 | fiducials | 1.1 | 0.6573 | 1.0 | 0.054 | 0.0 | 0.0849 | 0.0 | 42.35 |
| stop_spec04_1/run_001 | fiducials | 1.1 | 0.4936 | 1.0 | 0.062 | 0.0 | 0.1195 | 0.0 | 45.98 |
| stop_spec04_2/run_001 | fiducials | 1.1 | 0.8713 | 1.0 | 0.076 | 0.0 | 0.3019 | 0.0 | 158.51 |
| all 12 registered runs fused | fiducials | - | 0.3653 | 1.0 | 0.159 | 0.0283 | 0.2013 | 0.0 | 438.92 |

