# Point clouds: one plane against a local surface

## Saved real frames (paper print on a desk mat; candidates within 5 mm of the dominant plane)

| Frame | Frames | Distance m | Tilt deg | Plane inliers | Residual rms mm: one plane | local surface | noise model mm | measured roughness mm | False groove px: one plane | local surface, model noise only | local surface |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 2026-10-30 stop_00 | 1 | 0.263 | 20.24 | 0.4016 | 1.4012 | 1.4758 | 0.4156 | 1.2572 | 1585 | 14841 | 779 |
| 2026-10-30 stop_01 | 1 | 0.2898 | 18.35 | 0.2926 | 1.4119 | 1.3151 | 0.5046 | 1.306 | 0 | 9235 | 28 |
| 2026-10-30 stop_02 | 1 | 0.4959 | 19.18 | 0.3434 | 1.1746 | 1.1437 | 1.4775 | 1.054 | 0 | 3022 | 0 |
| 2026-10-30 stop_03 | 1 | 0.5577 | 20.25 | 0.3419 | 0.9143 | 0.9853 | 1.8687 | 0.5477 | 0 | 2676 | 0 |

## Synthetic, one depth frame (simulated chip depth, 5 px window)

| Frame | Deep crack px with depth | Found: one plane | local surface | Depth ratio: one plane | local surface | Plain surface called groove: one plane | local surface |
|---|---|---|---|---|---|---|---|
| sweep_d10_t00_r000_LA | 0.3833 | 0.3513 | 0.3513 | 0.985 | 0.982 | 0.00076 | 0.0 |
| sweep_d10_t15_r000_LA | 0.4479 | 0.4049 | 0.4127 | 0.953 | 0.982 | 0.0 | 0.0 |
| sweep_d15_t00_r000_LA | 0.5471 | 0.0 | 0.4568 | -1.959 | 0.953 | 0.0 | 0.0 |
| sweep_d15_t15_r000_LA | 0.5019 | 0.0 | 0.4227 | -2.609 | 0.937 | 0.0 | 0.0 |
| sweep_d20_t00_r000_LA | 0.6765 | 0.0 | 0.5015 | -1.961 | 0.925 | 0.0 | 0.0 |
| sweep_d20_t15_r000_LA | 0.6247 | 0.0 | 0.4582 | -2.1 | 0.913 | 0.0 | 0.0 |
| sweep_d30_t00_r000_LA | 0.7073 | 0.0 | 0.3292 | -2.203 | 0.741 | 0.0 | 0.0 |
| sweep_d30_t15_r000_LA | 0.6744 | 0.0 | 0.2948 | -2.168 | 0.675 | 0.0 | 0.0 |
