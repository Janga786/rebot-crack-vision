Gripper error (FK of measured - FK of reference joints, mm), per run. P1: the trace window; P2 / P3 / PE: the legs of the path; D: the whole trajectory. Encoders only (joint tracking, not calibration).

### Placement check

| # | Case | Path | FF | Slow | Gripper error rms / max (mm) | Height rms (mm) | J2 / J3 rms (mrad) | Window (s) | Note |
|---|---|---|---|---|---|---|---|---|---|
| 0 | `tr20_000_p1_fric_s2_check` | P1 | fric | 2 | 1.80 / 4.13 | 1.34 | 6.9 / 4.1 | trace 18.5 |  |

### Reference runs (C1 on P1, slow 2)

| # | Case | Path | FF | Slow | Gripper error rms / max (mm) | Height rms (mm) | J2 / J3 rms (mrad) | Window (s) | Note |
|---|---|---|---|---|---|---|---|---|---|
| 1 | `tr20_001_p1_fric_s2_ref` | P1 | fric | 2 | 2.21 / 4.34 | 1.33 | 6.0 / 4.4 | trace 19.9 |  |
| 17 | `tr20_017_p1_fric_s2_ref` | P1 | fric | 2 | 2.59 / 5.35 | 1.21 | 5.3 / 5.7 | trace 20.0 |  |
| 33 | `tr20_033_p1_fric_s2_ref` | P1 | fric | 2 | 1.80 / 3.74 | 0.82 | 4.5 / 4.9 | trace 21.3 |  |
| 49 | `tr20_049_p1_fric_s2_ref` | P1 | fric | 2 | 1.81 / 3.33 | 0.97 | 4.5 / 4.3 | trace 21.1 |  |
| 65 | `tr20_065_p1_fric_s2_ref` | P1 | fric | 2 | 2.37 / 4.56 | 1.28 | 4.8 / 4.4 | trace 20.5 |  |
| 81 | `tr20_081_p1_fric_s2_ref` | P1 | fric | 2 | - | - | - | - | not run |
| 86 | `tr20_086_p1_fric_s2_ref` | P1 | fric | 2 | - | - | - | - | not run |

| Path | FF | Slow | Runs | rms: mean | sd | min | max | max: mean | sd | min | max |
|---|---|---|---|---|---|---|---|---|---|---|---|
| P1 | fric | 2 | 5 | 2.15 | 0.35 | 1.80 | 2.59 | 4.26 | 0.78 | 3.33 | 5.35 |

(sd = sample standard deviation over the runs of that row; mm.)

### Block A: repeatability (C1, slow 2)

| # | Case | Path | FF | Slow | Gripper error rms / max (mm) | Height rms (mm) | J2 / J3 rms (mrad) | Window (s) | Note |
|---|---|---|---|---|---|---|---|---|---|
| 3383 | `tr20_002_p3_fric_s2` | P3 | fric | 2 | 2.55 / 5.74 | 1.43 | 5.8 / 5.8 | legs 16.9 |  |
| 6669 | `tr20_003_p2_fric_s2` | P2 | fric | 2 | 2.59 / 5.91 | 1.61 | 4.5 / 5.0 | legs 33.4 |  |
| 6660 | `tr20_004_p2_fric_s2` | P2 | fric | 2 | 2.40 / 5.61 | 1.49 | 4.5 / 4.7 | legs 33.4 |  |
| 3377 | `tr20_005_p3_fric_s2` | P3 | fric | 2 | 2.93 / 5.29 | 1.71 | 4.1 / 6.3 | legs 16.9 |  |
| 6656 | `tr20_006_p2_fric_s2` | P2 | fric | 2 | 2.22 / 5.23 | 1.31 | 4.2 / 4.5 | legs 33.4 |  |
| 3378 | `tr20_007_p3_fric_s2` | P3 | fric | 2 | 2.86 / 5.19 | 1.67 | 4.1 / 6.2 | legs 16.9 |  |
| 3382 | `tr20_008_p3_fric_s2` | P3 | fric | 2 | 2.14 / 5.16 | 1.24 | 3.9 / 4.3 | legs 16.9 |  |
| 6671 | `tr20_009_p2_fric_s2` | P2 | fric | 2 | 2.40 / 5.46 | 1.45 | 4.3 / 4.9 | legs 33.4 |  |
| 3377 | `tr20_010_p3_fric_s2` | P3 | fric | 2 | 2.28 / 5.28 | 1.37 | 3.9 / 4.5 | legs 16.9 |  |
| 6647 | `tr20_011_p2_fric_s2` | P2 | fric | 2 | 2.24 / 5.21 | 1.29 | 4.1 / 4.7 | legs 33.4 |  |
| 12 | `tr20_012_p1_fric_s2` | P1 | fric | 2 | 2.19 / 4.63 | 1.23 | 4.8 / 4.8 | trace 20.8 |  |
| 3376 | `tr20_013_p3_fric_s2` | P3 | fric | 2 | 2.29 / 5.17 | 1.32 | 3.5 / 4.5 | legs 16.9 |  |
| 14 | `tr20_014_p1_fric_s2` | P1 | fric | 2 | 1.87 / 3.80 | 1.10 | 4.7 / 3.8 | trace 19.6 |  |
| 15 | `tr20_015_p1_fric_s2` | P1 | fric | 2 | - | - | - | - | trace refused (30 s check) |
| 3378 | `tr20_016_p3_fric_s2` | P3 | fric | 2 | 2.85 / 5.24 | 1.64 | 3.8 / 6.2 | legs 16.9 |  |
| 3382 | `tr20_018_p3_fric_s2` | P3 | fric | 2 | 2.15 / 5.03 | 1.21 | 3.9 / 4.3 | legs 16.9 |  |
| 6654 | `tr20_019_p2_fric_s2` | P2 | fric | 2 | 2.32 / 5.70 | 1.40 | 4.0 / 4.7 | legs 33.4 |  |
| 6660 | `tr20_020_p2_fric_s2` | P2 | fric | 2 | 2.47 / 5.41 | 1.47 | 4.3 / 5.1 | legs 33.4 |  |
| 21 | `tr20_021_p1_fric_s2` | P1 | fric | 2 | 2.14 / 4.65 | 1.12 | 4.0 / 4.7 | trace 20.6 |  |
| 22 | `tr20_022_p1_fric_s2` | P1 | fric | 2 | 2.16 / 4.53 | 1.11 | 3.4 / 4.7 | trace 21.1 |  |
| 6663 | `tr20_023_p2_fric_s2` | P2 | fric | 2 | 2.29 / 5.46 | 1.33 | 4.1 / 4.8 | legs 33.4 |  |
| 6670 | `tr20_024_p2_fric_s2` | P2 | fric | 2 | 2.20 / 5.48 | 1.30 | 4.2 / 4.6 | legs 33.4 |  |
| 25 | `tr20_025_p1_fric_s2` | P1 | fric | 2 | 2.00 / 3.58 | 1.26 | 5.4 / 4.2 | trace 20.8 |  |
| 6647 | `tr20_026_p2_fric_s2` | P2 | fric | 2 | 2.34 / 5.01 | 1.39 | 4.0 / 4.7 | legs 33.4 |  |
| 27 | `tr20_027_p1_fric_s2` | P1 | fric | 2 | 1.47 / 3.32 | 0.81 | 4.1 / 3.7 | trace 21.0 |  |
| 28 | `tr20_028_p1_fric_s2` | P1 | fric | 2 | 2.61 / 4.31 | 1.73 | 6.4 / 4.7 | trace 18.8 |  |
| 3380 | `tr20_029_p3_fric_s2` | P3 | fric | 2 | 2.07 / 5.00 | 1.19 | 3.8 / 4.2 | legs 16.9 |  |
| 30 | `tr20_030_p1_fric_s2` | P1 | fric | 2 | 1.93 / 3.83 | 1.12 | 4.5 / 4.1 | trace 20.9 |  |
| 3374 | `tr20_031_p3_fric_s2` | P3 | fric | 2 | 2.98 / 5.19 | 1.79 | 3.8 / 6.3 | legs 16.9 |  |
| 32 | `tr20_032_p1_fric_s2` | P1 | fric | 2 | 1.97 / 3.75 | 1.12 | 4.6 / 4.6 | trace 21.2 |  |

| Path | FF | Slow | Runs | rms: mean | sd | min | max | max: mean | sd | min | max |
|---|---|---|---|---|---|---|---|---|---|---|---|
| P1 | fric | 2 | 9 | 2.04 | 0.31 | 1.47 | 2.61 | 4.04 | 0.50 | 3.32 | 4.65 |
| P2 | fric | 2 | 10 | 2.35 | 0.12 | 2.20 | 2.59 | 5.45 | 0.26 | 5.01 | 5.91 |
| P3 | fric | 2 | 10 | 2.51 | 0.36 | 2.07 | 2.98 | 5.23 | 0.20 | 5.00 | 5.74 |

(sd = sample standard deviation over the runs of that row; mm.)

### Block B: other feed-forward laws (slow 2)

| # | Case | Path | FF | Slow | Gripper error rms / max (mm) | Height rms (mm) | J2 / J3 rms (mrad) | Window (s) | Note |
|---|---|---|---|---|---|---|---|---|---|
| 6664 | `tr20_034_p2_obs_s2` | P2 | obs | 2 | 1.68 / 4.82 | 1.08 | 4.0 / 3.8 | legs 33.4 |  |
| 35 | `tr20_035_p1_obs_s2` | P1 | obs | 2 | 1.85 / 4.18 | 1.39 | 4.3 / 3.6 | trace 21.2 |  |
| 36 | `tr20_036_p1_ff0_s2` | P1 | ff0 | 2 | 4.52 / 7.63 | 3.92 | 17.7 / 7.4 | trace 19.0 |  |
| 37 | `tr20_037_p1_ff0_s2` | P1 | ff0 | 2 | 4.93 / 9.56 | 4.30 | 17.3 / 6.9 | trace 19.6 |  |
| 6661 | `tr20_038_p2_obs_s2` | P2 | obs | 2 | 1.71 / 5.16 | 1.07 | 3.8 / 4.0 | legs 33.4 |  |
| 3387 | `tr20_039_p3_obs_s2` | P3 | obs | 2 | 1.85 / 4.96 | 0.99 | 4.5 / 4.7 | legs 16.9 |  |
| 6645 | `tr20_040_p2_ff0_s2` | P2 | ff0 | 2 | 4.13 / 8.47 | 3.51 | 14.7 / 6.0 | legs 33.4 |  |
| 41 | `tr20_041_p1_obs_s2` | P1 | obs | 2 | 2.20 / 5.09 | 1.55 | 3.8 / 4.3 | trace 21.3 |  |
| 3381 | `tr20_042_p3_obs_s2` | P3 | obs | 2 | 1.78 / 5.10 | 1.19 | 4.5 / 3.6 | legs 16.9 |  |
| 6673 | `tr20_043_p2_obs_s2` | P2 | obs | 2 | 1.71 / 5.42 | 1.16 | 3.9 / 3.7 | legs 33.4 |  |
| 3378 | `tr20_044_p3_obs_s2` | P3 | obs | 2 | 1.63 / 4.78 | 0.95 | 3.9 / 3.9 | legs 16.9 |  |
| 3371 | `tr20_045_p3_ff0_s2` | P3 | ff0 | 2 | 4.42 / 7.14 | 3.68 | 18.1 / 7.8 | legs 16.9 |  |
| 46 | `tr20_046_p1_ff0_s2` | P1 | ff0 | 2 | 5.00 / 9.97 | 4.24 | 16.9 / 6.9 | trace 16.8 |  |
| 3382 | `tr20_047_p3_ff0_s2` | P3 | ff0 | 2 | 4.27 / 7.05 | 3.58 | 18.0 / 7.7 | legs 16.9 |  |
| 48 | `tr20_048_p1_obs_s2` | P1 | obs | 2 | 1.97 / 4.85 | 1.32 | 3.7 / 4.5 | trace 21.6 |  |
| 6660 | `tr20_050_p2_ff0_s2` | P2 | ff0 | 2 | 3.98 / 7.85 | 3.44 | 14.7 / 5.8 | legs 33.4 |  |
| 6669 | `tr20_051_p2_ff0_s2` | P2 | ff0 | 2 | 3.87 / 8.10 | 3.34 | 14.6 / 5.9 | legs 33.4 |  |
| 3376 | `tr20_052_p3_ff0_s2` | P3 | ff0 | 2 | 4.19 / 7.10 | 3.49 | 17.8 / 7.9 | legs 16.9 |  |

| Path | FF | Slow | Runs | rms: mean | sd | min | max | max: mean | sd | min | max |
|---|---|---|---|---|---|---|---|---|---|---|---|
| P1 | ff0 | 2 | 3 | 4.82 | 0.26 | 4.52 | 5.00 | 9.06 | 1.25 | 7.63 | 9.97 |
| P1 | obs | 2 | 3 | 2.01 | 0.18 | 1.85 | 2.20 | 4.71 | 0.47 | 4.18 | 5.09 |
| P2 | ff0 | 2 | 3 | 3.99 | 0.13 | 3.87 | 4.13 | 8.14 | 0.31 | 7.85 | 8.47 |
| P2 | obs | 2 | 3 | 1.70 | 0.02 | 1.68 | 1.71 | 5.13 | 0.30 | 4.82 | 5.42 |
| P3 | ff0 | 2 | 3 | 4.29 | 0.12 | 4.19 | 4.42 | 7.10 | 0.04 | 7.05 | 7.14 |
| P3 | obs | 2 | 3 | 1.75 | 0.11 | 1.63 | 1.85 | 4.95 | 0.16 | 4.78 | 5.10 |

(sd = sample standard deviation over the runs of that row; mm.)

### Block C: speed (C1)

| # | Case | Path | FF | Slow | Gripper error rms / max (mm) | Height rms (mm) | J2 / J3 rms (mrad) | Window (s) | Note |
|---|---|---|---|---|---|---|---|---|---|
| 53 | `tr20_053_p1_fric_s3` | P1 | fric | 3 | - | - | - | - | trace refused (30 s check) |
| 6664 | `tr20_054_p2_fric_s2` | P2 | fric | 2 | 2.00 / 4.14 | 1.20 | 4.0 / 4.1 | legs 33.4 |  |
| 3326 | `tr20_055_p2_fric_s1` | P2 | fric | 1 | 1.96 / 4.31 | 1.21 | 4.2 / 4.2 | legs 16.7 |  |
| 9953 | `tr20_056_p2_fric_s3` | P2 | fric | 3 | 1.99 / 5.30 | 1.22 | 4.2 / 4.2 | legs 50.1 |  |
| 9946 | `tr20_057_p2_fric_s3` | P2 | fric | 3 | 1.86 / 4.41 | 1.17 | 4.2 / 3.9 | legs 50.1 |  |
| 58 | `tr20_058_p1_fric_s2` | P1 | fric | 2 | 1.68 / 3.21 | 1.05 | 4.0 / 3.6 | trace 19.9 |  |
| 6674 | `tr20_059_p2_fric_s2` | P2 | fric | 2 | 1.98 / 4.34 | 1.21 | 4.1 / 4.2 | legs 33.4 |  |
| 9988 | `tr20_060_p2_fric_s3` | P2 | fric | 3 | 2.26 / 5.73 | 1.38 | 4.1 / 4.7 | legs 50.1 |  |
| 61 | `tr20_061_p1_fric_s2` | P1 | fric | 2 | 1.82 / 3.62 | 0.74 | 4.0 / 3.6 | trace 21.7 |  |
| 62 | `tr20_062_p1_fric_s1` | P1 | fric | 1 | 1.74 / 3.85 | 1.00 | 4.1 / 4.0 | trace 10.4 |  |
| 3334 | `tr20_063_p2_fric_s1` | P2 | fric | 1 | 2.13 / 4.73 | 1.31 | 4.2 / 4.5 | legs 16.7 |  |
| 64 | `tr20_064_p1_fric_s2` | P1 | fric | 2 | 1.93 / 3.55 | 1.30 | 4.5 / 4.0 | trace 20.6 |  |
| 3333 | `tr20_066_p2_fric_s1` | P2 | fric | 1 | 2.07 / 4.56 | 1.27 | 4.3 / 4.3 | legs 16.7 |  |
| 67 | `tr20_067_p1_fric_s3` | P1 | fric | 3 | - | - | - | - | skipped |
| 68 | `tr20_068_p1_fric_s1` | P1 | fric | 1 | 2.38 / 4.27 | 1.30 | 5.1 / 4.6 | trace 10.2 |  |
| 6656 | `tr20_069_p2_fric_s2` | P2 | fric | 2 | 2.26 / 5.81 | 1.40 | 4.2 / 4.6 | legs 33.4 |  |
| 70 | `tr20_070_p1_fric_s3` | P1 | fric | 3 | - | - | - | - | skipped |
| 71 | `tr20_071_p1_fric_s1` | P1 | fric | 1 | 1.38 / 3.27 | 0.84 | 4.1 / 3.4 | trace 10.5 |  |

| Path | FF | Slow | Runs | rms: mean | sd | min | max | max: mean | sd | min | max |
|---|---|---|---|---|---|---|---|---|---|---|---|
| P1 | fric | 1 | 3 | 1.83 | 0.51 | 1.38 | 2.38 | 3.80 | 0.50 | 3.27 | 4.27 |
| P1 | fric | 2 | 3 | 1.81 | 0.13 | 1.68 | 1.93 | 3.46 | 0.22 | 3.21 | 3.62 |
| P2 | fric | 1 | 3 | 2.05 | 0.08 | 1.96 | 2.13 | 4.53 | 0.21 | 4.31 | 4.73 |
| P2 | fric | 2 | 3 | 2.08 | 0.16 | 1.98 | 2.26 | 4.76 | 0.91 | 4.14 | 5.81 |
| P2 | fric | 3 | 3 | 2.04 | 0.21 | 1.86 | 2.26 | 5.15 | 0.67 | 4.41 | 5.73 |

(sd = sample standard deviation over the runs of that row; mm.)

### Block D: identification (C1, slow 2)

| # | Case | Path | FF | Slow | Gripper error rms / max (mm) | Height rms (mm) | J2 / J3 rms (mrad) | Window (s) | Note |
|---|---|---|---|---|---|---|---|---|---|
| 46938 | `tr20_072_d_sweep_M_j123_fric_s2` | D_SWEEP_M_J123 | fric | 2 | 4.23 / 12.74 | 3.86 | 7.5 / 6.4 | trajectory 236.0 |  |
| 45421 | `tr20_073_d_sweep_L_j456_fric_s2` | D_SWEEP_L_J456 | fric | 2 | 3.58 / 13.22 | 3.53 | 3.1 / 5.2 | trajectory 228.6 |  |
| 74 | `tr20_074_d_sweep_H_j456_fric_s2` | D_SWEEP_H_J456 | fric | 2 | - | - | - | - | skipped |
| 35270 | `tr20_075_d_excite_fric_s2` | D_EXCITE | fric | 2 | 3.55 / 13.12 | 3.19 | 4.6 / 5.9 | trajectory 177.2 |  |
| 10264 | `tr20_076_d_survey_fric_s2` | D_SURVEY | fric | 2 | 18.21 / 52.31 | 18.09 | 6.9 / 26.5 | trajectory 51.5 | aborted run: up to the abort |
| 77 | `tr20_077_d_sweep_H_j123_fric_s2` | D_SWEEP_H_J123 | fric | 2 | - | - | - | - | skipped |
| 78 | `tr20_078_d_sweep_M_j123_fric_s2` | D_SWEEP_M_J123 | fric | 2 | - | - | - | - | not run |
| 79 | `tr20_079_d_sweep_L_j123_fric_s2` | D_SWEEP_L_J123 | fric | 2 | - | - | - | - | not run |
| 80 | `tr20_080_d_excite_fric_s2` | D_EXCITE | fric | 2 | - | - | - | - | not run |
| 82 | `tr20_082_d_sweep_M_j456_fric_s2` | D_SWEEP_M_J456 | fric | 2 | - | - | - | - | not run |

### Block E: holds (C1, slow 2)

| # | Case | Path | FF | Slow | Gripper error rms / max (mm) | Height rms (mm) | J2 / J3 rms (mrad) | Window (s) | Note |
|---|---|---|---|---|---|---|---|---|---|
| 83 | `tr20_083_pe_fric_s2` | PE | fric | 2 | - | - | - | - | not run |
| 84 | `tr20_084_pe_fric_s2` | PE | fric | 2 | - | - | - | - | not run |
| 85 | `tr20_085_pe_fric_s2` | PE | fric | 2 | - | - | - | - | not run |
