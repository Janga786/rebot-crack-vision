runs in the table: 87 (the placement check + 86 scheduled); run on the arm: 74; completed: 73; aborted: 1; skipped: 4; not run: 9
largest loop gap: 35.0 ms (run 46 tr20_046_p1_ff0_s2); hottest motor reading: 51 C (run 73 tr20_073_d_sweep_L_j456_fric_s2)
  j1: largest |ref - measured| 11.1 mrad (run 37); peak |torque| 1.63 N m (run 31)
  j2: largest |ref - measured| 27.0 mrad (run 37); peak |torque| 11.21 N m (run 32)
  j3: largest |ref - measured| 78.4 mrad (run 76); peak |torque| 14.8 N m (run 76)
  j4: largest |ref - measured| 100.5 mrad (run 76); peak |torque| 5.97 N m (run 76)
  j5: largest |ref - measured| 5.4 mrad (run 36); peak |torque| 0.37 N m (run 34)
  j6: largest |ref - measured| 26.1 mrad (run 76); peak |torque| 1.02 N m (run 76)
recovered enable-read retries: 16 in 15 runs
P1 runs: 29; traces accepted 27 (check 12.0-29.9 s of 30), refused on the 30 s check: [15, 53]

### Placement check

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | `tr20_000_p1_fric_s2_check` | P1 | fric | 2 | completed | 31.9 | 5.5 / 13.6 / 24.5 / 13.5 | 1.36 / 11.11 / 10.26 / 2.5 | 23 -> 31 | 22.0 (accepted) |  |

### Reference runs (C1 on P1, slow 2)

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | `tr20_001_p1_fric_s2_ref` | P1 | fric | 2 | completed | 30.1 | 5.3 / 12.0 / 24.4 / 16.4 | 1.32 / 11.12 / 10.25 / 2.51 | 25 -> 32 | 19.2 (accepted) |  |
| 17 | `tr20_017_p1_fric_s2_ref` | P1 | fric | 2 | completed | 27.7 | 7.5 / 12.6 / 24.2 / 15.3 | 1.55 / 11.18 / 10.24 / 2.59 | 28 -> 36 | 24.1 (accepted) |  |
| 33 | `tr20_033_p1_fric_s2_ref` | P1 | fric | 2 | completed | 29.7 | 7.2 / 12.8 / 24.0 / 14.4 | 1.55 / 11.1 / 10.4 / 2.6 | 36 -> 42 | 25.0 (accepted) |  |
| 49 | `tr20_049_p1_fric_s2_ref` | P1 | fric | 2 | completed | 30.8 | 6.8 / 12.3 / 24.0 / 14.4 | 1.51 / 11.15 / 10.39 / 2.51 | 38 -> 43 | 23.6 (accepted) |  |
| 65 | `tr20_065_p1_fric_s2_ref` | P1 | fric | 2 | completed | 26.7 | 6.7 / 12.6 / 24.6 / 13.4 | 1.51 / 11.15 / 10.44 / 2.55 | 37 -> 43 | 20.7 (accepted) |  |
| 81 | `tr20_081_p1_fric_s2_ref` | P1 | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
| 86 | `tr20_086_p1_fric_s2_ref` | P1 | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |

### Block A: repeatability

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 2 | `tr20_002_p3_fric_s2` | P3 | fric | 2 | completed | 14.6 | 7.1 / 11.8 / 24.5 / 15.9 | 1.54 / 10.8 / 10.3 / 2.5 | 26 -> 31 |  |  |
| 3 | `tr20_003_p2_fric_s2` | P2 | fric | 2 | completed | 16.0 | 7.1 / 11.3 / 24.5 / 16.3 | 1.54 / 10.74 / 10.26 / 2.49 | 26 -> 31 |  | 1 enable-read retry (recovered) |
| 4 | `tr20_004_p2_fric_s2` | P2 | fric | 2 | completed | 15.1 | 7.1 / 11.4 / 24.5 / 15.4 | 1.52 / 10.76 / 10.25 / 2.49 | 27 -> 32 |  | 1 enable-read retry (recovered) |
| 5 | `tr20_005_p3_fric_s2` | P3 | fric | 2 | completed | 14.8 | 7.2 / 10.9 / 24.6 / 15.6 | 1.52 / 10.66 / 10.25 / 2.49 | 27 -> 31 |  |  |
| 6 | `tr20_006_p2_fric_s2` | P2 | fric | 2 | completed | 17.4 | 7.3 / 10.9 / 24.5 / 15.5 | 1.55 / 10.71 / 10.29 / 2.5 | 27 -> 33 |  | 1 enable-read retry (recovered) |
| 7 | `tr20_007_p3_fric_s2` | P3 | fric | 2 | completed | 13.6 | 7.4 / 10.1 / 24.6 / 15.5 | 1.57 / 10.59 / 10.28 / 2.48 | 27 -> 32 |  |  |
| 8 | `tr20_008_p3_fric_s2` | P3 | fric | 2 | completed | 14.7 | 7.4 / 9.9 / 24.5 / 15.5 | 1.54 / 10.62 / 10.29 / 2.49 | 28 -> 32 |  |  |
| 9 | `tr20_009_p2_fric_s2` | P2 | fric | 2 | completed | 15.9 | 7.2 / 10.9 / 24.6 / 15.4 | 1.54 / 10.67 / 10.26 / 2.49 | 28 -> 33 |  |  |
| 10 | `tr20_010_p3_fric_s2` | P3 | fric | 2 | completed | 14.4 | 6.8 / 10.9 / 24.6 / 15.4 | 1.51 / 10.73 / 10.25 / 2.48 | 28 -> 33 |  | 1 enable-read retry (recovered) |
| 11 | `tr20_011_p2_fric_s2` | P2 | fric | 2 | completed | 17.0 | 7.1 / 10.5 / 24.6 / 15.3 | 1.52 / 10.66 / 10.22 / 2.5 | 28 -> 33 |  | 1 enable-read retry (recovered) |
| 12 | `tr20_012_p1_fric_s2` | P1 | fric | 2 | completed | 31.1 | 6.8 / 12.7 / 24.4 / 15.4 | 1.48 / 11.17 / 10.26 / 2.59 | 28 -> 36 | 26.0 (accepted) |  |
| 13 | `tr20_013_p3_fric_s2` | P3 | fric | 2 | completed | 16.8 | 7.1 / 9.4 / 24.5 / 14.9 | 1.55 / 10.41 / 10.36 / 2.49 | 29 -> 34 |  |  |
| 14 | `tr20_014_p1_fric_s2` | P1 | fric | 2 | completed | 30.1 | 5.8 / 11.3 / 23.9 / 15.4 | 1.4 / 11.03 / 10.21 / 2.6 | 27 -> 35 | 18.3 (accepted) | 1 enable-read retry (recovered) |
| 15 | `tr20_015_p1_fric_s2` | P1 | fric | 2 | completed | 28.6 | 4.6 / 10.1 / 23.7 / 15.0 | 1.26 / 6.61 / 10.35 / 2.59 | 28 -> 35 | 30.0 (refused) | trace refused: check > 30 s (arm went home) |
| 16 | `tr20_016_p3_fric_s2` | P3 | fric | 2 | completed | 15.1 | 7.6 / 10.4 / 24.3 / 15.0 | 1.55 / 10.56 / 10.35 / 2.49 | 28 -> 33 |  |  |
| 18 | `tr20_018_p3_fric_s2` | P3 | fric | 2 | completed | 15.6 | 8.2 / 10.1 / 24.3 / 14.9 | 1.62 / 10.4 / 10.33 / 2.49 | 29 -> 33 |  |  |
| 19 | `tr20_019_p2_fric_s2` | P2 | fric | 2 | completed | 15.5 | 7.4 / 9.9 / 24.6 / 15.2 | 1.55 / 10.58 / 10.26 / 2.49 | 29 -> 34 |  | 1 enable-read retry (recovered) |
| 20 | `tr20_020_p2_fric_s2` | P2 | fric | 2 | completed | 15.9 | 7.5 / 9.5 / 24.4 / 15.1 | 1.58 / 10.56 / 10.22 / 2.5 | 29 -> 34 |  |  |
| 21 | `tr20_021_p1_fric_s2` | P1 | fric | 2 | completed | 28.6 | 7.3 / 12.9 / 23.9 / 15.2 | 1.54 / 11.08 / 10.22 / 2.6 | 28 -> 36 | 22.5 (accepted) |  |
| 22 | `tr20_022_p1_fric_s2` | P1 | fric | 2 | completed | 33.7 | 6.6 / 11.3 / 24.2 / 14.9 | 1.48 / 11.04 / 10.4 / 2.59 | 31 -> 38 | 27.3 (accepted) |  |
| 23 | `tr20_023_p2_fric_s2` | P2 | fric | 2 | completed | 14.4 | 7.1 / 9.4 / 24.4 / 14.9 | 1.54 / 10.56 / 10.36 / 2.48 | 33 -> 37 |  |  |
| 24 | `tr20_024_p2_fric_s2` | P2 | fric | 2 | completed | 18.5 | 7.0 / 10.6 / 24.6 / 14.5 | 1.51 / 10.5 / 10.26 / 2.5 | 34 -> 37 |  |  |
| 25 | `tr20_025_p1_fric_s2` | P1 | fric | 2 | completed | 32.6 | 7.3 / 13.2 / 24.3 / 14.5 | 1.55 / 11.06 / 10.28 / 2.61 | 34 -> 39 | 24.6 (accepted) | 2 enable-read retry (recovered) |
| 26 | `tr20_026_p2_fric_s2` | P2 | fric | 2 | completed | 17.8 | 7.0 / 9.2 / 24.6 / 13.9 | 1.51 / 10.47 / 10.39 / 2.49 | 34 -> 38 |  |  |
| 27 | `tr20_027_p1_fric_s2` | P1 | fric | 2 | completed | 27.3 | 6.9 / 12.1 / 24.3 / 14.1 | 1.5 / 11.08 / 10.28 / 2.59 | 34 -> 40 | 25.0 (accepted) |  |
| 28 | `tr20_028_p1_fric_s2` | P1 | fric | 2 | completed | 30.1 | 6.1 / 11.5 / 24.0 / 14.3 | 1.44 / 10.93 / 10.39 / 2.59 | 35 -> 41 | 18.8 (accepted) | 1 enable-read retry (recovered) |
| 29 | `tr20_029_p3_fric_s2` | P3 | fric | 2 | completed | 14.9 | 7.4 / 9.4 / 24.4 / 14.1 | 1.54 / 10.52 / 10.37 / 2.5 | 36 -> 39 |  |  |
| 30 | `tr20_030_p1_fric_s2` | P1 | fric | 2 | completed | 30.2 | 6.1 / 12.4 / 24.3 / 14.8 | 1.46 / 11.02 / 10.24 / 2.61 | 35 -> 41 | 24.8 (accepted) |  |
| 31 | `tr20_031_p3_fric_s2` | P3 | fric | 2 | completed | 15.1 | 8.1 / 9.4 / 24.6 / 13.8 | 1.63 / 10.35 / 10.4 / 2.5 | 36 -> 39 |  |  |
| 32 | `tr20_032_p1_fric_s2` | P1 | fric | 2 | completed | 29.9 | 7.2 / 13.0 / 23.8 / 14.6 | 1.57 / 11.21 / 10.25 / 2.6 | 36 -> 42 | 24.0 (accepted) |  |

### Block B: other feed-forward laws

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 34 | `tr20_034_p2_obs_s2` | P2 | obs | 2 | completed | 15.8 | 7.4 / 12.7 / 21.2 / 13.9 | 1.58 / 10.37 / 10.4 / 2.47 | 33 -> 38 |  |  |
| 35 | `tr20_035_p1_obs_s2` | P1 | obs | 2 | completed | 27.7 | 9.2 / 12.1 / 21.2 / 15.3 | 1.46 / 10.89 / 10.41 / 2.54 | 35 -> 42 | 27.8 (accepted) |  |
| 36 | `tr20_036_p1_ff0_s2` | P1 | ff0 | 2 | completed | 26.6 | 9.6 / 25.7 / 25.0 / 16.0 | 1.46 / 10.35 / 10.54 / 2.5 | 36 -> 41 | 15.0 (accepted) |  |
| 37 | `tr20_037_p1_ff0_s2` | P1 | ff0 | 2 | completed | 29.0 | 11.1 / 27.0 / 25.0 / 16.8 | 1.57 / 10.43 / 10.63 / 2.48 | 37 -> 41 | 16.5 (accepted) | lag j1 11.1 mrad above 2026-11-18's largest 10.7 (below the 50.0 stop line) |
| 38 | `tr20_038_p2_obs_s2` | P2 | obs | 2 | completed | 14.6 | 7.5 / 12.9 / 21.9 / 11.8 | 1.52 / 10.36 / 10.44 / 2.42 | 35 -> 39 |  |  |
| 39 | `tr20_039_p3_obs_s2` | P3 | obs | 2 | completed | 13.3 | 8.5 / 15.3 / 21.2 / 14.9 | 1.48 / 10.24 / 10.4 / 2.46 | 36 -> 39 |  |  |
| 40 | `tr20_040_p2_ff0_s2` | P2 | ff0 | 2 | completed | 16.0 | 9.9 / 25.3 / 25.0 / 16.1 | 1.55 / 10.14 / 10.29 / 2.44 | 36 -> 39 |  |  |
| 41 | `tr20_041_p1_obs_s2` | P1 | obs | 2 | completed | 29.8 | 9.2 / 11.1 / 22.0 / 14.1 | 1.52 / 10.92 / 10.4 / 2.45 | 36 -> 42 | 28.7 (accepted) |  |
| 42 | `tr20_042_p3_obs_s2` | P3 | obs | 2 | completed | 13.2 | 8.7 / 14.9 / 21.2 / 15.3 | 1.55 / 10.43 / 10.35 / 2.44 | 37 -> 40 |  |  |
| 43 | `tr20_043_p2_obs_s2` | P2 | obs | 2 | completed | 13.6 | 7.4 / 12.8 / 21.2 / 14.9 | 1.54 / 10.35 / 10.33 / 2.45 | 36 -> 40 |  |  |
| 44 | `tr20_044_p3_obs_s2` | P3 | obs | 2 | completed | 18.8 | 7.6 / 12.4 / 21.2 / 14.9 | 1.55 / 10.28 / 10.35 / 2.46 | 37 -> 40 |  |  |
| 45 | `tr20_045_p3_ff0_s2` | P3 | ff0 | 2 | completed | 15.2 | 9.6 / 26.5 / 25.0 / 16.4 | 1.52 / 10.18 / 10.33 / 2.43 | 37 -> 40 |  |  |
| 46 | `tr20_046_p1_ff0_s2` | P1 | ff0 | 2 | completed | 35.0 | 8.1 / 23.9 / 25.0 / 15.5 | 1.42 / 9.85 / 10.24 / 2.52 | 37 -> 41 | 13.5 (accepted) |  |
| 47 | `tr20_047_p3_ff0_s2` | P3 | ff0 | 2 | completed | 13.5 | 9.9 / 26.6 / 25.0 / 16.4 | 1.54 / 10.2 / 10.37 / 2.45 | 38 -> 41 |  |  |
| 48 | `tr20_048_p1_obs_s2` | P1 | obs | 2 | completed | 28.7 | 9.5 / 11.2 / 22.4 / 14.1 | 1.61 / 11.04 / 10.46 / 2.54 | 37 -> 43 | 28.5 (accepted) |  |
| 50 | `tr20_050_p2_ff0_s2` | P2 | ff0 | 2 | completed | 15.1 | 9.9 / 25.3 / 25.0 / 15.9 | 1.51 / 10.18 / 10.47 / 2.47 | 38 -> 41 |  | 1 enable-read retry (recovered) |
| 51 | `tr20_051_p2_ff0_s2` | P2 | ff0 | 2 | completed | 15.0 | 9.6 / 24.9 / 25.0 / 16.3 | 1.51 / 10.1 / 10.43 / 2.45 | 38 -> 41 |  |  |
| 52 | `tr20_052_p3_ff0_s2` | P3 | ff0 | 2 | completed | 14.4 | 9.1 / 25.6 / 25.0 / 16.0 | 1.5 / 10.13 / 10.51 / 2.44 | 38 -> 41 |  |  |

### Block C: speed

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 53 | `tr20_053_p1_fric_s3` | P1 | fric | 3 | completed | 31.1 | 6.3 / 10.2 / 24.2 / 11.8 | 1.47 / 6.63 / 10.58 / 2.5 | 37 -> 44 | 30.0 (refused) | trace refused: check > 30 s (arm went home) |
| 54 | `tr20_054_p2_fric_s2` | P2 | fric | 2 | completed | 14.7 | 7.7 / 9.5 / 24.6 / 12.6 | 1.58 / 10.36 / 10.37 / 2.56 | 37 -> 41 |  |  |
| 55 | `tr20_055_p2_fric_s1` | P2 | fric | 1 | completed | 16.6 | 5.5 / 9.4 / 24.3 / 13.6 | 1.36 / 10.46 / 10.28 / 2.6 | 33 -> 37 |  |  |
| 56 | `tr20_056_p2_fric_s3` | P2 | fric | 3 | completed | 16.7 | 6.9 / 9.3 / 24.6 / 12.3 | 1.48 / 10.47 / 10.54 / 2.49 | 34 -> 40 |  | 1 enable-read retry (recovered) |
| 57 | `tr20_057_p2_fric_s3` | P2 | fric | 3 | completed | 17.4 | 7.4 / 9.4 / 24.6 / 16.6 | 1.54 / 10.48 / 10.59 / 2.55 | 36 -> 40 |  |  |
| 58 | `tr20_058_p1_fric_s2` | P1 | fric | 2 | completed | 29.2 | 5.6 / 11.3 / 24.6 / 15.9 | 1.48 / 11.03 / 11.11 / 2.56 | 36 -> 42 | 17.7 (accepted) | 1 enable-read retry (recovered) |
| 59 | `tr20_059_p2_fric_s2` | P2 | fric | 2 | completed | 15.8 | 7.1 / 9.4 / 24.6 / 13.1 | 1.51 / 10.35 / 10.92 / 2.57 | 36 -> 40 |  |  |
| 60 | `tr20_060_p2_fric_s3` | P2 | fric | 3 | completed | 17.8 | 7.0 / 9.3 / 24.6 / 12.8 | 1.5 / 10.33 / 10.65 / 2.49 | 36 -> 41 |  | 1 enable-read retry (recovered) |
| 61 | `tr20_061_p1_fric_s2` | P1 | fric | 2 | completed | 27.8 | 7.1 / 12.0 / 24.6 / 13.0 | 1.54 / 11.08 / 10.48 / 2.48 | 37 -> 42 | 29.9 (accepted) |  |
| 62 | `tr20_062_p1_fric_s1` | P1 | fric | 1 | completed | 24.4 | 4.6 / 10.6 / 24.3 / 14.1 | 1.35 / 10.67 / 10.37 / 2.62 | 38 -> 42 | 12.4 (accepted) |  |
| 63 | `tr20_063_p2_fric_s1` | P2 | fric | 1 | completed | 15.4 | 5.5 / 9.5 / 24.6 / 13.3 | 1.36 / 10.29 / 10.29 / 2.59 | 38 -> 40 |  |  |
| 64 | `tr20_064_p1_fric_s2` | P1 | fric | 2 | completed | 26.1 | 6.8 / 11.8 / 24.6 / 12.6 | 1.51 / 10.84 / 10.5 / 2.52 | 37 -> 42 | 23.2 (accepted) |  |
| 66 | `tr20_066_p2_fric_s1` | P2 | fric | 1 | completed | 17.5 | 4.6 / 9.5 / 24.6 / 13.4 | 1.29 / 10.33 / 10.29 / 2.59 | 39 -> 40 |  |  |
| 67 | `tr20_067_p1_fric_s3` | P1 | fric | 3 | **skipped** | | | | | | P1 at slow 3: the runner's 30 s segment check cannot finish a slow-3 trace (run 53 tr20_053_p1_fric_s3 refused, 'the check did not finish within 30 s'); the operator's rule for refusals: log it, skip it. Decided 2026-11- |
| 68 | `tr20_068_p1_fric_s1` | P1 | fric | 1 | completed | 29.3 | 5.2 / 13.5 / 24.2 / 14.5 | 1.35 / 11.0 / 10.32 / 2.62 | 38 -> 41 | 12.0 (accepted) |  |
| 69 | `tr20_069_p2_fric_s2` | P2 | fric | 2 | completed | 16.1 | 7.2 / 9.9 / 24.6 / 12.7 | 1.51 / 10.33 / 10.61 / 2.56 | 37 -> 41 |  |  |
| 70 | `tr20_070_p1_fric_s3` | P1 | fric | 3 | **skipped** | | | | | | P1 at slow 3: the runner's 30 s segment check cannot finish a slow-3 trace (run 53 tr20_053_p1_fric_s3 refused, 'the check did not finish within 30 s'); the operator's rule for refusals: log it, skip it. Decided 2026-11- |
| 71 | `tr20_071_p1_fric_s1` | P1 | fric | 1 | completed | 27.0 | 5.0 / 12.9 / 24.0 / 14.2 | 1.37 / 10.89 / 10.39 / 2.62 | 38 -> 41 | 15.6 (accepted) | 1 enable-read retry (recovered) |

### Block D: identification

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 72 | `tr20_072_d_sweep_M_j123_fric_s2` | D_SWEEP_M_J123 | fric | 2 | completed | 20.0 | 7.1 / 21.1 / 24.6 / 13.6 | 1.51 / 7.73 / 10.85 / 2.47 | 34 -> 46 |  |  |
| 73 | `tr20_073_d_sweep_L_j456_fric_s2` | D_SWEEP_L_J456 | fric | 2 | completed | 17.1 | 5.5 / 7.0 / 24.1 / 13.9 | 1.37 / 2.47 / 10.4 / 2.57 | 35 -> 51 |  | 1 enable-read retry (recovered) |
| 74 | `tr20_074_d_sweep_H_j456_fric_s2` | D_SWEEP_H_J456 | fric | 2 | **skipped** | | | | | | Block D v2 (inside the 2026-11-18 reach) has no separate high-load pose: its H files are point for point the M files (d_sweep_M_j456 runs as 82); skipped as a duplicate, decided 2026-11-20 |
| 75 | `tr20_075_d_excite_fric_s2` | D_EXCITE | fric | 2 | completed | 17.2 | 5.8 / 15.3 / 24.1 / 14.0 | 1.44 / 6.87 / 10.47 / 2.46 | 35 -> 43 |  |  |
| 76 | `tr20_076_d_survey_fric_s2` | D_SURVEY | fric | 2 | aborted_parked | 16.7 | 5.2 / 26.0 / 78.4 / 100.5 | 1.32 / 4.44 / 14.8 / 5.97 | 35 -> 45 |  | abort: j4 |ref-pos| 0.100 > 0.1; lag j6 26.1 mrad above 2026-11-18's largest 15.1 (below the 50.0 stop line) |
| 77 | `tr20_077_d_sweep_H_j123_fric_s2` | D_SWEEP_H_J123 | fric | 2 | **skipped** | | | | | | Block D v2 has no separate high-load pose: its H files are point for point the M files (d_sweep_M_j123 runs as 72 and 78); skipped as a duplicate, decided 2026-11-20 |
| 78 | `tr20_078_d_sweep_M_j123_fric_s2` | D_SWEEP_M_J123 | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
| 79 | `tr20_079_d_sweep_L_j123_fric_s2` | D_SWEEP_L_J123 | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
| 80 | `tr20_080_d_excite_fric_s2` | D_EXCITE | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
| 82 | `tr20_082_d_sweep_M_j456_fric_s2` | D_SWEEP_M_J456 | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |

### Block E: holds

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 83 | `tr20_083_pe_fric_s2` | PE | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
| 84 | `tr20_084_pe_fric_s2` | PE | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
| 85 | `tr20_085_pe_fric_s2` | PE | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
