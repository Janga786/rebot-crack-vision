# Groove verdict: one depth frame against a fused burst

`tools/groove_fusion_study.py`.

## Synthetic bursts (5 frames): synthetic

| Scene | # | on | distance m | one frame: verdict (median / p90 / threshold mm, valid) | fused: verdict (median / p90 / threshold mm, valid) |
|---|---|---|---|---|---|
| burst_d15_t00 | 1 | crack | 0.15 | verified (2.51 / 7.96 / 1.0, 0.665) | verified (2.23 / 7.65 / 1.0, 0.666) |
| burst_d20_t15 | 1 | table | 0.2535 | unverified_no_depth (None / None / 1.05, 1.0) | unverified_no_depth (None / None / 1.0, 1.0) |
| burst_d20_t15 | 2 | crack | 0.1994 | verified (0.51 / 4.83 / 1.0, 0.798) | verified (0.47 / 4.88 / 1.0, 0.836) |
| burst_d30_t00 | 1 | crack | 0.3002 | unverified_narrow (0.07 / 4.02 / 1.48, 0.889) | verified (0.44 / 4.57 / 1.0, 0.911) |
| burstneg_d20_t15 | 1 | table | 0.2335 | unverified_narrow (0.12 / 0.62 / 1.0, 0.998) | unverified_narrow (0.11 / 0.27 / 1.0, 1.0) |
| burstneg_d20_t15 | 2 | crack | 0.1994 | verified (0.33 / 4.36 / 1.0, 0.845) | verified (0.36 / 4.71 / 1.0, 0.866) |

## Real still recordings (30 frames, flat paper: no groove exists): saved real frames

| Scene | # | on | distance m | one frame: verdict (median / p90 / threshold mm, valid) | fused: verdict (median / p90 / threshold mm, valid) |
|---|---|---|---|---|---|
| cam01_20261022T174624Z | 1 | flat paper scene | 1.8828 | unverified_narrow (-1.46 / 10.28 / 58.07, 0.718) | unverified_narrow (-3.59 / 5.7 / 28.32, 0.718) |
| cam01_20261029T012940Z | 1 | flat paper scene | 0.8911 | verified (11.43 / 36.32 / 13.01, 0.861) | raised (-16.82 / -3.23 / 7.07, 0.892) |
| cam01_20261029T012940Z | 2 | flat paper scene | 0.3598 | unverified_narrow (0.14 / 1.22 / 2.12, 0.993) | unverified_narrow (0.29 / 0.89 / 1.05, 0.993) |
| cam01_20261029T012940Z | 3 | flat paper scene | 0.3412 | raised (-2.3 / 0.55 / 1.91, 1.0) | raised (-1.01 / -0.21 / 1.0, 1.0) |
| preflight_20261029T012703Z | 1 | flat paper scene | 0.8975 | unverified_narrow (-12.6 / -3.06 / 13.19, 0.831) | raised (-11.25 / -3.47 / 7.22, 0.882) |
| preflight_20261029T012703Z | 2 | flat paper scene | 0.3598 | unverified_narrow (0.15 / 1.11 / 2.12, 0.997) | unverified_narrow (0.29 / 0.9 / 1.05, 0.997) |
| preflight_20261029T012703Z | 3 | flat paper scene | 0.3389 | raised (-1.04 / 1.8 / 1.88, 1.0) | raised (-1.19 / -0.12 / 1.0, 1.0) |
| preflight_20261029T013546Z | 1 | flat paper scene | 1.0057 | unverified_narrow (-3.6 / 12.44 / 16.57, 0.882) | raised (-16.35 / -9.71 / 6.85, 0.87) |
| preflight_20261029T013546Z | 2 | flat paper scene | 0.3624 | unverified_narrow (0.5 / 1.04 / 2.15, 1.0) | unverified_narrow (0.41 / 0.85 / 1.06, 1.0) |
| preflight_20261029T013546Z | 3 | flat paper scene | 0.3412 | unverified_narrow (-0.38 / 1.83 / 1.91, 0.999) | raised (-1.07 / 0.08 / 1.0, 1.0) |
| preflight_20261030T184653Z | 1 | flat paper scene | 0.4273 | raised (-3.44 / -1.96 / 2.99, 1.0) | raised (-3.86 / -2.71 / 1.47, 1.0) |

