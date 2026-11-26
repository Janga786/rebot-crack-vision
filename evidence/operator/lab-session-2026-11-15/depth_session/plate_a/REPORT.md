# Depth session plate_a

Created 2026-11-15T01:01:05Z; end-effector end_effector.handeye_20261115.yaml; result: completed.

Re-centring after the first view: {'measured_centre_m': [0.2969, -0.0275], 'shift_mm': 54.4, 'across_xy': [0.9738, -0.2273]}

## Per view: the plate as registered from its fiducials, and the plate-top flatness

| view | burst | exposure us / grey | registered | plate centre (base, m) | top z (m) | tilt deg | reproj px | plate-top rms mm: 1 frame | fused | valid (fused) |
|---|---|---|---|---|---|---|---|---|---|---|
| h30 | 30 | 31979.0 / 42.0 | yes | [0.29692, -0.02749] | 0.02153 | 2.549 | 0.845 | 0.7131 | 0.4891 | 1.0 |
| h25 | 30 | 31979.0 / 46.0 | yes | [0.29841, -0.0291] | 0.02146 | 3.296 | 0.668 | 0.5792 | 0.4774 | 1.0 |

## Camera calibration check (free with the plate)

The plate is one fixed object; the views see it through FK + the end-effector in force. Spread of its centre across 2 views: x 1.5 mm, y 1.6 mm, z 0.1 mm; mean top z 21.5 mm (a 15 mm plate on a z = 0 table reads 15). A spread of several mm, or a top z far from 15 mm, is the camera calibration's error at these poses (compare after the hand-eye calibration).

## Groove depth from the camera's own depth (tools/depth_benchmark.py --real)

| run | height m | surface rmse mm | main crack: depth ratio (median) | floor to 70 % | found from depth alone | depth ratio by width <1.5 / 1.5-3 / >3 mm | false groove mm2 |
|---|---|---|---|---|---|---|---|
| h30/burst | 0.2896 | 0.6313 | 0.071 | 0.0 | 0.2075 | 0.041 / 0.065 / 0.089 | 216.88 |
| h25/burst | 0.2477 | 0.5543 | 0.088 | 0.0 | 0.3899 | 0.057 / 0.07 / 0.139 | 247.31 |
| all 2 registered runs fused | - | 0.553 | 0.166 | 0.0 | 0.2704 | 0.189 / 0.15 / 0.144 | 178.69 |

Full table: `analysis/depth_benchmark_plate_a_real.json` (+ .md). Synthetic references (DEPTH_ACCURACY_2026-11-09.md §5, simulated camera): depth ratio 0.84 from one view / 0.89 from several at 10 cm; the arm-held views here are 20-30 cm, where the narrowest groove with a measurable floor is ~2.3-3.5 mm.

## 1280x720 at the same pose (DEPTH_ACCURACY §6: is HD worth it?)

| run | height m | surface rmse mm | main crack: depth ratio (median) | floor to 70 % | found from depth alone | depth ratio by width <1.5 / 1.5-3 / >3 mm | false groove mm2 |
|---|---|---|---|---|---|---|---|
| h25/hd | 0.2478 | 0.4113 | 0.125 | 0.0 | 0.4748 | 0.051 / 0.102 / 0.239 | 43.52 |

## Own stereo matcher on the left/right images (tools/stereo_groove_study.py --real)

Under the largest accepted crack component; the surface is the plate around the crack (`--plane local`).

| view | plane | chip: measured / below median / p90 mm | own matcher (merged): measured / reads groove / verdict / p90 mm | file |
|---|---|---|---|---|
| h30 | local ring around the crack | 0.999 / 0.675 / 1.858 | 0.8181 / 0.1105 / unknown / 1.523 | `analysis/stereo_groove_plate_a_h30.json` |
| h25 | local ring around the crack | 1.0 / 0.365 / 2.445 | 0.8467 / 0.1684 / groove / 1.803 | `analysis/stereo_groove_plate_a_h25.json` |

Read `below_p90_mm` under the accepted crack component (chip) and the `merged` verdict: several mm = the floor is seen; near 0 = the rim is matched (ACCURACY_2026-11-10.md §8).

