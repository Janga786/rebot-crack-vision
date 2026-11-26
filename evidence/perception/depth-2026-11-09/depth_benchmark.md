# Depth benchmark on the specimen

`tools/depth_benchmark.py`, label: **synthetic**. Height-map cell 0.25 mm, bursts of 8, matcher window 9 px.

## Narrowest groove with a measurable floor (geometry; five floor pixels assumed)

| Distance | mm/px | 3 mm deep: above, baseline along | above, baseline across | 20 mm aside | 9 mm deep: above, baseline along | above, baseline across | 20 mm aside |
|---|---|---|---|---|---|---|---|
| 0.07 m | 0.161 | 0.84 mm | 1.59 | 1.73 | 0.91 mm | 3.06 | 3.34 |
| 0.1 m | 0.229 | 1.18 mm | 1.7 | 1.8 | 1.25 mm | 2.77 | 2.97 |
| 0.15 m | 0.344 | 1.75 mm | 2.1 | 2.16 | 1.82 mm | 2.84 | 2.97 |
| 0.2 m | 0.459 | 2.33 mm | 2.58 | 2.63 | 2.4 mm | 3.15 | 3.25 |
| 0.3 m | 0.688 | 3.47 mm | 3.64 | 3.67 | 3.54 mm | 4.03 | 4.1 |

## Burst averaging (plate-centred views)

| View | surface depth rms mm: 1 frame | 4 frames | 8 frames | crack pixels with depth: 1 | 8 |
|---|---|---|---|---|---|
| plate_d10_along | 0.1289 | 0.1004 | 0.0839 | 0.4315 | 0.5456 |
| plate_d10_across | 0.099 | 0.0753 | 0.0665 | 0.4021 | 0.4798 |
| plate_d15_along | 0.2061 | 0.151 | 0.1382 | 0.6226 | 0.7275 |
| plate_d15_across | 0.2017 | 0.1458 | 0.1258 | 0.5701 | 0.6948 |
| plate_d20_along | 0.3174 | 0.2291 | 0.2159 | 0.6888 | 0.8156 |
| plate_d20_across | 0.303 | 0.2207 | 0.1944 | 0.6386 | 0.7663 |
| plate_d30_along | 0.6846 | 0.5411 | 0.502 | 0.7477 | 0.8951 |
| plate_d30_across | 0.7798 | 0.6248 | 0.5803 | 0.7672 | 0.8816 |

## One view: how much of the main crack's floor is measured

| View | predicted measurable length (geometry) | depth recovered to 70 % (simulated camera) | agreement | median depth ratio |
|---|---|---|---|---|
| plate_d10_along | 0.4548 | 0.7044 | 0.6918 | 0.84 |
| plate_d10_across | 0.4307 | 0.6038 | 0.7296 | 0.806 |
| plate_d15_along | 0.4329 | 0.5849 | 0.7579 | 0.742 |
| plate_d15_across | 0.4236 | 0.5723 | 0.805 | 0.747 |
| plate_d20_along | 0.392 | 0.4025 | 0.6855 | 0.611 |
| plate_d20_across | 0.3505 | 0.4182 | 0.7107 | 0.59 |
| plate_d30_along | 0.0951 | 0.0849 | 0.8396 | 0.375 |
| plate_d30_across | 0.0848 | 0.0912 | 0.8994 | 0.405 |

## Height-map strategies

| Strategy | pose | cell mm | surface RMSE mm | main: cross-sections with data | main: depth ratio | main: depth >= 70 % | main: detected length | branch: detected | false groove mm² |
|---|---|---|---|---|---|---|---|---|---|
| 1 frame, plate view 30 cm | true | 1.4 | 0.4852 | 1.0 | 0.327 | 0.0283 | 0.6069 | 0.262 | 35.28 |
| 1 frame, plate view 20 cm | true | 0.95 | 0.2272 | 0.9874 | 0.63 | 0.3868 | 0.783 | 0.311 | 0.9 |
| 8-frame burst, plate view 20 cm | true | 0.95 | 0.0987 | 0.9874 | 0.611 | 0.4025 | 0.8082 | 0.295 | 0.9 |
| 1 frame, plate view 10 cm | true | 0.5 | 0.0737 | 0.9906 | 0.823 | 0.673 | 0.1887 | 0.0 | 0.0 |
| 8-frame burst, plate view 10 cm, baseline along | true | 0.5 | 0.0507 | 0.9874 | 0.84 | 0.7044 | 0.6038 | 0.115 | 0.0 |
| 8-frame burst, plate view 10 cm, baseline across | true | 0.5 | 0.051 | 0.8365 | 0.806 | 0.6038 | 0.3396 | 0.0 | 0.0 |
| 4 tilted views 20 deg at 15 cm, bursts | true | 0.35 | 0.0576 | 0.9906 | 0.749 | 0.5346 | 0.7673 | 0.393 | 0.0 |
| 7 stations above the crack at 10 cm, baseline along, bursts | true | 0.25 | 0.0479 | 0.9906 | 0.886 | 0.8585 | 0.9214 | 0.721 | 0.0 |
| 7 stations above the crack at 10 cm, baseline across, bursts | true | 0.25 | 0.0477 | 0.9937 | 0.884 | 0.7547 | 0.6164 | 0.607 | 0.0 |
| 7 stations above the crack at 8 cm, baseline along, bursts | true | 0.25 | 0.0407 | 0.9937 | 0.922 | 0.8459 | 0.8491 | 0.738 | 0.0 |
| 7 stations at 10 cm, baseline along, 1 frame each | true | 0.25 | 0.0549 | 0.9906 | 0.894 | 0.8239 | 0.7296 | 0.623 | 0.0 |
| 7 stations above the crack at 10 cm, baseline along, bursts | error 0.5 mm, 0.2 deg per view | 0.25 | 0.1691 | 0.9937 | 0.896 | 0.8428 | 0.9214 | 0.721 | 0.62 |
| 7 stations above the crack at 10 cm, baseline along, bursts | error 0.5 mm, 0.2 deg per view, snapped to the plane | 0.25 | 0.0507 | 0.9937 | 0.896 | 0.8333 | 0.9214 | 0.721 | 0.69 |
| 7 stations above the crack at 10 cm, baseline along, bursts | error 1.0 mm, 0.5 deg per view | 0.25 | 0.3506 | 0.9937 | 0.909 | 0.8333 | 0.8616 | 0.475 | 8.06 |
| 7 stations above the crack at 10 cm, baseline along, bursts | error 1.0 mm, 0.5 deg per view, snapped to the plane | 0.25 | 0.056 | 0.9906 | 0.894 | 0.8365 | 0.9182 | 0.525 | 12.94 |
| 7 stations above the crack at 10 cm, baseline along, bursts | error 2.0 mm, 1.0 deg per view | 0.25 | 0.6978 | 0.9937 | 0.947 | 0.934 | 0.7736 | 0.344 | 11.94 |
| 7 stations above the crack at 10 cm, baseline along, bursts | error 2.0 mm, 1.0 deg per view, snapped to the plane | 0.25 | 0.0624 | 0.9937 | 0.894 | 0.8239 | 0.8585 | 0.508 | 46.81 |

