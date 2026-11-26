# Depth benchmark on the specimen

`tools/depth_benchmark.py`, label: **synthetic**. Height-map cell 0.25 mm, bursts of 8, matcher window 5 px.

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
| plate_d10_along | 0.1151 | 0.0813 | 0.0638 | 0.4182 | 0.5317 |
| plate_d10_across | 0.0904 | 0.0618 | 0.0499 | 0.3969 | 0.476 |
| plate_d15_along | 0.1863 | 0.119 | 0.0956 | 0.62 | 0.7259 |
| plate_d15_across | 0.1843 | 0.1199 | 0.0947 | 0.5647 | 0.6834 |
| plate_d20_along | 0.2769 | 0.1714 | 0.1392 | 0.6883 | 0.8133 |
| plate_d20_across | 0.2707 | 0.1656 | 0.1351 | 0.6377 | 0.7631 |
| plate_d30_along | 0.5825 | 0.3958 | 0.3423 | 0.7477 | 0.893 |
| plate_d30_across | 0.6502 | 0.4534 | 0.3991 | 0.7672 | 0.8826 |

## One view: how much of the main crack's floor is measured

| View | predicted measurable length (geometry) | depth recovered to 70 % (simulated camera) | agreement | median depth ratio |
|---|---|---|---|---|
| plate_d10_along | 0.4548 | 0.827 | 0.5943 | 0.909 |
| plate_d10_across | 0.4307 | 0.6887 | 0.6635 | 0.903 |
| plate_d15_along | 0.4329 | 0.7799 | 0.6447 | 0.875 |
| plate_d15_across | 0.4236 | 0.8082 | 0.6132 | 0.887 |
| plate_d20_along | 0.392 | 0.7642 | 0.6069 | 0.834 |
| plate_d20_across | 0.3505 | 0.7296 | 0.6195 | 0.829 |
| plate_d30_along | 0.0951 | 0.5629 | 0.5252 | 0.746 |
| plate_d30_across | 0.0848 | 0.5629 | 0.522 | 0.73 |

## Height-map strategies

| Strategy | pose | cell mm | surface RMSE mm | main: cross-sections with data | main: depth ratio | main: depth >= 70 % | main: detected length | branch: detected | false groove mm² |
|---|---|---|---|---|---|---|---|---|---|
| 1 frame, plate view 30 cm | true | 1.4 | 0.483 | 1.0 | 0.605 | 0.3176 | 0.7484 | 0.344 | 47.04 |
| 1 frame, plate view 20 cm | true | 0.95 | 0.2239 | 0.9906 | 0.805 | 0.6761 | 0.827 | 0.557 | 0.0 |
| 8-frame burst, plate view 20 cm | true | 0.95 | 0.0928 | 0.9843 | 0.834 | 0.7642 | 0.8333 | 0.656 | 0.0 |
| 1 frame, plate view 10 cm | true | 0.5 | 0.0648 | 0.9906 | 0.893 | 0.7704 | 0.261 | 0.0 | 0.0 |
| 8-frame burst, plate view 10 cm, baseline along | true | 0.5 | 0.036 | 0.9906 | 0.909 | 0.827 | 0.695 | 0.541 | 0.0 |
| 8-frame burst, plate view 10 cm, baseline across | true | 0.5 | 0.0364 | 0.8428 | 0.903 | 0.6887 | 0.2642 | 0.0 | 0.0 |
| 4 tilted views 20 deg at 15 cm, bursts | true | 0.35 | 0.0387 | 0.9937 | 0.844 | 0.7421 | 0.8931 | 0.689 | 0.0 |
| 7 stations above the crack at 10 cm, baseline along, bursts | true | 0.25 | 0.0305 | 0.9937 | 0.948 | 0.8962 | 0.8491 | 1.0 | 0.0 |
| 7 stations above the crack at 10 cm, baseline across, bursts | true | 0.25 | 0.0307 | 0.9906 | 0.946 | 0.8333 | 0.5377 | 1.0 | 0.0 |
| 7 stations above the crack at 8 cm, baseline along, bursts | true | 0.25 | 0.0231 | 0.9906 | 0.965 | 0.8742 | 0.7736 | 1.0 | 0.0 |
| 7 stations at 10 cm, baseline along, 1 frame each | true | 0.25 | 0.0412 | 0.9937 | 0.953 | 0.8805 | 0.8019 | 1.0 | 0.0 |
| 7 stations above the crack at 10 cm, baseline along, bursts | error 0.5 mm, 0.2 deg per view | 0.25 | 0.1669 | 0.9906 | 0.958 | 0.9057 | 0.9025 | 1.0 | 0.88 |
| 7 stations above the crack at 10 cm, baseline along, bursts | error 0.5 mm, 0.2 deg per view, snapped to the plane | 0.25 | 0.0411 | 0.9906 | 0.952 | 0.8962 | 0.9434 | 1.0 | 1.06 |
| 7 stations above the crack at 10 cm, baseline along, bursts | error 1.0 mm, 0.5 deg per view | 0.25 | 0.3503 | 0.9937 | 0.976 | 0.9214 | 0.8994 | 0.557 | 9.5 |
| 7 stations above the crack at 10 cm, baseline along, bursts | error 1.0 mm, 0.5 deg per view, snapped to the plane | 0.25 | 0.0506 | 0.9874 | 0.958 | 0.8836 | 0.9497 | 1.0 | 17.12 |
| 7 stations above the crack at 10 cm, baseline along, bursts | error 2.0 mm, 1.0 deg per view | 0.25 | 0.6991 | 0.9937 | 1.007 | 0.9686 | 0.7673 | 0.344 | 12.12 |
| 7 stations above the crack at 10 cm, baseline along, bursts | error 2.0 mm, 1.0 deg per view, snapped to the plane | 0.25 | 0.0616 | 0.9969 | 0.951 | 0.8836 | 0.9434 | 0.984 | 47.25 |

