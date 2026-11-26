# Outline refinement on the saved real frames

`tools/refine_study.py`, refine scales [1.0, 2.0]. Decisions are the single-scale gate's; only the outline of accepted components changes.

| Frame | # | distance m | length mm before -> after | width mm before -> after | width px before -> after | share of the new outline inside the old |
|---|---|---|---|---|---|---|
| oct30/stop_00 | 1 | 0.2401 | 137.9 -> 146.5 | 3.29 -> 2.6 | 5.98 -> 4.71 | 0.928 |
| oct30/stop_02 | 1 | 0.2426 | 121.6 -> 125.5 | 6.13 -> 3.47 | 11.02 -> 6.23 | 0.998 |
| oct30/stop_03 | 2 | 0.2608 | 123.8 -> 184.0 | 4.48 -> 2.57 | 7.49 -> 4.29 | 0.765 |
| recordings/cam01_20261029T012940Z | 2 | 0.3598 | 171.4 -> 194.0 | 4.59 -> 3.15 | 5.56 -> 3.81 | 0.933 |
| recordings/preflight_20261029T012703Z | 2 | 0.3598 | 168.6 -> 190.0 | 4.61 -> 3.09 | 5.58 -> 3.74 | 0.92 |
