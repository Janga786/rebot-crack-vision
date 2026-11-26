# Crack detection on the 12 real 11-11 frames of the printed plate (tools/specimen_benchmark.py --real)

Specimen settings (groove filter on, band_plane lift). 'before' = the code before 2026-11-12 (no outline refinement, groove vs the least-squares ring plane); 'now' = refine_scales [1.0, 2.0] + the dominant-surface groove test. Registration: outline-first (12/12).

| frame | before: centreline mean / p95 mm | recall | F1 | now: centreline mean / p95 mm | recall | F1 | camera groove depth read / true mm |
|---|---|---|---|---|---|---|---|
| scan_print02 | 0.78 / 1.804 | 0.5271 | 0.5816 | 0.475 / 1.125 | 0.7903 | 0.8271 | 1.116 / 9.692 |
| scan_spec02 | 0.59 / 1.23 | 0.7475 | 0.791 | 0.541 / 1.087 | 0.813 | 0.7996 | 1.365 / 9.633 |
| scan_spec03 | 0.831 / 2.07 | 0.5743 | 0.6113 | 0.526 / 1.221 | 0.7607 | 0.824 | 1.618 / 9.681 |
| scan_spec04 | 0.685 / 1.657 | 0.6222 | 0.6341 | 0.454 / 0.985 | 0.8432 | 0.8506 | 1.583 / 9.684 |
| stop_spec01_0 | 0.786 / 1.797 | 0.5113 | 0.6209 | 0.513 / 1.141 | 0.7935 | 0.8473 | 0.959 / 9.633 |
| stop_spec02_0 | 0.779 / 1.888 | 0.5233 | 0.5861 | 0.424 / 1.001 | 0.8571 | 0.8694 | 0.894 / 9.633 |
| stop_spec03_0 | 0.846 / 1.939 | 0.5113 | 0.5778 | 0.425 / 0.931 | 0.8866 | 0.8752 | 0.889 / 9.642 |
| stop_spec03_1 | 0.759 / 1.645 | 0.556 | 0.6544 | 0.457 / 1.228 | 0.8073 | 0.8064 | 1.209 / 9.644 |
| stop_spec03_2 | - / - (rejected: raised) | 0.0 | 0.0 | 0.403 / 0.952 | 0.8678 | 0.7807 | 1.523 / 9.922 |
| stop_spec04_0 | 0.84 / 1.77 | 0.5 | 0.573 | 0.495 / 1.094 | 0.8149 | 0.859 | 0.94 / 9.653 |
| stop_spec04_1 | 0.791 / 1.742 | 0.5183 | 0.6425 | 0.479 / 1.199 | 0.779 | 0.7806 | 1.558 / 9.739 |
| stop_spec04_2 | - / - (rejected: raised) | 0.0 | 0.0 | 0.395 / 0.914 | 0.8476 | 0.7951 | 1.817 / 9.9 |

Pass criteria (config/specimen_eval.yaml) need recall >= 90 %: not met on any frame (the thinnest, 0.6 mm, ends of the main crack are not found at 13-24 cm). One off-plate false positive survives in scan_spec04 in both versions.

## Refinement scales (12 frames, mean over frames)

| refine_scales | centreline mean | p95 | recall (min) | F1 | precision | pipeline ms/frame (scan_spec04) |
|---|---|---|---|---|---|---|
| [1, 2] | 0.466 mm | 1.073 mm | 0.822 (0.761) | 0.826 | 0.766 | 1666 |
| **[1, 2, 3]** (in force) | **0.445 mm** | **0.982 mm** | **0.864 (0.803)** | 0.838 | **0.826** | 2531 |
| [1, 3] | 0.453 mm | 1.016 mm | 0.853 (0.806) | 0.845 | 0.814 | 1858 |

The off-plate "false positive" in scan_spec04 is the crack's own groove continuing over the plate's edge onto its side
face (attached to the crack's start): it is scored as off-plate because it lies past the plate's x = 0.

## Mirroring TTA on top (crack_filter.tta), 10 of the 12 frames

centreline 0.445 -> 0.446 mm, p95 0.982 -> 0.977 mm, recall 0.864 -> 0.866, precision 0.826 -> 0.854: no material
gain for twice the model time, and the gate's thresholds were measured without TTA: left OFF.

## Groove filter margin on the real crack (crack_filter, specimen mode)

On all 12 frames the accepted main crack is "unverified_narrow": the camera reads 0.06-0.55 mm of a ~10 mm groove
(median), and only its dark width (4.2-6.7 px at 15-25 cm) below `groove_min_dark_width_px` kept it from the "flat"
verdict, which REJECTS it (no_groove). The threshold was 7 px (from the synthetic stereo model); at 15 cm the crack
was already 6.7 px. Raised to 14 px in config/project.yaml (2026-11-12).
Cost of the 14 px setting on the synthetic set (140 frames, groove filter on): shadow-line candidates that survive go
from 3 to 5 of 9 (the 7 px "flat" verdict rejected them by depth, which the SIMULATED camera resolves); text 0/8,
tape 2/8 and cables 0/3 unchanged. On the 12 real frames: no extra false positive. Real evidence over synthetic:
the real D405 does not resolve a groove of that width, so the "flat" verdict below 14 px rejects real cracks too.
