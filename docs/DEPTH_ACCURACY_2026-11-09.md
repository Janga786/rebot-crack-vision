# Depth and image accuracy: research and what was built, 2026-11-09

Branch `perception-depth-2026-11-09` (on top of `perception-overnight-2026-11-05`). Workstation only: no arm, no
camera, no safety setting touched, no weights or calibration changed. Every number comes from a script run today and
is labelled **synthetic** (rendered specimen), **saved real frames** (D405 frames already on disk) or **geometry**
(a formula, no sensor model). There are still **no real frames of the printed specimen**, so everything about a real
groove is synthetic; the real frames are flat paper.

## 1. What changed, in one table

| Weakness measured on 2026-11-05 | Technique | Result | Status |
|---|---|---|---|
| Length recall 0.69 at 30 cm, mask a few pixels fat, width +2 to +4 mm | Outline accepted cracks from a multi-scale probability map (`inference.refine_scales`) | synthetic, 140 frames: frames passing 43 → 79, main recall 0.798 → 0.931, centerline mean 0.508 → 0.306 mm, width bias +1.8..+3.3 → +0.05..+0.85 mm, false positives unchanged | built, off by default |
| Single-frame depth is noisy | Burst averaging in disparity (`depth_fusion.fuse_burst`) | saved real frames: 15 frames cut frame-to-frame noise to 0.27 of one frame (ideal 0.26); a spatial pattern of about 0.02 px does not average out | built |
| Groove depth reads shallow; groove verdict weak | Geometry of what stereo can see (`groove_visibility`) + views straight above the crack, baseline along it, fused into a height map (`depth_fusion.fuse_height_map`, `depth_groove`) | synthetic: groove depth recovered 0.33 of truth (1 frame, 30 cm) → 0.63 (20 cm) → 0.84 (burst, 10 cm) → 0.89 (7 stations at 10 cm); 92 % of the main crack found from depth alone with no false groove | built, needs the real print |
| Multi-view fusion needs a good camera pose | Plane snap (`depth_fusion.snap_to_plane`) | synthetic, 2 mm / 1° pose error per view: surface RMSE 0.70 → 0.06 mm | built |
| Flat lines pass; depth tail on flat print | Groove test on a fused burst (`crack_filter.analyse(depth_frames=n)`) | saved real frames, six flat lines at 0.34-0.36 m: the far tail shrinks (p90 0.55-1.83 → -0.21-0.90 mm); none reads "verified" with one frame or fused; synthetic: the crack at 30 cm goes unverified → verified (one burst) | built |

New tests: 29 (`test_depth_fusion`, `test_groove_visibility`, `test_depth_groove`, `test_multiscale_refine`).
`./env.sh pytest tests/`: **969 passed, 2 skipped** (both need a RealSense attached); `bash
scripts/synthetic_benchmark.sh --quick`: no regression against the stored baseline, so with the config as shipped the
pipeline's output is what it was; `bash scripts/safety/test_arm_guard.sh`: PASS (no safety code was touched).

## 2. What the literature and the vendor say (and how sure that is)

Two background searches; each item is tagged **[opened]** (the source was read), **[abstract]** or **[listing]**.

**The camera.**
- The D405 has an 18 mm baseline, no projector, global-shutter imagers, and takes colour from the left imager, so
  colour and depth share one viewpoint. Minimum distance is 7 cm at 848x480 and 10 cm at 1280x720. Default depth
  unit 0.1 mm. [opened: RealSense D400 datasheet 2026-03; librealsense `presets.cpp`]
- The ASIC matches with a 9x9 census window in every preset, and disparity is quantised to 0.032 px. [opened:
  `presets.cpp`; RealSense "projectors" paper] The simulator assumed 5 px; today's depth study uses 9 and reports the
  5 px result as a sensitivity.
- Intel's own description of the error: spatially smooth bumps that stay the same from frame to frame; filters
  should work in disparity. [opened: Keselman et al. 2017, arXiv:1705.05548] This is what §3 measures on our camera.
- A 7x7 census "merges gaps of less than 5 pixels" (same paper, for the older R200). No published figure for the
  D400's 9x9 window and no vendor guidance on baseline direction relative to a slot: **not found**.
- "Optimal depth resolution for the D405 is 848x480" is a support statement without data; the general tuning guide
  says higher resolution gives better precision. **Unresolved**; see §3.
- Independent D405 test at 12-20 cm: flat-plane accuracy down to 0.005 mm, but "step edges were not resolved" and
  filters "introduce strong smoothing". [opened: Burger et al. 2023, PMC10284995]

**Cracks.**
- 3D laser crack detection finds cracks >= 2 mm reliably and 1 mm only partly: a depth test should abstain, not
  reject, when the groove spans under about two depth samples. [abstract: Tsai & Li 2012; Tsai, Jiang, Wang 2012]
- "Descended pattern" detection on a height map (low-angle virtual light, then shape filtering): precision 92.4 %,
  recall 92.9 % on pavement. [abstract: Zhang, Wang, Ai 2017] `depth_groove` is the same idea with a median surface.
- Multi-scale test-time inference: 87.6 → 93.3 OIS on a set where most cracks are one pixel wide. [opened: König et
  al. 2021, arXiv:2008.06266] nnU-Net itself only mirrors at test time. [opened: nnU-Net v2 source]
- CNN crack masks are systematically too wide when trained on widened labels (mean width error 8-9 px against
  0.73 px with exact labels). [opened: Ma et al. 2024, Sensors 24(4):1068]
- Averaging over many frames from one pose leaves a fixed pattern; moving the camera between frames makes it
  average out. [opened: Keselman et al. 2017]

Not built from that list: an erf-profile sub-pixel width fit (Steger 1998; Trujillo-Pino 2013), Bayesian fusion of
image probability and groove likelihood (Chen et al. 2022). The refinement in §4 removed most of the width bias
first; the profile fit is the next step if the real print still shows one.

## 3. Depth from more than one frame

**Saved real frames** (`tools/depth_fusion_study.py`, eight still recordings; the n-frame fused depth against the
fused other half of the same recording, with the reference's noise removed):

| Frames averaged | 848x480, 20 distance bins: noise relative to one frame (median, range) | ideal 1/sqrt(n) |
|---|---|---|
| 2 | 0.72 (0.53-0.94) | 0.71 |
| 4 | 0.54 (0.39-0.74) | 0.50 |
| 8 | 0.38 (0.31-0.59) | 0.35 |
| 15 | 0.27 (0.19-0.35) | 0.26 |

At 1280x720 (two 300-frame recordings): 0.18 at 30 frames, 0.10 at 120 (ideal 0.18, 0.09).

- So the frame-to-frame noise is independent and averages as theory says. **But** the plane residual on 16 px
  tiles barely moves when all 30 frames are fused: 0.32-0.41 → 0.26-0.32 mm at 0.35 m (0.018-0.019 px of
  disparity), 0.06-0.09 → 0.06 mm at 0.10 m. That remainder is the fixed spatial pattern plus the paper's own
  unevenness, so it is an upper bound. `depth_fusion` carries it as `fixed_pattern_px = 0.020`.
- Practical reading: **8 to 15 frames per pose is the useful burst**; beyond that only moving the camera helps.
- At 10 cm the 0.1 mm depth unit is 0.07 px of disparity (848x480), twice one disparity level: the recorded depth
  is coarser than the sensor. A smaller depth unit (`rs.option.depth_units`) would fix that; untested here.
- **1280x720 against 848x480 is undecided.** In the saved recordings the far background reads 5.35 mm sigma at
  0.54 m in 1280x720 and 5.7-6.1 mm at 0.53-0.56 m in 848x480, different scenes; at 0.10 m both are limited by the
  depth unit. No evidence here of the 1.5x gain that equal disparity noise would give. It needs the same plate
  at both settings (§6).

**Synthetic** (`tools/depth_benchmark.py`, plate-centred views, 8-frame bursts, 9 px matcher window): surface depth
rms 1 → 8 frames: 0.13 → 0.08 mm at 10 cm, 0.32 → 0.22 mm at 20 cm, 0.68 → 0.50 mm at 30 cm; crack pixels with a
depth value 43 → 55 % at 10 cm, 69 → 82 % at 20 cm. (That dropouts differ from frame to frame is an assumption.)

## 4. Outline refinement (image accuracy)

`LivePredictor.predict_probs_multiscale` runs the same network on the frame and on the frame enlarged 2x, and
averages the two probability maps. `crack_filter.refine_accepted` then replaces the outline of each **accepted**
component with the multi-scale one; rejected components and a 3 px guard around them are never entered. Every gate
still measures the single-scale map, so no decision can change and no threshold is re-tuned.

| Synthetic, 140 frames | Default | With `inference.refine_scales: [1.0, 2.0]` |
|---|---|---|
| Frames passing all criteria | 43 | **79** |
| Main / branch length recall | 0.798 / 0.765 | **0.931 / 0.923** |
| Main centerline mean / p95 mm | 0.508 / 1.329 | **0.306 / 0.888** |
| Mask IoU / F1 (1 mm tolerance) | 0.612 / 0.904 | 0.792 / 0.978 |
| Width bias by true width (< 1, 1-2, 2-3, > 3 mm) | +2.28, +3.28, +2.75, +1.84 mm | **+0.71, +0.85, +0.48, +0.05 mm** |
| False positives surviving / candidates | 10 / 39 | 10 / 39 (unchanged by construction) |
| Time per frame | 306 ms | 655 ms |

By distance (plain sweep): main recall 0.982 / 0.956 / 0.879 / 0.690 → 0.986 / 0.982 / 0.967 / 0.900 at 10 / 15 /
20 / 30 cm; frames passing 5 / 15 / 9 / 0 → 5 / 15 / 18 / 7 of 18. With the band-plane lift as well: 75 passing,
recall 0.917, path points valid 100 %, height error 0.088 mm.

**Saved real frames** (`tools/refine_study.py`): all five accepted crack components stay accepted; their outlines
get thinner and longer:

| Frame | distance | length mm | width mm |
|---|---|---|---|
| Oct 30 stop 0 | 0.24 m | 137.9 → 146.5 | 3.29 → 2.60 |
| Oct 30 stop 2 | 0.24 m | 121.6 → 125.5 | 6.13 → 3.47 |
| Oct 30 stop 3 | 0.26 m | 123.8 → 184.0 | 4.48 → 2.57 |
| recording 10-29 01:29 | 0.36 m | 171.4 → 194.0 | 4.59 → 3.15 |
| recording 10-29 01:27 | 0.36 m | 168.6 → 190.0 | 4.61 → 3.09 |

There is no truth for the paper print's width, so the real frames show "thinner and longer", not "more accurate".

**What did not work: letting the gate itself run on the multi-scale map** (`inference.scales`). Synthetic numbers
are as good (45 of 72 sweep frames pass, false positives 6 → 2), but on the saved Oct 30 frames the mean of two maps
lowers a component's mean probability: the crack at stop 3 falls from 0.883 to 0.780, under the 0.8 gate, and is
rejected. Enlarging alone (scale 2 or 1.5 without scale 1) breaks the caption into shorter pieces, one of which
passes the text veto at stop 1. The gate's thresholds were set on single-scale maps. That option exists and is
documented as not recommended.

## 5. What stereo can see of a groove (geometry, then synthetic)

`crackvision.groove_visibility` (exact for a rectangular slot, tested against a brute-force line-of-sight check).
An imager that is off to one side of the groove loses a strip of floor `depth x sideways offset / height` wide; two
imagers lose the union; then the strip left must cover about five pixels (the one assumption, from the R200 paper).

| Distance | 3 mm deep: straight above, baseline along | baseline across | 20 mm to the side | 9 mm deep: above, along | across | 20 mm to the side |
|---|---|---|---|---|---|---|
| 0.07 m | 0.84 mm | 1.59 | 1.73 | 0.91 mm | 3.06 | 3.34 |
| 0.10 m | 1.18 mm | 1.70 | 1.80 | 1.25 mm | 2.77 | 2.97 |
| 0.15 m | 1.75 mm | 2.10 | 2.16 | 1.82 mm | 2.84 | 2.97 |
| 0.20 m | 2.33 mm | 2.58 | 2.63 | 2.40 mm | 3.15 | 3.25 |
| 0.30 m | 3.47 mm | 3.64 | 3.67 | 3.54 mm | 4.03 | 4.10 |

(narrowest groove whose floor can be measured). Three consequences:
1. **Depth of the crack is a close-range measurement.** At 30 cm only a groove wider than 3.5 mm shows its floor;
   `crack_01` is 0.6-4.9 mm wide (median 3.1 mm), 2-11.7 mm deep.
2. **Look straight down the groove with the stereo baseline along it.** With the baseline across a 9 mm deep groove
   the limit at 7-10 cm is 2.8-3.1 mm instead of 0.9-1.25 mm.
3. A groove narrower than the limit returns the rim's depth, so "no groove seen" means nothing for a thin line.
   `depth_groove.resolvable_width_mm` gives the width below which a depth test must abstain.

**Synthetic check** (height map from the given views, scored against the STL's own heightmap; "depth ratio" =
measured groove depth / true depth along the main crack, median):

| Views | Surface RMSE mm | Depth ratio | Main crack with >= 70 % of its depth | Main crack found from depth alone | Branch found | False groove area |
|---|---|---|---|---|---|---|
| 1 frame, plate view 30 cm | 0.485 | 0.33 | 3 % | 61 % | 26 % | 35 mm² |
| 1 frame, plate view 20 cm | 0.227 | 0.63 | 39 % | 78 % | 31 % | 0.9 mm² |
| 8-frame burst, plate view 20 cm | 0.099 | 0.61 | 40 % | 81 % | 30 % | 0.9 mm² |
| 8-frame burst, plate view 10 cm, baseline along | 0.051 | 0.84 | 70 % | 60 % | 12 % | 0 |
| same, baseline across | 0.051 | 0.81 | 60 % | 34 % | 0 % | 0 |
| 4 views tilted 20° at 15 cm, bursts | 0.058 | 0.75 | 53 % | 77 % | 39 % | 0 |
| **7 stations straight above the crack at 10 cm, baseline along, bursts** | **0.048** | **0.89** | **86 %** | **92 %** | **72 %** | **0** |
| same, baseline across | 0.048 | 0.88 | 75 % | 62 % | 61 % | 0 |
| same at 8 cm, baseline along | 0.041 | 0.92 | 85 % | 85 % | 74 % | 0 |
| 7 stations, 1 frame each | 0.055 | 0.89 | 82 % | 73 % | 62 % | 0 |

With a 5 px matcher window instead of 9 the depth ratios rise (0.63 → 0.81 for one frame at 20 cm, 0.89 → 0.95 for
the stations) and the order of the strategies stays the same.

**Pose error** (the seven stations, each pose wrong by a random amount; an imperfect hand-eye calibration):

| Pose error per view (1 sigma) | Surface RMSE mm | with plane snap | False groove area mm² (with snap) |
|---|---|---|---|
| none | 0.048 | - | 0 |
| 0.5 mm, 0.2° | 0.169 | 0.051 | 0.7 |
| 1 mm, 0.5° | 0.351 | 0.056 | 12.9 |
| 2 mm, 1° | 0.698 | 0.062 | 46.8 |

Plane snap removes the height and tilt error from each view's own depth; the sideways error stays and smears the
groove (the "false" area is the real groove drawn more than 1 mm from where it is). So multi-view depth needs the
sideways pose good to about 0.5 mm: the validated hand-eye result, or the fiducials.

## 6. What to do at the bench (adds to step 6 of `LAB_RUNBOOK_2026-11-05.md`, arm off)

> 2026-11-12: with the camera on the arm it cannot come closer than ~17 cm to the plate (the fingertip sits 13.8 cm
> along its view; gripper_link stays above the guard floor). The arm-held test at 20-30 cm is
> `scripts/crack_pipeline.sh depth CASE` ([LAB_SESSION_2026-11-12.md](LAB_SESSION_2026-11-12.md) job 2); the 12 cm
> captures below need the camera on a tripod, i.e. off its mount: do them before a hand-eye calibration, never after.

Plate flat, camera on a tripod **12 cm** above the plate centre looking straight down, the crack running along the
image's long side, all four corner holes in view. One short run per still view; the tool fuses a run's frames.

```bash
./env.sh python scripts/capture_live.py --session specdepth_a --seconds 3 --all-frames --no-model
# slide the plate about 15 mm across the crack, repeat as specdepth_b, _c, _d (four or five views)
./env.sh python scripts/capture_live.py --session specdepth_hd --seconds 3 --all-frames --no-model --hd   # same pose as _a
./env.sh python scripts/capture_live.py --session specdepth_turned --seconds 3 --all-frames --no-model   # plate turned 90°
./env.sh python tools/depth_benchmark.py --real data/captures/specdepth_[a-d]/run_001
./env.sh python tools/depth_benchmark.py --real data/captures/specdepth_hd/run_001 --tag hd
./env.sh python tools/depth_benchmark.py --real data/captures/specdepth_turned/run_001 --tag turned
```

What each answers (results in `evidence/perception/depth-2026-11-09/depth_benchmark_real*.md`):
- **`registration failed`**: a hole is out of view or in shadow; nothing is scored. Raise the camera a little.
- **Surface RMSE** against the STL: the synthetic burst gives 0.05 mm at 10 cm. The print's own error (0.12 mm
  layers, warp) is in this number, so 0.1-0.2 mm would still be a good camera.
- **Depth ratio and "found from depth alone"** for the main crack: synthetic 0.84 and 60 % from one view, 0.89 and
  92 % from several. Far lower means the real matcher needs more than five floor pixels: then move closer.
- **`_turned` against `_a`**: the baseline-direction effect (synthetic: 34 % against 60 % found).
- **`_hd` against `_a`**: whether 1280x720 is worth it (surface RMSE, depth ratio).
- **False groove area**: should be near 0; pits and spalls are under 1 mm deep.

Then, with the frames from step 6 proper, add `--set inference.refine_scales=[1.0,2.0]` to the
`specimen_benchmark.py` line: recall and width error with and without it on the real print decide whether it goes
into the pipeline's scan stage.

## 7. Limits and open points

1. **No real groove has been measured.** The geometry is exact; the "five pixels" and everything in the simulated
   matcher are assumptions. §6 is the test.
2. **Refinement is not wired into the arm pipeline** (`crack_trace` search/scan). It is used by the offline
   benchmark and tools through `inference.refine_scales`. Wiring it into the scan stage is a few lines, and
   should follow the real-print result.
3. **Stations above the crack are not planned for the arm.** `groove_visibility.best_view` gives the camera pose;
   turning those into reachable, guard-checked scan poses (camera 8-10 cm from the plate, with the gripper floor
   that kept the board at 22 cm on 2026-11-05) is not done. On the table the wrist camera may not get that close.
4. **Depth-only detection is a height-map tool**, not part of the gate. In the gate, the fused burst only changes
   the groove test's noise threshold and its input depth.
5. Camera settings were researched, not changed: a smaller depth unit, the High Accuracy preset, and the amplitude
   factor are candidates for an A/B at the bench (`rs.option.depth_units`, `rs.option.visual_preset`), by hand in
   realsense-viewer first. Support says presets "are not optimized for D405 specifically".
6. The 140-frame regression set still uses the 5 px matcher window; only today's depth study uses 9. Re-rendering
   it would move the overnight report's groove numbers and the stored baselines.

## Sources

Opened: Keselman, Woodfill, Grunnet-Jepsen, Bhowmik 2017, "Intel RealSense Stereoscopic Depth Cameras",
arXiv:1705.05548. Grunnet-Jepsen & Tong, "Depth Post-Processing for Intel RealSense D400 Depth Cameras" (white
paper). RealSense "Tuning depth cameras for best performance" and "projectors" papers; D400 series datasheet
(2026-03); librealsense `src/ds/advanced_mode/presets.cpp` and `src/proc/temporal-filter.h`. König, Jenkins,
Mannion, Barrie, Morison 2021, "Optimized Deep Encoder-Decoder Methods for Crack Segmentation", arXiv:2008.06266.
Ma et al. 2024, Sensors 24(4):1068. Meister et al. 2012, "When Can We Use KinectFusion for Ground Truth
Acquisition?". Burger et al. 2023 (PMC10284995). nnU-Net v2 source.
Abstract only: Tsai & Li 2012, J. Transp. Eng. 138(5); Tsai, Jiang, Wang 2012 (RILEM); Zhang, Wang, Ai 2017,
J. Comput. Civ. Eng. 31(4); Kim et al. 2021, Struct. Health Monit. 20(2); Chen et al. 2022 (ECCV, arXiv:2104.02904).
Listing only: Steger 1998, IEEE TPAMI 20(2); Trujillo-Pino et al. 2013, Image Vis. Comput. 31.
