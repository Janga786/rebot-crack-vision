# Overnight perception build, 2026-11-04 night to 2026-11-05

Branch `perception-overnight-2026-11-05` in rebot-capstone (local only, not pushed; nothing pushed to
rebot-crack-vision). Workstation only: the arm never moved, no motor bus was opened, no camera was attached, and no
guard limit, joint limit, torque cap or preflight check was changed. Tomorrow's checklist:
[LAB_RUNBOOK_2026-11-05.md](LAB_RUNBOOK_2026-11-05.md).

Every number below comes from a script run tonight and carries one of three labels: **synthetic** (the rendered
specimen), **saved real frames** (D405 frames already on disk), **live** (none tonight).

## 1. What was built

| | What | Status | Where |
|---|---|---|---|
| P0-a | Repo sync, test baseline, Oct 30 re-run, per-component table, depth noise | done | §2, `tools/validate_saved_frames.py`, `tools/measure_depth_noise.py`, `evidence/perception/overnight-2026-11-05/` |
| P0-b | Dropout-safe capture tool | done, 50 tests; **not yet run on the real camera** | `scripts/capture_live.py`, `docs/camera/CAPTURE_LIVE.md` |
| P0-c | Hand-eye kit: board, poses, capture, solver, offline proof, validation | done, 53 tests; **not yet run on the arm** | `scripts/handeye.sh`, `docs/calibration/HANDEYE_KIT.md` |
| P1-b | Synthetic D405 renderer of `crack_01.stl`, 140-frame set | done | `crackvision.synth_d405`, `tools/make_synthetic_set.py` |
| P1-a | Specimen evaluation harness | done, 15 tests | `crackvision.specimen_eval`, `tools/specimen_benchmark.py`, `config/specimen_eval.yaml` |
| P2 | Crack to 3D path on the surface, planner's format | done, 8 tests; opt-in flag | `crackvision.crack_path3d`, `path3d.lift_method` |
| P3 | Printed-text veto, groove test | done, 15 tests; text veto on, groove filter off by default | `crackvision.text_veto`, `crackvision.crack_filter` |
| P4 | Multi-frame consistency | done, 6 tests; helps recall and flicker, not centerline accuracy | `crackvision.multiframe`, `tools/multiframe_benchmark.py` |
| P5 | Trace dry run over the specimen | prepared and rehearsed in simulation; not run | `tools/make_specimen_trace.py`, `config/motion/specimen_trace.yaml` |
| Stretch | Fine-tuning dataset | dataset generated, **no training** | `tools/make_finetune_dataset.py`, §8 |
| | One-command regression | done | `bash scripts/synthetic_benchmark.sh [--quick]` |

Tests at the end of the night: `./env.sh pytest tests/` **940 passed, 2 skipped** (758 passed, 3 skipped before; both
skips need a RealSense attached), and `bash scripts/safety/test_arm_guard.sh` 203 passed, PASS.

## 2. P0-a: sync and validation of what existed

**Sync.** `rebot-capstone` main (7e2c12c) lacked nine commits that existed on rebot-crack-vision or on capstone's own
`specimens` branch. They came in by one merge commit (540e7ea) on this branch; main is untouched:
796d107 crack gate, 8e0e9d4 first-run commands, fb48a5b gravity model, 3df8cd4 J4 tuning, 5eb807a readiness audits,
4418f0b guard approval, b715ec9 the Oct 30 run, 6e065d6 two videos, ec08171 specimen generator and evaluator.

**Existing tests.** 758 passed, 3 skipped before any change. One trivial fix: `trimesh==5.2.0` is pinned in
`requirements-core.txt` but was not installed, so `tests/test_specimens.py` was skipped whole; installed with
`pip install --no-deps`, 25 more tests pass.

**Oct 30 search, re-run offline** (saved real frames; one saved frame per stop, so without the burst vote the run
used). `search_result.json` is reproduced: the same components accepted at all four stops, the same pick, targets
within 0.10-0.30 mm (pose from the runner's CSV), best stop 1.

| Stop | # | What (by eye) | 1 mean p (>= 0.8) | 2 length / width mm (>= 10 / <= 10) | 3 plane rms / offset mm, tilt (<= 3 / 5, <= 60°) | 4 distance m (0.07-0.5) | 5 ridge fraction (>= 0.5) | Result on Oct 30 |
|---|---|---|---|---|---|---|---|---|
| 0 | 1 | crack | 0.895 | 137.9 / 3.29 | 0.49 / -0.13, 20.4° | 0.240 | 1.000 | accepted, **picked** (touches the image edge) |
| 0 | 2 | wire at the table edge | 0.830 | 74.3 / 5.16 | **3.91** / -1.23, 37.5° | 0.215 | 0.947 | rejected: depth_step |
| 0 | 3 | caption text | 0.897 | 135.9 / 7.09 | 1.74 / 0.77, 18.4° | 0.268 | 1.000 | accepted |
| 1 | 1 | caption text | 0.893 | 151.6 / 6.39 | 1.29 / 0.24, 18.1° | 0.254 | 0.957 | accepted, **picked; the search's final pick** |
| 2 | 1 | crack | 0.883 | 121.6 / 6.13 | 0.50 / 0.11, 19.2° | 0.243 | 1.000 | accepted (touches the edge) |
| 2 | 2 | caption text | 0.895 | 133.9 / 7.74 | 1.69 / 0.22, 22.8° | 0.264 | 1.000 | accepted, **picked** |
| 3 | 1 | upper edge of the photo | **0.767** | 78.5 / 4.13 | 1.35 / -0.80, 15.2° | 0.232 | 0.992 | rejected: low_confidence |
| 3 | 2 | crack | 0.883 | 123.8 / 4.48 | 0.43 / 0.01, 19.6° | 0.261 | 1.000 | accepted (touches the edge) |
| 3 | 3 | caption text | 0.887 | 136.2 / 7.16 | 1.80 / -0.62, 22.6° | 0.285 | 1.000 | accepted, **picked** |

**Why the caption passed all five.** At 0.58 mm per pixel a 2 mm line of print is a continuous-looking dark stripe
on flat white paper: the model gives it p 0.89-0.90; it is 134-152 mm long and 6.4-7.7 mm "wide" (the model's mask is
fatter than the letters); it lies in the sheet's plane (residual 1.3-1.8 mm); it is 25-29 cm away; and it is darker
than its surroundings on 96-100 % of its length. It was flagged `joint_like` at stops 0-2, but that flag does not
reject. It then won the ranking at stops 1-3 because the search prefers components that do not touch the image
edge, and the crack touched it at every stop. Full table with the other saved frames:
`evidence/perception/overnight-2026-11-05/before/components.md`.

**D405 depth noise** (saved real frames: nine still 30-frame recordings and the four Oct 30 stops).

| Distance | Per-pixel temporal sigma (median) | Model 5.46 mm/m² × z² |
|---|---|---|
| 0.096 m | 0.083 mm | 0.050 |
| 0.111 m | 0.102 mm | 0.067 |
| 0.327 m | 0.666 mm | 0.583 |
| 0.372 m | 0.713 mm | 0.756 |
| 0.420 m | 0.818 mm | 0.963 |

- Fit: **sigma_z = 5.46 mm/m² × z²** (0.12 mm at 15 cm, 0.22 at 20, 0.34 at 25, 0.49 at 30), equal to 0.044 px of
  disparity. Single-frame plane residual on 16 px tiles: 0.18-0.52 mm at 24-37 cm.
- Depth is quantised in disparity: steps of 0.16 mm at 20 cm, 0.24 at 25, 0.35 at 30 (fb = 7.98 px·m, 32 sub-pixel
  levels).
- The error is smooth over about 8 px (correlation 0.87 at 4 px, 0.59 at 8 px along columns), so averaging
  neighbouring pixels helps far less than their count suggests. It is uncorrelated from frame to frame.
- **Gap:** no saved real depth between 0.15 and 0.25 m, the range that matters most; one outlier bin (0.30 m, 1704 px,
  1.48 mm). The renderer and every depth threshold use this fit.

## 3. P1: synthetic benchmark (all numbers synthetic)

`crack_01.stl` is a 0.2 mm heightmap mesh, so it is ray-cast exactly as a height field with the saved D405
intrinsics (Open3D is not installed; adding it to the pinned env was not worth it). 140 frames: a sweep (10 / 15 /
20 / 30 cm × tilt 0 / 15 / 30° × rotation 0 / 90 / 180° × two lights), hard negatives (caption text on a sheet,
bright line, tape seam, cable, shadow edge, all together), caption-centred views, and bursts. Depth carries the
measured noise, quantisation and correlation; the invalid-pixel model (occlusion from the second imager, a 5 px
matcher window, dark dropouts) is an **assumption** until the real print is measured.

Harness sanity: the true mask scored through the true pose gives IoU 1.000 and F1 1.000; an empty mask gives 0.
Registration from the four fiducial holes: 117 of 140 frames register, **none to a wrong pose** (rotation error
<= 0.22°, plate-centre error <= 0.57 mm, reprojection 0.27 px mean). The 23 refusals: the plate does not fit the
view at 10 cm turned 90° (6), a hole in shadow or with weak contrast (17). A refused frame is not guessed.

**Before and after P3**, 140 frames:

| Pipeline | Frames passing all criteria | False positives surviving | Crack components rejected | Main length recall | Main centerline mean / p95 mm | Mask F1 (1 mm tolerance) |
|---|---|---|---|---|---|---|
| Before (gate as on Oct 30) | 43 | **20** | 2 | 0.798 | 0.508 / 1.329 | 0.904 |
| Text veto on (**today's default**) | 43 | **10** | 2 | 0.798 | 0.508 / 1.329 | 0.904 |
| + groove filter | 44 | **4** | 2 | 0.798 | 0.508 / 1.329 | 0.904 |
| + groove filter, unverified also rejected | 44 | **0** | 28 | 0.677 | 0.438 / 1.173 | 0.759 |

False positives by what they lie on (candidates → survivors):

| | Before | Text veto | + groove | + strict |
|---|---|---|---|---|
| Caption text | 8 → 5 | 8 → **0** | 0 | 0 |
| Tape seam | 8 → 7 | 8 → 2 | 2 | 0 |
| Plate's own cast shadow on the table | 9 → 5 | 5 | 2 | 0 |
| Cable on the plate | 3 → 2 | 2 | **0** (`raised`) | 0 |
| Other table / plate side | 11 → 1 | 1 | 0 | 0 |

By distance (plain sweep, text veto on): main length recall 0.982 / 0.956 / 0.879 / 0.690 at 10 / 15 / 20 / 30 cm;
main centerline mean 0.25 / 0.42 / 0.42 / 0.66 mm; frames passing 5 / 15 / 9 / 0 of 18. Of the 97 failing frames, 79
fail on length recall (the model misses the 0.6-1 mm ends beyond 15 cm), 27 on registration, 25 on centerline p95, 10
on a surviving false positive. Detected width is too large, and more so with distance: +0.3 to +0.5 mm at 10 cm,
+1.9 to +2.6 mm at 20 cm, +2.7 to +4.2 mm at 30 cm (the model's mask is a few pixels fat). Runtime per frame: model
57 ms, gate 30-93 ms, path stage about 130-400 ms (the existing pure-Python graph code); registration 0.17 s.

## 4. P2: crack to 3D path

Most of this chain already existed (`skeleton_graph`, `paths`, `lift3d`, `path3d`, `tool_waypoints`); the planner's
input is the `crackvision.paths3d/1` document and that is unchanged. What was added is a second lifting method behind
`path3d.lift_method` (default `annulus` = as before; `band_plane` = new): a RANSAC plane through the depth in a band
beside the crack, per 24 mm window, with each centerline ray intersected with it; width measured on that plane;
groove depth reported separately.

| Synthetic, 140 frames | Path points with a valid 3D point | Height above the plate's top, mean | Normal error, mean |
|---|---|---|---|
| Existing lift (3-8 px ring) | 77 % (59 % at 10 cm) | 0.52 mm | 7.1° |
| Band plane | **100 %** | **0.085 mm** | **0.79°** |

The existing ring falls inside a wide crack at close range, which is why it loses points at 10 cm. Cost: length recall
0.798 → 0.778 from the 2 mm spur pruning. Groove depth reads 2.3-3.0 mm shallow in the simulated camera (mean error
2.7-3.7 mm), and 25-49 % of crack pixels have no depth: treat groove depth as a lower bound.

## 5. P3: printed text and depth-based rejection

**Text veto (on by default).** OCR is not possible here: the letters are 3-4 px tall. What separates print from a
crack at this scale is that its darkness is interrupted at letter and word spacing along a straight row.

| Saved real frames | Interruptions per row height | Verdict |
|---|---|---|
| Caption text, 9 components (Oct 30 stops, bench, recordings) | 0.60-1.24 | all rejected `text_like` |
| Crack print, 8 components | 0.00-0.19 | none rejected |

Threshold 0.40. On the Oct 30 frames: before, the caption is picked at stops 1-3 and is the final pick; after, it is
rejected at all four stops, the crack is accepted at stops 0, 2, 3 (it was not in view at stop 1), and the search's
pick becomes the crack at stop 0. A test replays this on the saved frames. The classical text-region detector (rows
of small blobs) found the caption in only 3 of 6 real views, so it is kept as an option and off.

**Groove filter (off by default, `crack_filter.groove_filter`).** Verdict per component from its interior's offset
behind the surrounding plane, threshold 3 × the measured noise at that distance, at least 1 mm: `verified`, `flat`
(rejected as `no_groove` when on), `raised` (rejected), or `unverified` (too narrow or no depth: flagged
`depth_unverified`, kept). Synthetic sweep: the crack is verified in all 18 frames at each of 10, 15 and 20 cm; at
30 cm it is verified in 10 of 18 and unverified (kept) in 8. On the real paper frames nothing is a groove, as expected, with one
exception worth knowing: **the flat caption at Oct 30 stop 0 reads as a verified groove** (2.7 mm tail at a 1.2 mm
threshold). Depth on thin dark print is worse than the noise model says. The thresholds need the real specimen.

## 6. P4: multi-frame consistency (synthetic)

| Sequence | Single frame (mean) | Fused, confirmed |
|---|---|---|
| Same pose, 5 frames, 15 / 20 / 30 cm: centerline xy error | 0.272 / 0.514 / 0.787 mm | 0.272 / 0.513 / 0.779 mm |
| Same pose: height error | 0.035 / 0.068 / 0.190 mm | 0.025 / 0.029 / 0.144 mm |
| Same pose, all negatives: false centerline points | 15.2 per frame | 0 |
| 18 poses at 15 and 20 cm (pose from the fiducials): main / branch recall | 0.853 / 0.776 | 0.931 / 0.961 |
| Same: centerline xy error | 0.403 mm | 0.433 mm |
| 18 poses, each pose wrong by 5 mm and 2° (stand-in for an uncalibrated mount) | - | nothing confirmed; with 12 mm slack: 1.5 mm xy, 4.5 mm height |

Honest reading: confirmation removes flicker and combining poses recovers missing length, but **the recursive filter
does not reduce the centerline's sideways error**, because that error is the same in every frame from one pose.
Across poses it only works with a good camera pose (fiducials, or a validated hand-eye result), not with the CAD
transform.

## 7. P0-b, P0-c, P5 in brief

- **Capture tool** (`scripts/capture_live.py`): saves each frame atomically at once, reconnects with backoff, logs
  every dropout, re-checks the USB type after every reconnect, reads the arm pose only from the runner's state file.
  Dry run on a replayed real recording with simulated dropouts: two reconnects after 1.5 s each with the frame
  numbering continuous, and a third dropout in progress when the 14 s run ended. This env's OpenCV has no window, so the preview is a browser page (port 8091).
- **Hand-eye kit.** Board: 6×6 ChArUco, 30 mm squares, 50 mm check square. 18 solve + 4 validation poses; worst J2
  gravity torque 3.26 N·m (33 % of the cap; I recomputed it independently), predicted J2 sag <= 28 mrad, all five
  trajectory files rehearsed at x1 and x2 (I re-ran them: completed, guard pre-flight OK). Solver: all five methods in
  numpy because this env's OpenCV 5 has no `calibrateHandEye`; they match OpenCV 4.13's to 1e-12 mm. Synthetic
  recovery of a hidden transform (6 seeds, mean / max): 0.10 / 0.17 mm with image noise only, 0.39 / 0.82 mm and
  0.12 / 0.18° with 1 mrad joint noise, 0.61 / 1.15 mm with unknown joint offsets; the CAD prior was 5.1 mm and 2.8°
  off. Validation spread in those runs: 1.3-1.8 mm, against 12.5-18.9 mm under CAD, so the pass line is 3 mm.
  The result goes to a new file; `calibration.end_effector` in `config/project.yaml` selects it (CAD by default).
- **Trace dry run.** 240 plate placements planned; J2 gravity peak ranges 4.74-12.06 N·m and 53 placements exceed the
  10 N·m cap. Chosen: centre (0.22, 0), yaw 315°: **4.74 N·m, 47 % of the cap**. Rehearsed in simulation at x1 and x2,
  with and without `--gravity-model`: completed, guard pre-flight OK. The tool tip is 120 mm above the plate, not
  30 mm: on the table the gripper floor binds.

## 8. What failed, is blocked, or is weaker than it sounds

1. **Nothing has run on hardware.** The capture tool, the hand-eye capture and the trace are tested against fakes,
   replays and the simulator only.
2. **Length recall misses the 90 % criterion beyond 15 cm** in the synthetic set (0.88 at 20 cm, 0.69 at 30 cm). No
   filter fixes this; it is the model.
3. **Groove filter thresholds are unvalidated.** See §5: one flat real component reads as a groove, and the simulated
   stereo behaviour is assumed. The strict mode costs a quarter of the cracks.
4. **Ten non-crack components still survive today's default** in the 140 synthetic frames (the plate's cast shadow 5,
   tape seam 2, cable 2, table 1); with the groove filter four (tape seam 2, cast shadow 2). A thin flat line is not
   separable from a hairline crack at this resolution.
5. **Hand-eye views are 26-35 cm, not 15-35 cm.** With the board on the table the gripper floor keeps the camera at
   least 22 cm away. `make_handeye_poses.py --board-z` supports a riser; not used by default.
6. **Registration refuses when a hole is shadowed or covered** (17 of 140 synthetic frames beyond the 6 that do not
   fit). It fails loudly, as asked, but it will cost frames under hard side light.
7. **Search stops can still be skipped by J2 sag.** `crack_trace search-capture` waits for the arm within 50 mrad of
   the planned stop; I did not change it. Step 7 of the runbook avoids it by using the capture tool.
8. **Stretch: dataset only, no training.** 360 synthetic frames with exact masks (four other crack shapes from
   `specimens/generate.py` seeds 2-5 and a crack-free control plate; random views, lights and table colours; hard
   negatives in half of them) are in `nnunet/raw/Dataset601_SpecimenSynth/` in the model's own nnU-Net raw format
   (git-ignored; `tools/make_finetune_dataset.py` regenerates it). `crack_01` is held out as the benchmark. Nothing
   was trained and no weights were touched: ADR-010 still says no training, and the adoption test you set (beat the
   released weights on the saved real frames and on the held-out synthetic set) needs a training run I did not start.
9. **Two mistakes of mine, both caught and fixed.** (a) Two rehearsals ran at the same time and returned nothing;
   rerun alone they pass. Rehearsals must not run in parallel (now in the tool's help). (b) I first wrote the
   specimen trace into `data/crack_trace/`. `tools/make_gravity_survey.py` and `make_j4_tuning_trajectory.py` treat
   every trajectory in that folder as a "crack trajectory" when they choose poses, so my file changed their output
   and one existing test failed. The trace now lives in `data/specimen_trace/`; the tests pass again. Worth knowing:
   those two tools' results depend on whatever is in that git-ignored folder.
10. **One new test is timing-sensitive.** `tests/test_handeye_capture.py::test_end_to_end_with_the_real_resilient_camera_a_dropout_and_a_sagging_replayed_arm`
    replays an arm run in real time; it failed once in a full-suite run made while a 10-process render had the
    machine saturated, and passed in the three other full-suite runs and four times alone. Run the suite on an
    idle machine.

## 9. Where your notes and the repo disagreed

1. **The Oct 30 evidence README is wrong, your notes are right.** It says stops 0-3 "all found the crack"; the frames
   show the pick at stops 1-3 was the caption.
2. **"The run stopped at stop 4 because J2 sagged": right cause, different mechanism.** The arm run completed. The
   *capture* skipped stop 4 because J2 sat 80.6 mrad from the planned pose (limit 50), and its loop then ended. The
   README blames the camera drop for stop 5, but the loop had already ended six seconds before the drop.
3. **"5 filters"**: the gate has more checks than five (also length in pixels, a surface-depth requirement, a tilt
   limit, a burst vote, a joint flag). The thresholds you listed match.
4. **The J2 number.** The repo's `GRAVITY_MODEL.md` gives 9.90 N·m for the demo trace at the reference pose, refused
   because the pre-flight also checks ±0.05 rad around it. Your 10.4 N·m is consistent with that, but is not written
   anywhere I found.
5. **The specimen package was already in the repo** (`specimens/crack_01_specimen.zip` on capstone main), and a
   generator and evaluator existed on capstone's `specimens` branch (not on main). I reused both; the extracted
   folder is git-ignored and the loader unpacks the zip.
6. **P2 was largely built already** (GEOM-08.5/08.7). I measured it and added a method rather than a second chain.
7. `evidence/` holds raw frames only for Oct 30; its other images are screenshots. The other real frames I used are
   under `data/` (bench captures, recordings).

## 10. Questions for you

1. **Push?** The branch is local. `git push -u origin perception-overnight-2026-11-05` when you want it on capstone.
2. **Text veto on by default: keep?** It changes `crack_filter` for every caller (`crack_filter.text_veto: false`
   restores the old gate exactly).
3. **Switch `path3d.lift_method` to `band_plane`** once step 6 confirms it on the real plate?
4. **Pass criteria:** keep "main length recall >= 90 %" for every distance, or only for 10-15 cm?
5. **Hand-eye at 26-35 cm:** acceptable, or put the board on a measured riser for closer views?
6. **`uncertainty` in the measured end-effector block** is required by `kinematics.load_end_effector` and rejected by
   the ROS-side loader (`crackvision_description/end_effector.py`). Which should give?
7. **Search settle tolerance (50 mrad)**: change the search capture to "arm at rest" as the hand-eye capture does, or
   leave it until the gravity survey is run?
