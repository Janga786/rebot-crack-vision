# HANDEYE_KIT.md — measuring where the wrist camera really is (2026-11-05)

> **Status note, 2026-11-26.** The kit ran on the arm on 2026-11-15 (session `he01`): 18 of 18 poses captured, and the result failed its 3 mm validation (16.4 mm rms on held-out poses). Record and diagnosis: `evidence/operator/lab-session-2026-11-15/README.md`. The synthetic numbers below describe the method, not that result.

The camera-to-gripper transform is still a CAD value (`config/robot/end_effector.yaml`, `wrist_camera`,
`value_status: nominal`, sigma 1 cm / 5°). This kit measures it: the arm shows a printed ChArUco board to the wrist
D405 from 18 poses, a solver turns the images and the measured joint angles into the transform, and 4 further poses
check it. Method and thresholds: [PLAN.md](PLAN.md), ADR-013. Convention (ADR-012): `T_a_b` maps a point from frame b
into frame a.

**Status: built and tested on the workstation only (2026-11-05). Nothing has run on the arm or the camera.** Every
number in this document comes from a script run that night and is **synthetic** unless it says otherwise.

> **2026-11-12 update (read first; the session order is in [../LAB_SESSION_2026-11-12.md](../LAB_SESSION_2026-11-12.md)).**
> The real camera is not at the CAD mount: the 2026-11-11 fit from real search views
> (`config/robot/end_effector.fitted_2026-11-11.yaml`, in force) puts it ~18° steeper. Under that camera the
> 2026-11-05 pose list (chosen with CAD) had 4 of 22 poses below the solver's 12 corners. Changed:
> - **Poses** are chosen and checked with one end-effector, recorded in the list (`camera.end_effector`: file +
>   sha256; `generate --end-effector`, default the file in force; `verify`/`refresh`/`plan` use the list's own
>   file). The list was regenerated with the fitted file, seed 20261113: whole board in view in 18/18 + 4/4, ≥ 30°
>   of rotation spread about every axis, and 20 of 22 poses would still see ≥ 12 corners under the CAD camera.
>   Numbers in §6 below.
> - **The result keeps the real fingertip.** `solve` writes the CAD file's text with the measured `wrist_camera`
>   AND the `tool` block of the end-effector in force; when that block records the fingertip as the camera saw it
>   (`observed_in_camera_optical_m`), the tip is re-mapped through the measured camera (printed: "moved N mm").
>   `--tool-from cad` keeps the old behaviour. `validate` keeps the block when it writes the uncertainty and also
>   prints the corner spread under the end-effector in force.
> - **The simulation** (`sim`, `demo`) hides the true mount around the pose list's camera (the fit), not CAD.
> - **Joint zero offsets** were researched and deliberately NOT added to the solve: J1/J6 offsets are unidentifiable
>   (gauge), J2-J5 only with a noise-weighted solve that then mistakes 1-2 mm of URDF geometry error for confident
>   offsets; the 18° is not a J4 offset (real data: |d4| = 0.04 ± 0.05 rad). See
>   [JOINT_OFFSETS_RESEARCH_2026-11-12.md](JOINT_OFFSETS_RESEARCH_2026-11-12.md).
> - **Approach-direction screen** (backlash): `solve` splits the per-view board residuals by the direction each joint
>   moved into the stop (from the batch files the capture played) and prints the largest split; a joint whose +/-
>   arrivals differ by > 0.5 mm (>= 4 views each side) is flagged. The 11-11 logs bound unseen play at ~0.7 mrad on
>   J1/J5/J6 and gravity preloads J2-J4, so expect no flag (synthetic demo: largest split 0.06 mm). The motors are
>   Damiao -2EC (dual encoder); which encoder the MIT position comes from is not confirmed: a flag here would answer it.
> - Synthetic demo with the final list (2026-11-12): 22/22 poses 25/25 corners; solve 0.12 mm / 0.016° from the
>   hidden mount; validate PASS 0.10 mm (21 mm under the fit, 119 mm under CAD); 10 rehearsals of `plan` all
>   `completed`, guard pre-flight OK, keep-out ≥ 40 mm.

| What | Where |
|---|---|
| Board to print | [`charuco_board_letter.pdf`](charuco_board_letter.pdf), definition `config/calibration/charuco_board.yaml` |
| Poses | `config/calibration/handeye_poses.json` (18 solve + 4 validation, every check value per pose) |
| One script | `scripts/handeye.sh` (`board`, `plan`, `camera-check`, `capture`, `status`, `solve`, `validate`, `sim`, `demo`) |
| Code | `src/crackvision/handeye.py` (detect, solve, write, validate), `src/crackvision/handeye_capture.py` (capture), `tools/make_charuco_board.py`, `tools/make_handeye_poses.py`, `tools/handeye_sim.py` |
| Result | `config/robot/end_effector.handeye_<UTCdate>.yaml` (a new file; `end_effector.yaml` is never touched) + `data/handeye/<SESSION>/handeye_report.json` |
| Tests | `tests/test_charuco_board.py`, `test_handeye_poses.py`, `test_handeye_solver.py`, `test_handeye_capture.py` |

## 1. What to print, and how to lay it

1. Print `docs/calibration/charuco_board_letter.pdf` on US Letter at **100 % / actual size** (no "fit to page").
   Laser print on matte paper if you can: glossy toner glares when the camera looks at it from the side.
2. **Measure the check square** in the bottom-left corner with calipers, outer edge to outer edge, in both directions.
   It is 50.0 mm when the print is exact. Write the number down; you give it to the solver
   (`--check-square-mm`). If it is more than 0.25 mm off (0.5 %), or the two directions differ by more than 0.15 mm,
   print again with scaling off. Also measure three board squares along each side (30.0 mm each), as PLAN.md §1 asks.
3. Fix the page **flat** on something rigid (a clipboard, a sheet of acrylic): tape all four edges. A curled page is
   the one error the solver cannot see.
4. Lay it on the table in front of the arm:
   - the centre of the board (not of the page) **30 cm in front of the J1 axis**, on the arm's centre line
     (`base_link` x = 0.30 m, y = 0);
   - the **printed top edge toward the robot, the text strip away from it**, page edges square to the arm's forward
     direction;
   - ±1.5 cm and ±5° are fine: the solver finds the board's pose by itself. It must not move between the first
     capture and the end of the validation.
5. Light it evenly. No hard shadow of the arm across the board, no lamp reflecting in the toner.

The board: 6 × 6 squares of 30 mm (180 × 180 mm), markers 22 mm, `DICT_4X4_50`, 25 inner corners, current (not
legacy) OpenCV pattern. The PDF is one 1-bit image at 20 px/mm; its page size, square size and check square are
measured from the file by `scripts/handeye.sh board` (page 215.900 × 279.400 mm, squares 30.0000 mm, check square
50.00 mm, 0 pixels differ from the drawing).

Before the arm moves, two things from PLAN.md §0 are still the operator's: **confirm the camera sits on the gripper
face that points up at the fold** (the CAD prior assumes it), and **check the camera cable**: the wrist turns up to
0.96 rad (55°) about its roll axis and 0.60 rad sideways in these poses, more than in the crack search. With the arm
off at the fold, turn the wrist by hand through that range and make sure the cable has slack and the plug is
strain-relieved at the camera. On 2026-10-30 the cable left the socket twice with far less wrist motion.

## 2. The commands, in order

```bash
cd ~/Projects/rebot_crack_vision

# at the desk, nothing moves
bash scripts/handeye.sh board                 # the PDF you printed is the one the definition describes (2 s)
bash scripts/handeye.sh plan                  # the pose list still passes its checks; 5 files rehearsed x1 + x2 (3 min 38 s)
bash scripts/handeye.sh camera-check          # CAMERA, arm off: connected, USB 3, frames, corners in view

# ARM + CAMERA (you press Enter at the fold for each of the 4 batches, as for any run-trajectory.sh run)
bash scripts/handeye.sh capture he01          # half speed (x2) and the kd 4 override by default; 4 min 11 s of arm motion
bash scripts/handeye.sh status he01           # 18 of 18, each with its corner count

# at the desk
bash scripts/handeye.sh solve he01 --check-square-mm 50.0     # <- your caliper reading (3 s)

# ARM + CAMERA (one more run, the 4 held-out poses), then the verdict
bash scripts/handeye.sh validate he01         # 62 s of arm motion
```

The times in brackets were measured on the workstation on 2026-11-05 (`solve` on a synthetic session); the arm
times are the durations of the planned files at x2 and exclude the runner's zeroing, its hold at the fold and your
Enter. `he01` is a session name of your choice; everything lands in `data/handeye/he01/`. To try the whole chain
without any hardware first: `bash scripts/handeye.sh demo` (synthetic camera, arm state replayed in real time;
`demo --drop` took 5 min 5 s).

### What each step does, and what "pass" looks like

| Step | It does | Pass |
|---|---|---|
| `board` | Reads the PDF's page box and image, rasterises it, detects the board in it, compares its sha256 with the yaml | `squares 30.0000 x 30.0000 mm ... check square 50.00 x 50.00 mm, 0 pixels differ` |
| `plan` | `make_handeye_poses.py verify` (every pose recomputed against today's URDF, guard config and gravity model), then the 4 solve batches and the validation batch are built and each is played through `run-trajectory.sh --rehearse` at x1 and x2, with the gains the real run will use | `verify: OK, every pose reproduces`, and for every file `rehearsal x1 [--gains j2=100/4,j3=80/4]: outcome: completed, guard pre-flight OK` and the same for x2 |
| `camera-check` | Opens the D405 (arm off), 12 frames, detects the board if it is in view | `camera connected: serial ..., USB 3.2, 848x480, ... frames/s` (the stream is 30 per second). At the fold the camera looks forward, so `0 of 25` corners is normal here; hold the board in front of it to see `25 of 25` |
| `capture` | Per round: plans batches for the poses still missing, rehearses each (x2, simulation), then per batch: waits for the camera, starts the runner, records at each stop | per pose `pose p07: captured, 25/25 ChArUco corners, reprojection 0.1x px, board 2x.x cm away; ... measured - planned J2 -2x mrad`; at the end `18 of 18 poses captured` |
| `solve` | Detection, PnP, the five methods, outlier rejection, cross-validated refinement, the report, the new yaml | see §4 |
| `validate` | Runs the 4 held-out poses through the same capture, lifts every board corner to `base_link` with the new transform and with the CAD one | `PASS: max corner spread x.xx mm <= 3 mm`, and the CAD line several times larger |

Time for `capture`: the four batch files are 125 s of arm motion at x1 (approach + stops + return, from the plan's
own durations), so 251 s at the default x2. On top of that come the runner's zeroing and hold at the fold, your
Enter, and one x2 rehearsal per batch before it runs (`plan`, with its ten rehearsals, took 3 min 10 s and
3 min 38 s in two runs). The
validation file is 31 s at x1, 62 s at x2.

### Options

- `capture SESSION 1` runs at the files' own speed (x1: 4 s rest per stop; the default x2 gives 8 s).
- `capture SESSION --batch-size 1` runs one pose per runner play (18 plays); the default is 5 stops per play.
- `capture SESSION --redo p07,p12` captures those poses again (after moving the light, say).
- `DEMO_EXTRA` works as in `crack_pipeline.sh session`: unset → `--gains j2=100/4,j3=80/4`; set without `--gains` →
  that override is prepended; set with `--gains` → as given; set to empty → the stock gains. Do not pass `--ff-bias`:
  it keeps J2 moving while the camera captures.
- `validate SESSION --threshold-mm 2.0` changes the pass line.

## 3. What the capture does at a stop, and what happens when the camera drops

The arm is moved only by `~/rebot_setup/run-trajectory.sh`; `handeye_capture` runs beside it and reads the pose the
runner publishes (`demo_move.py --state-file`, 20 times a second).

- **It does not wait for the arm to reach the commanded pose.** On 2026-10-30 J2 sagged 89 mrad at the search stops
  and the settle test (measured against planned, 0.05 rad) skipped them. Here a stop is recognised by the runner's
  own reference resting on it, and the arm counts as stationary when the segment is `trajectory`, every joint speed
  is below 0.05 rad/s and no joint has moved more than 3 mrad for 0.5 s. A test plays exactly the 2026-10-30 case
  (J2 90 mrad off): both stops are captured, and what is recorded is the sagged pose.
- Then 12 fresh frames are taken (the first 2 after the arm came to rest are dropped), the 3 sharpest are written as
  `color.png` / `depth.png` (16 bit) / `color_1.png` ..., and `view.json` is written **last**: the mean of the
  measured joint angles over the burst with their spread, `T_base_link_gripper_link` computed from those angles, the
  intrinsics, the depth scale, the timestamps, and the ChArUco corner count, which is also printed at once.
- **A pose without real frames taken while the arm was still is never recorded as done.** A view exists only when its
  `view.json` does.
- **If the camera drops mid-batch the arm does not stop**: the runner plays a timed file and the capture has no
  way to pause it (it never sends anything to the runner). The terminal says `CAMERA DISCONNECTED ... nothing is
  recorded until it is back`, and for every stop that passes meanwhile `pose p08: the arm is at the stop but the
  camera is disconnected: NOT recorded`. The capture keeps trying to reconnect; stops after the reconnect are
  captured normally. The arm finishes the batch and folds. If you would rather stop at once, type `stop` + Enter in
  the runner as usual.
- **Missed poses are queued again**: after the last batch of a round the script plans new batches for whatever is
  still missing, rehearses them, and runs them, up to 3 rounds. Before every batch it waits until the camera is
  connected and delivering frames (`camera connected: ... USB 3.2`); if it is not within 2 minutes, the arm is not
  started. Running `capture` again later with the same session name continues the same way.
- If the arm run itself ends badly (guard fault, abort, `stop`), nothing further is started. Clear the cause, then
  run the same command again.

## 4. Reading the solve

The shape of the output (the numbers shown are from the synthetic demo of 2026-11-05):

```
hand-eye solve, session he01: 18 of 18 views used (6 x 6 squares of 30 mm, markers 22 mm, DICT_4X4_50)
  gripper rotations between views: 13..111 deg (median 44), axis diversity 0.37 (0 = all parallel)
  method       AX=XB rot deg (rms/max)  AX=XB trans mm (rms/max)  board corners in base mm (rms/max)  vs CAD mm / deg
  tsai  ...  park ... <- chosen  horaud ...  andreff ...  daniilidis ...
  methods agree to 0.14 mm / 0.016 deg at worst (PLAN.md layer 2: < 1.5 mm, < 0.3 deg: pass)
  refinement, judged on views left out of the fit (cross-validation): closed_form ... consistency ... reprojection ...
  RESULT (park): AX=XB ... ; board corners in base: mean ... mm, max ... mm; reprojection ... px
  camera_link in gripper_link: xyz [...] m, rpy [...] rad
  difference from the CAD mount: [dx, dy, dz] mm (gripper x, y, z) = ... mm, rotation ... deg
  the board comes out at [x, y, z] m in base_link, ... deg from level
```

- **Per view**: at least 12 corners and a PnP reprojection rms of at most 0.5 px (PLAN.md layer 1), else the view is
  named and left out. Each board corner is refined to sub-pixel by OpenCV's ChArUco detector; the corners of the 3
  kept frames are averaged. The D405's distortion is handled exactly as `crackvision.geometry` does.
- **Five methods** (Tsai, Park, Horaud, Andreff, Daniilidis), each with its AX = XB residuals and its
  board-in-base spread. The board is one fixed thing; every view places each corner in `base_link` through FK, the
  transform and PnP; a correct transform makes those coincide. The method with the lowest rms spread is chosen.
- **Outliers**: the view whose corners sit furthest from the others' is dropped while that distance is above
  max(2 mm, median + 3.5 scaled MAD), and never below 10 views (`--min-views`).
- **Refinement** is tried in two forms (3D corner consistency, pixel reprojection) and used only if it lowers the
  error on views left out of the fit to below 0.8 × the closed form's. In the synthetic runs it helps when only
  image noise is present and hurts by about 1 mm once the joint readings are noisy, so expect `none was used`.
- **The board's place** in `base_link` is a free physical check: the table is z = 0, so a flat board must come out
  within a few mm of z = 0 and level, near (0.30, 0).
- **The difference from CAD** is flagged above 10 mm or 5° (ADR-014). A flag is a finding to look at, not an error.

The solve writes `config/robot/end_effector.handeye_<UTCdate>.yaml`: the text of `end_effector.yaml` with only the
`wrist_camera` block replaced (`xyz_m` / `rpy_rad` of `camera_link`, derived from the solved colour optical frame
through the fixed nominal `camera_link → optical` transform; `value_status: measured`; `uncertainty`; session,
method and residuals under `derived.handeye`). It is checked to load with `kinematics.load_end_effector(path)` and to
give back the solved transform. `validate` then replaces the block's `uncertainty` with the held-out residuals
(PLAN.md §5) and records pass or fail in it.

**Nothing uses this file until it is selected on purpose.** After `validate` passes, put it in force with one line
in `config/project.yaml`:

```yaml
calibration:
  end_effector: config/robot/end_effector.handeye_<UTCdate>.yaml     # was config/robot/end_effector.yaml (CAD)
```

or, for one run only, `CRACKVISION_END_EFFECTOR=config/robot/end_effector.handeye_<UTCdate>.yaml bash scripts/...`.
`crackvision.kinematics.end_effector_path()` reads that; `load_end_effector()`, the search / scan / plan stages, the
planner's camera clearance boxes and the capture record then use the measured transform. Setting the line back to
`config/robot/end_effector.yaml` returns to CAD. A selected file that does not exist is an error, never a silent
fall-back. `./env.sh python -c "from crackvision import kinematics as k; e = k.load_end_effector(); print(k.end_effector_path(), e.wrist_camera_value_status)"`
shows what is in force.

## 5. If something goes wrong

| You see | It means | Do this |
|---|---|---|
| `board`: `sha256 ... is not the one in ...` or `REFUSED` | The PDF and the yaml do not belong together | `./env.sh python tools/make_charuco_board.py`, print the new PDF |
| Check square not 50.0 mm | The printer scaled the page | Print again at 100 %. Up to 0.5 % can be given to the solver instead (`--check-square-mm`) |
| `plan`: `the pose list no longer passes its checks` | The URDF, `arm_guard.toml` or the gravity model changed since the list was made | `./env.sh python tools/make_handeye_poses.py generate`, then `plan` again; read what changed first |
| `plan` or `capture`: `rehearsal ... FAILED` / `REFUSED: a rehearsal failed` | The simulated run did not complete under the guard | Nothing was run. Read the tail it prints; do not run the file |
| `camera NOT connected after 120 s` | No D405, wrong cable, or another process holds it | Reseat (camera end first), `lsusb -d 8086:0b5b`, close other camera programs; the arm was not started |
| `USB 2.x ... NOT USB 3` | The plug went in slowly or the cable is USB 2 | Reseat quickly and firmly; `camera-check` again |
| `CAMERA DISCONNECTED` during a batch | The cable came out | Let the batch finish (or `stop` + Enter). Strain-relieve the cable. The missed poses are queued again |
| `pose pNN: ... BOARD NOT SEEN WELL (< 12 corners)` on one pose | Glare, a shadow, or the board is partly out of view | Fix the light or the board's place (then every pose must be redone, the board moved) or `--redo pNN` |
| The same on most poses | The board is not where the plan assumes (which way round it lies does not matter, where it lies does) | Check §1 step 4. If you move the board, start a new session |
| A pose is never captured although the camera is fine | The arm never came to rest within the dwell (it oscillates) | Use the default x2 and the kd 4 override; look at `data/handeye/SESSION/logs/*_capture.log` |
| The run aborts on `tracking` (0.10 rad) | A joint is further from its reference than the runner allows | Stop. The largest predicted J2 error in these poses is 28 mrad (§6); an abort means the gravity model is wrong here. Report it |
| `solve`: `only N of 18 views pass the detection gates` | Too many views with few corners or a reprojection above 0.5 px | The message lists each view's reason. Curled page or blur: fix and `--redo`. To see the result anyway: `--max-reproj-px 1.0` (it is then reported as not meeting PLAN.md layer 1) |
| `methods agree ... NOT met` | The five methods differ by more than 1.5 mm / 0.3° | The data are inconsistent: a moved board, a wrong print scale, or arm pose errors. Look at the per-view lines |
| `beyond ADR-014's 10 mm / 5 deg flag` | The camera is not where the CAD says | A rotation near 180° or a z of the opposite sign: the camera is on the other gripper face. Otherwise seating error: keep the measured value, record it |
| The board comes out far from z = 0 or tilted | The transform or the arm's kinematics are off | Do not use the result. Check the print scale first (a wrong scale moves the board along the view) |
| `validate`: `FAIL: max corner spread ... > 3 mm` | The transform does not carry over to poses it was not fitted on | Look for a view that stands out (`validation_report.json`, `per_view_rms_mm`); recapture it with `--redo`. If all are high, the arm's own pose errors are larger than assumed: record the number, it is the calibration's real accuracy |

## 6. The poses (`config/calibration/handeye_poses.json`)

`./env.sh python tools/make_handeye_poses.py generate` samples 6 000 000 joint vectors, keeps those whose camera sees
the board and that pass every check, and picks a spread-out set (farthest-point selection on rotation, distance and
where the board falls in the image).

**The list in force (2026-11-12, `config/robot/end_effector.fitted_2026-11-11.yaml`, seed 20261113):** 100 973
feasible poses (35 978 with the whole board in view); camera to board centre 0.262-0.350 m; tilt 9.5-42.1°; whole
board in view 18/18 (and 4/4), 25/25 corners (sim); rotation spread about base x/y/z 77.7 / 41.7 / 88.5°, principal
axes 107.8 / 51.0 / 36.2°, pairwise 5.7-107.8° (median 41.7°, 144 of 153 pairs in Tsai's window); worst J2 torque
3.03 N m (30 % of the cap), worst predicted J2 sag 25.8 mrad (J3 12.6, J4 7.6; validation 13.5); gripper_link ≥ 0.145
m, camera/mount ≥ 0.184 m above the table; joints ≥ 0.105 rad inside their limits; J1 -0.69..0.80, J5 -0.77..0.85,
J6 -0.80..1.00 rad. Under the CAD camera (if the fit were wrong) 20 of 22 poses would still see ≥ 12 corners. The
seed was chosen among 6 for the weakest-axis spread (the default seed gave 27.5°, under the 30° the tests ask for).
Rehearsals: all 5 files `completed` at x1 and x2 with the kd 4 override, guard pre-flight OK, keep-out ≥ 40 mm.

Numbers from the generation of 2026-11-05 (CAD camera; kept for the record):

- 149 793 feasible poses; **18 solve + 4 validation** chosen. (PLAN.md asks for at least 4 held-out poses.)
- **Camera to board centre: 0.258 to 0.349 m.** With the board on the table the camera cannot come closer than
  0.223 m while keeping 16 of its 25 corners in the image (0.246 m with the whole board in view): `gripper_link` must
  stay 13.5 cm above the table and sits about 9 cm in front of the camera. The 15 to 22 cm part of the requested
  range is not reachable on the table. With the board on a flat riser (`generate --board-z 0.05` / `0.07`, not the
  default, not written to the config) the nearest feasible view is 0.179 m / 0.168 m.
- Tilt of the optical axis from the board's normal: 5.3° to 42.7°. The whole board is in view in all 18, and the
  simulated detector finds 25 of 25 corners in every one.
- **Gripper rotation spread**: about `base_link` x / y / z the rotation vectors span 80.4° / 45.9° / 93.5°; along
  their principal axes 109.7° / 42.4° / 36.9° (so at least 36.9° about any axis). Pairwise relative rotations:
  10.9° to 110.0°, median 43.8°; 140 of 153 pairs lie inside the 17° to 116° window Tsai's method uses.
- **J2 gravity torque (fitted model): at most 3.26 N·m = 33 % of the 10 N·m cap** (limit 85 %). Over whole runs,
  including the approach from the fold and the return: at most 3.26 N·m.
- **Predicted J2 steady-state error under the runner's stock feed-forward: at most 28.0 mrad** (J3 14.8, J4 8.9).
  The generator's own bound is 30 mrad, below the 50 mrad asked for, because the search sweep's 62 mrad prediction
  measured 89 (1.4×): 28 predicted would be about 40 measured, against a 100 mrad tracking abort. Each pose is also
  checked clear when sagged by 1.5× its prediction.
- Clearance over the whole runs (fold → stops → fold): `gripper_link` at least 0.151 m above the table (0.147 m on
  the validation run), camera housing / mount at least 0.195 m (0.193 m), the guard's other keep-outs at least
  31 mm (21 mm) by the runner's own pre-flight. Joints at least 0.094 rad inside their limits (0.064 rad validation).
- Joint peak speeds at most 60 % of the runner's caps; `arm_ik.slow_to_fit` factor 1.0 on every file.
- |J1| ≤ 0.8, |J5| ≤ 0.9, |J6| ≤ 1.0 rad by choice (camera cable); used: J1 −0.80..0.47, J5 −0.60..0.60, J6 −0.86..0.96.
- **Rehearsals** (`run-trajectory.sh --rehearse`, real guard config, no hardware), all on the final files, once with
  the runner's stock gains and once with the `--gains j2=100/4,j3=80/4` override that `capture` uses by default
  (20 rehearsals; the outcomes and margins were the same in both sets):

  | file | stops | x1 | x2 |
  |---|---|---|---|
  | `batch_01.json` | p01–p05 | completed, pre-flight OK, keep-out ≥ 37 mm | completed, pre-flight OK, ≥ 37 mm |
  | `batch_02.json` | p06–p10 | completed, pre-flight OK, ≥ 33 mm | completed, pre-flight OK, ≥ 33 mm |
  | `batch_03.json` | p11–p15 | completed, pre-flight OK, ≥ 39 mm | completed, pre-flight OK, ≥ 39 mm |
  | `batch_04.json` | p16–p18 | completed, pre-flight OK, ≥ 31 mm | completed, pre-flight OK, ≥ 31 mm |
  | `validation_01.json` | v01–v04 | completed, pre-flight OK, ≥ 21 mm | completed, pre-flight OK, ≥ 21 mm |

  No guard fault in any of them. (A rehearsal proves the command stream stays inside the guard; its fake arm
  cannot judge gravity.)

The trajectories live in `data/handeye/plan/` (git-ignored); `handeye.sh plan` rebuilds and rehearses them, and
`capture` plans and rehearses its own batches from whatever is missing.

## 7. The offline proof (synthetic)

`bash scripts/handeye.sh sim` (= `./env.sh python tools/handeye_sim.py`; 3 min 24 s, measured): for 6 seeds per scenario
a camera mount is hidden (the CAD one moved by up to 6 mm per axis and 2 to 4°, 5.09 mm / 2.79° from CAD on
average), the board is laid up to 15 mm and 5° off its planned place, the arm rests 1.4× its predicted sag below
every planned pose, the D405's view is rendered at every pose of the list with its real intrinsics and distortion
(blur σ 0.8 px, noise σ 2.5 grey levels, a 25 % lighting gradient, 3 frames per view), the session is written by the
capture's own `write_view`, and the solver and the validation run as the CLI does.

Error of the result against the hidden transform, **synthetic**, mean / max over 6 seeds:

| scenario | Tsai | Park | Horaud | Andreff | Daniilidis | **final (as the CLI)** |
|---|---|---|---|---|---|---|
| image noise only | 0.22 / 0.38 mm, 0.036 / 0.051° | 0.21 / 0.37, 0.033 / 0.045 | 0.21 / 0.37, 0.033 / 0.045 | 0.21 / 0.38, 0.033 / 0.045 | 0.21 / 0.31, 0.035 / 0.049 | **0.10 / 0.17 mm, 0.014 / 0.038°** |
| + 1 mrad joint reading noise | 0.39 / 0.84, 0.109 / 0.182 | 0.39 / 0.82, 0.106 / 0.182 | 0.39 / 0.82, 0.107 / 0.184 | 0.60 / 0.88, 0.107 / 0.183 | 0.39 / 0.81, 0.109 / 0.181 | **0.39 / 0.82 mm, 0.116 / 0.182°** |
| + joint zero offsets of 2–4 mrad the model does not know | 0.62 / 1.15, 0.212 / 0.360 | 0.62 / 1.14, 0.231 / 0.382 | 0.62 / 1.13, 0.232 / 0.384 | 0.61 / 1.14, 0.233 / 0.384 | 0.57 / 1.09, 0.213 / 0.361 | **0.61 / 1.15 mm, 0.215 / 0.361°** |
| 1 mrad noise + page printed at 99.5 %, check square not measured | 0.53 / 0.72, 0.082 / 0.111 | 0.52 / 0.70, 0.067 / 0.095 | 0.52 / 0.70, 0.067 / 0.095 | 0.61 / 0.76, 0.067 / 0.095 | 0.59 / 0.72, 0.083 / 0.119 | **0.53 / 0.70 mm, 0.073 / 0.119°** |

- The refinements against the same truth: with image noise only, consistency 0.08 / 0.11 mm and reprojection
  0.06 / 0.06 mm (better than the closed form's 0.19 / 0.31); with 1 mrad joint noise, 1.15 / 1.86 mm and
  1.60 / 2.68 mm (worse than 0.39 / 0.82). The cross-validation rule kept the closed form in all 18 noisy sessions
  and used a refinement in 4 of the 6 noise-free ones.
- Validation on the 4 held-out poses, max corner spread, mean over seeds / worst seed: 0.10 / 0.14 mm (image noise
  only), 1.35 / 1.65 mm (1 mrad), 1.51 / 1.83 mm (joint offsets), 1.31 / 1.64 mm (print scale). Under the CAD
  transform the same number is 12.5 to 13.0 mm on average and up to 18.9 mm. **The 3 mm pass line** is 1.6× the worst
  synthetic seed with realistic arm noise (1.83 mm) and a sixth of what the CAD mount gives.
- `bash scripts/handeye.sh demo` runs the whole chain in real time with a synthetic camera fed by a replayed arm
  state (measured pose 1.4× the predicted sag below the reference): plan, rehearse, capture 18 + 4, solve, validate.

**What to expect on the real arm, and what dominates.** The image side contributes about 0.1 to 0.2 mm (first row).
Everything above that comes from the arm: with joint readings good to 1 mrad the transform is recovered to about
0.4 mm / 0.1° on average (0.8 mm / 0.2° worst seed), with unknown joint zero offsets of a few mrad to about
0.6 mm / 0.2° (1.2 mm / 0.4°). The real arm also has link-length errors, gear backlash and flex under gravity that
the simulation does not have, so the honest expectation is **1 to 3 mm and a few tenths of a degree, dominated by
the arm's kinematic accuracy, not by the camera or the solver**. The validation spread is the measured answer.

Two limits to keep in mind:

- **The validation measures consistency, not absolute position.** In the joint-offset scenario the held-out corners
  agree with each other to 1.83 mm at worst, while their true position in `base_link` is off by up to 4.76 mm: a
  constant joint zero error shifts the whole lifted scene and no hand-eye data can see it. Absolute accuracy at the
  tool needs the tool-tip calibration (GEOM-07) or a touch test.
- **Print scale.** A page at 99.5 % changed the transform little here (0.53 mm against 0.39 mm) but puts every lifted
  point 0.5 % further along the view. Measure the check square.

Agreement of the numpy solvers with OpenCV: this env's OpenCV 5.0.0 has no `cv2.calibrateHandEye`, so the five
methods are written in numpy after OpenCV 4.13's `calibration_handeye.cpp`, including its two details that matter
(Tsai leaves out pairs whose relative rotation is below 17.3° or above 116.4°; Horaud and Daniilidis flip a
quaternion with negative scalar part). On four synthetic datasets (12 to 15 poses, rotations up to 55° and up to
170°, exact and noisy) all five agree with real `cv2.calibrateHandEye` (OpenCV 4.13.0, the `lerobot` conda env,
called as a subprocess) to better than 1e-12 mm and 3e-6° (`test_numpy_methods_agree_with_real_cv2_calibrate_hand_eye`;
it skips if that interpreter is missing). Where a `cv2` has the routine, `backend auto` calls it and cross-checks.

## 8. Decisions and deviations

- **Board 6 × 6, not the 6 × 7 suggested for this kit nor PLAN.md §1's 7 × 5 / `DICT_5X5_250`.** A 210 mm tall board
  plus the 50 mm check square leaves 19 mm for three margins on a Letter page, which puts the check square inside
  many printers' unprintable strip; 180 × 180 mm leaves 14 mm at the top and 17.7 mm at the bottom. A square board
  also stays whole in view at any camera roll (58.8 % of 70 177 candidate views against 47.9 % for 6 × 7). In
  rendered views at the real geometry (120 poses, 23 to 40 cm, tilt 9° to 62°, synthetic) all three boards were found
  equally well: 99.5 % of in-image corners (6 × 6 `4X4_50`), 98.9 % (6 × 7 `4X4_50`), 99.6 % (7 × 5 `5X5_250`); PnP
  median error 0.05 / 0.04 / 0.05 mm. 25 corners meets PLAN.md's 24.
- **4 validation poses** (PLAN.md §2: at least 4), not 3.
- **Predicted-sag bound 30 mrad**, stricter than the 50 mrad asked for; it costs no rotation diversity.
- **Relative rotations capped at 110°** between solve poses: rotations near 180° carry no usable axis and OpenCV's
  Tsai drops everything above 116°.
- **Refinement by cross-validation**, not by "did the residual go down": a fit residual always goes down.
- **`uncertainty` in the measured block**: `kinematics.load_end_effector` requires it for `value_status: measured`
  (INTERFACES §10.4), but `ros2_ws/.../crackvision_description/end_effector.py` rejects any `wrist_camera` key it
  does not know, `uncertainty` included. The generated file satisfies the first and would be refused by the second.
  All other added data sits under `derived`, which both accept. This needs a decision before the file is used by the
  ROS side.
- The kit never selects the new file by itself. Until `calibration.end_effector` in `config/project.yaml` (or
  `CRACKVISION_END_EFFECTOR`) points at it (§4), every consumer keeps the CAD mount.

## 9. Reproduce

```bash
./env.sh python tools/make_charuco_board.py --check
./env.sh python tools/make_handeye_poses.py generate          # about 1 min; rewrites config/calibration/handeye_poses.json
bash scripts/handeye.sh plan                                   # verify + 10 rehearsals
bash scripts/handeye.sh sim                                    # the tables of §7
bash scripts/handeye.sh demo [--drop]                          # the whole chain, synthetic, real time
./env.sh python -m pytest tests/test_handeye_*.py tests/test_charuco_board.py -q
```
