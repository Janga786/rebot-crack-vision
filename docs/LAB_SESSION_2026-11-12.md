# Lab session: camera calibration, depth test, full pipeline (prepared 2026-11-12)

Three jobs on the real arm, in this order. Every command runs from `~/Projects/rebot_crack_vision`. Times are
estimates unless marked *(measured)*; "sim" numbers come from the simulated runs of 2026-11-12 (simulated runner,
real guard config, rendered camera).

| # | Job | Arm? | Time | Why in this order |
|---|---|---|---|---|
| 0 | Desk checks | no | 15 min | lights, camera, cable, preflight |
| 1 | Camera-to-arm (hand-eye) calibration | **yes**, 5 runs | 45 min | jobs 2 and 3 then use the measured camera |
| 2 | Depth test on the printed plate | **yes**, 1-2 runs | 20 min + 2 min report | measures the depth sensing where the pipeline uses it |
| 3 | Full pipeline on the printed crack | **yes**, 1 run | 5 min | sweep, scan, trace with everything above in force |

**Standing rules.** Every arm step is the operator's: Enter at the fold; `stop` + Enter parks; the 24 V switch is
the e-stop and drops a raised arm. When Claude drives a run, it asks before each one ("Dont run anything on the
physical arm until you check in with me", 2026-11-11). Nothing below changes a guard limit, a torque cap or a
preflight check. A refused run is read, never worked around.

What changed overnight, in one line each (details at the end): the hand-eye poses were re-chosen for the camera as
it really sits (the CAD mount is ~18° off); the hand-eye result now keeps the real fingertip; a new arm-held depth
session with a report; the smooth run refuses a crack that is too far out before it moves; 2 bugs fixed in the
depth/stereo tools.

---

## 0. Desk checks (arm off, 15 min)

**One command for all of them** (2026-11-12): `bash scripts/lab_session.sh check` (board PDF, hand-eye pose list,
depth-session views, camera USB 3 + lit, preflight; ~6 min; `--quick` skips the preflight's rehearsals) ends in
GO / NO-GO; `--sims` also rehearses the three jobs end to end in simulation (~10 min more; 2026-11-12: all PASS). The steps below are what it runs, with what to do when one fails.

1. **Room lights on.** The D405 has no projector: in the dark (2026-11-12, 06:00) every image read grey 16 of 255
   at every exposure and depth was 7-19 % valid. Even, diffuse light; no lamp reflecting in the plate or the board.
2. **Camera cable.** USB 3 port, plug fully in, strain-relieved at the camera. With the arm off at the fold, turn
   the wrist by hand through its range (the hand-eye poses use J5 up to ±0.85 rad and J6 up to ±1.0 rad) and check
   the cable has slack.
3. **ChArUco board** (only for job 1): `docs/calibration/charuco_board_letter.pdf` printed at 100 % on matte paper,
   taped flat on something stiff. Calipers on the 50 mm check square, both directions: write the number down.
   ```bash
   bash scripts/handeye.sh board               # "check square 50.00 x 50.00 mm, 0 pixels differ"
   ```
4. **Go / no-go** (nothing moves; about 5 min; it re-plans and rehearses the step-by-step search/scan files):
   ```bash
   bash scripts/crack_pipeline.sh preflight    # exit 0, no FAIL rows
   bash scripts/handeye.sh camera-check        # "camera connected: serial <D405-serial-redacted>, USB 3.2, 848x480 ..."
   ```
   `camera-check` at the fold sees the room (0 of 25 corners is normal); hold the board in front of it to see 25/25.
   Done on 2026-11-12 without the operator: the camera was on USB 3.2 (serial <D405-serial-redacted>, firmware 5.15.1.55),
   and `scripts/capture_stereo.py` ran on it for the first time (left/right/depth, exposure bracket, settings put
   back: exposure 33000 us, auto-exposure on).

## 1. Hand-eye calibration (45 min, ARM)

Board on the table, **its centre 30 cm in front of the J1 axis on the centre line** (x 0.30, y 0), printed top edge
toward the robot, page edges square to the arm. ±1.5 cm / ±5° is fine; it must not move until `validate` is done.

```bash
bash scripts/handeye.sh plan                                # nothing moves: re-verify + 10 rehearsals (~4 min)
bash scripts/handeye.sh capture he01                        # ARM: 4 batches, Enter at the fold for each, x2 speed
bash scripts/handeye.sh status he01                         # "18 of 18"
bash scripts/handeye.sh solve he01 --check-square-mm 50.0   # <- your caliper reading
bash scripts/handeye.sh validate he01                       # ARM: 4 held-out poses, then PASS / FAIL
```

What to expect:
- `capture`: every pose `25/25 ChArUco corners`. The poses were chosen for the fitted camera (whole board in view
  with a margin); even if the camera were back at the CAD mount, 20 of 22 would still see 12 or more corners.
  Predicted J2 sag at most 25.8 mrad (solve) / 13.5 mrad (validation); the capture records the MEASURED joints.
- `solve` prints three comparisons: the **CAD mount** (expect ~16-24 mm / ~16-18°: the known mount error; the
  ADR-014 flag fires, that is expected), the **end-effector in force** (the 2026-11-11 fit: expect a few mm / a few
  degrees), and the **tool tip**: "the fingertip seen by the camera re-mapped through the new transform ... moved
  N mm" (expect a few mm), and an **approach-direction screen** (residuals of views whose joints arrived moving +
  vs -; a `** ... look at backlash **` flag means play the encoders do not see: write the numbers down). It writes
  `config/robot/end_effector.handeye_<UTCdate>.yaml`.
- `validate`: `PASS: max corner spread ≤ 3 mm` (synthetic runs give 1-2 mm with realistic arm noise); it also prints
  the spread under the CAD transform and under the fit now in force (sim: 0.10 / 119 / 21 mm). Expect real numbers
  of 1-3 mm.

**Put it in force** after a PASS: in `config/project.yaml`
```yaml
calibration:
  end_effector: config/robot/end_effector.handeye_<UTCdate>.yaml
```
(`git diff config/project.yaml` shows one line.) The pipeline's hover then drops from ~8.7 cm toward its 5 cm floor.

**If `validate` FAILS or `solve` says the methods disagree:** do not select the file; jobs 2 and 3 still work on the
2026-11-11 fit. One more possible cause beyond `docs/calibration/HANDEYE_KIT.md` §5: the 11-11 fit holds only for
J5, J6 near 0. If the real error is a joint zero offset rather than a fixed mount error, no single camera transform
fits all poses: the per-view residuals then grow with |J5| or |J6| (look in `handeye_report.json`). Write down the
numbers and stop there.

## 2. Depth test on the printed plate (20 min, ARM)

Remove the board. **Plate centre 25 cm in front of the J1 axis on the centre line** (x 0.25, y 0), **long side
running left-right**, so the crack runs left-right. The four corner holes must not be covered. ±3 cm is fine: the
first view finds the plate from its holes and the other views centre on it.

```bash
bash scripts/crack_pipeline.sh depth plate_a 2          # ARM: one go at the fold, 5 views, then home (~3 min)
bash scripts/crack_pipeline.sh depth-report plate_a     # nothing moves (~1-2 min): data/depth_session/plate_a/REPORT.md
```

The arm holds the camera straight down over the plate at 30, 25 and 20 cm, then 1.5 cm either side at 20 cm. At
every view, once the arm is still: 30 colour+depth frames, the left/right infrared images at auto, 4x and 8x
exposure (settings put back afterwards), and at 20 cm also 15 frames at 1280x720. The runner holds each view as long
as the camera needs (up to its 120 s chain wait; sim: 20-35 s per view). Per view the terminal prints where the
plate was found, its top height and its tilt.

**Second orientation** (crack across the stereo baseline instead of along it): arm off, turn the plate 90° on the
same spot (long side pointing at the robot), then
```bash
DEPTH_ARGS="--views h20,h20_a,h20_b --plate-yaw-deg 0" bash scripts/crack_pipeline.sh depth plate_b 2
bash scripts/crack_pipeline.sh depth-report plate_b
```
(The camera cannot be rolled 90° instead: that needs J6 near ±2 rad, the cable is kept within ±1 rad.)

**Reading `REPORT.md`:**
- *Per view*: plate registered (yes), plate-top flatness in one frame and fused (11-11 frames measured 0.27-0.29 mm
  at 19.5 cm and 0.43-0.58 mm at 23-25 cm in one frame; fusing 30 frames should take it well under that).
- *Camera calibration check*: the plate is one object seen from 5 poses; the spread of its centre and its top
  height (15 mm on a z = 0 table) are the camera calibration's error at these poses. A few mm spread / top z off by
  several mm before the hand-eye calibration; ~1-2 mm after it.
- *Along vs across the baseline* (plate_a vs plate_b): a D415 study measured 3x worse depth on edges parallel to the
  stereo baseline ([docs/camera/D405_EXPOSURE_AND_DEPTH_2026-11-12.md](camera/D405_EXPOSURE_AND_DEPTH_2026-11-12.md));
  plate_a has the crack along it. If plate_b reads the groove much better, use that orientation for job 3 too, with
  the plate centre at **x 0.20** (sim 2026-11-12, crack pointing at the robot: at x 0.20 the trace keeps 0.91 N m of
  J2 margin, at x 0.22 only 0.24; the sweep sees just a piece of the crack at the image edge, the scan at 20 cm
  re-centres and sees all of it, 156 mm traced).
- *Groove depth* (`tools/depth_benchmark.py --real`, scored against the STL): `depth ratio` = measured / true groove
  depth. **Already measured on the 12 real 11-11 frames** (evidence/perception/real-plate-2026-11-12/): 0.05-0.11
  from one frame at 13.5-24 cm, 0.16 from 12 views fused, and no wider groove does better: the camera's own depth
  fills the groove. Expect the same from the bursts here; the questions this run answers are whether fusing a burst,
  the turned plate, 1280x720 and the own matcher (next item) change that. Compare the 1280x720 row with h20.
- *Own stereo matcher* (`tools/stereo_groove_study.py --real`, now measured against the plate around the crack):
  `chip p90` several mm = the camera's depth sees into the groove; the `merged` verdict and `reads groove` say
  whether our own matcher on the 4x/8x exposures does better.

Not possible on the arm: the 10-12 cm close-up of `DEPTH_ACCURACY_2026-11-09.md` §6. The fingertip sits 13.8 cm along
the camera's view, and gripper_link must stay above the guard floor, so the camera cannot get closer than ~17 cm to
the plate. Taking the camera off the mount for a tripod session would undo the hand-eye calibration: if wanted, do it
**before** job 1.

## 3. Full pipeline on the printed crack (5 min, ARM)

Plate as in job 2: **centre ~25 cm in front of the J1 axis, crack running left-right.** With the gravity model on, J2's
feed-forward reaches its 10 N m cap (with the runner's 0.05 rad sag margin) once a crack point is ~0.30 m from the J1
axis. At 25 cm with the crack left-right its farthest point is ~0.26 m; at 25 cm with the crack pointing at the
robot its far end is ~0.31 m, too far. `smooth_run` now checks this before the trace is sent and goes home with
"move the plate closer" (sim with the crack at x 0.33: refused that way).

```bash
bash scripts/crack_pipeline.sh smooth spec05 2          # ARM: one go at the fold; viewer off (see below)
```
- Sim at x 0.25 (2026-11-12, fitted end-effector, gravity model on, floor 0.07): crack seen at all 3 sweep stops,
  merged 151 mm, scan at 20 cm, trace 155 mm at 8.7 cm hover, home, runner `completed`. With the hand-eye file in
  force the hover drops toward 5 cm.
- **Clearance** (the 11-11 traces came within ~1 cm of the plate by the measured joints; those runs planned with the
  CAD fingertip and the stock feed-forward): the plan now uses the fitted/measured fingertip. In the sim the lowest
  fingertip point is the scan pose itself (camera 20 cm up, fingertip 13.8 cm along its view): 61.8 mm above the
  surface; the trace at 87 mm. With 30 mrad J2 + 15 mrad J3 of sag: 51 / 76 mm. On the real plate, subtract its 15 mm.
- **After the run (nothing moves)**: `./env.sh python tools/trace_accuracy.py --case spec05`. The run now saves a
  frame every ~0.5 s during the trace; the plate is registered in each and the fingertip (fixed in the camera's
  frame) is put on it: the real distance from the fingertip to the crack and its height above the plate, from the
  camera alone, with no kinematics or calibration in the number. Targets from the 11-11 audit
  (evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/): cross-track <= 3 mm median, <= 6 mm
  max; height within +-5 mm of the plan. (The 11-11 traces looked 3-4 mm off the crack only because three CAD errors
  of 25-70 mm cancelled; the fingertip passed 12 mm above the plate where the plan believed 80.)
  The gripper is in front of the plate in these frames: on the real 11-11 frames turned to trace views ~3/4 register
  (45 of 60, within 0.92 mm; 14 of them from 3 holes, one being under the gripper: scored but flagged
  `three_holes`, ~1.2 mm at the plate's corners, less near the crack), so expect some
  `registered: false` rows; fewer than half registered = look at the frames (lighting, plate off the image edge).
  `smooth-sim` now draws the real gripper too (specimens/gripper_view, cut from an 11-11 frame).
- **Watch**: the runner's `max gap` line (11-11: 27.8 ms, 40.6 ms with the viewer, abort at 50 ms): keep the viewer
  off for this run (`VIZ` unset). J2 tracking (11-11: 75 mrad on the trace with the stock feed-forward; with the model
  expect 30-40 mrad moving).
- **The live view** (2026-11-15, `VIZ=1 bash scripts/crack_pipeline.sh smooth CASE 2`): the camera large, with the
  crack model's mask, the crack the sweep found, the planned trace and the fingertip drawn in (labelled with its
  height and distance off the crack line during the trace); the depth (colour range from the scene); a run panel
  (stage, hover, fingertip vs crack, tracking error); the 3D arm, camera and plan; plots. It now runs below the run's
  priority (viewer threads and process at nice 15), its arm and camera updates are separate threads, and the run never
  waits for it (a locked screen stops the viewer reading: the run's calls only queue, closing gives up after 3 s).
  Keep the screen unlocked while it runs, and watch the runner's `max gap` the first time it is on with the arm
  (spec05-07 without it: 24-32 ms of 50).
- **After the run, nothing moves**: `bash scripts/crack_pipeline.sh replay CASE` (add `--start 100` to begin at the
  trace) shows the same view from the saved data, with the camera-measured fingertip height and offset per frame
  (`tools/trace_accuracy.py`). Real run spec07 (2026-11-15) replays this way.

## After each run (nothing moves)

`bash scripts/lab_session.sh after handeye he01` / `after depth plate_a` / `after smooth spec05`: the runner log in
one screen (`tools/arm_run_summary.py`: outcome, gravity model on?, loop gaps vs the 50 ms stall abort, J2 tracking
vs the 100 mrad abort, the error while holding, torque peaks) plus the job's own analysis (hand-eye status, the
depth report, the camera-only trace accuracy). 11-11 for comparison: loop max 40.6 ms, J2 worst 74.4 mrad (stock
feed-forward).

## If something goes wrong

| You see | Do |
|---|---|
| `camera NOT connected` / `USB 2.x` | reseat the plug quickly and firmly (camera end first), `lsusb -d 8086:0b5b`, `bash scripts/handeye.sh camera-check` |
| A rehearsal or a segment REFUSED | nothing ran; copy the refusal line; do not work around it |
| `capture`: `BOARD NOT SEEN WELL` on most poses | the board is not at (0.30, 0) or the lights are off |
| `depth`: `plate ... registration failed` at h30 | a corner hole is covered or in shadow; the session still captures, without re-centring |
| `depth`: `the plate was measured N mm from the planned centre (> 60 mm)` | place it at (0.25, 0) and run again |
| `smooth`: `trace refused before sending ... move the plate closer` | the crack reaches past ~0.29 m: move the plate toward the arm |
| The arm aborts on `tracking` (0.10 rad) | stop; note where; J2 is the usual one (friction band ±16 mrad on top of gravity) |

## What changed overnight (2026-11-12), for the record

- `tools/make_handeye_poses.py`: the pose list is chosen and checked with ONE end-effector, recorded in the list
  (`camera.end_effector`, with its sha256; `generate --end-effector`, default the file in force). Under the fitted
  camera the old (CAD-chosen) list had 4 of 22 poses below 12 corners; the new list (seed 20261113) has the whole
  board in all 22, ≥ 30° of rotation spread about every axis, and still works under the CAD camera.
- `crackvision.handeye solve`: the result carries the `tool` block of the end-effector in force; a tool block that
  records the fingertip as the camera saw it (`observed_in_camera_optical_m`, added to the fitted file) is re-mapped
  through the measured camera pose. Before, selecting the hand-eye file would have put the tool tip back at the CAD
  point (the gripper_link origin, ~5 cm from the real fingertip). `validate` keeps the block when it rewrites the
  file and also prints the spread under the end-effector in force.
- `crackvision.depth_session` + `crack_pipeline.sh depth / depth-sim / depth-report` (job 2).
- **Plate registration from the outline** (`crackvision.specimen_eval`): the whole-image hole search registered 3
  of 12 real frames (one wrongly); finding the plate's outline first and each hole near where it predicts registers
  12 of 12 (~1 px). The depth session's re-centring and calibration check and every `--real` score depend on it.
- **Outline refinement ON in the scan** (`inference.refine_scales: [1.0, 2.0, 3.0]`, `camera_pipeline.filter_burst`):
  on the 12 real 11-11 frames of the plate the centreline error went 0.59-0.85 -> 0.40-0.55 mm (mean; p95 0.98 mm),
  the found crack length 50-75 % -> 86 % on average, the width bias +3..+6 mm -> about +-1 mm. Decisions are
  unchanged; the scan takes ~2.5 s longer.
- **Groove test against the ring's dominant surface** (`crack_filter._dominant_plane`): with the groove filter on
  (specimen mode, the smooth run's default) two real 11-11 views REJECTED the crack as `raised`, because its ring
  reached past the plate's edge onto the table; both are now accepted. A real run scanning such a view would have
  gone home without tracing.
- `smooth_run` refuses a trace over the J2 feed-forward cap before sending it (`gravity_model.worst_ff_gravity`, the
  runner's sag-box check).
- Fixed: `tools/stereo_groove_study.py --real` crashed on any rejected crack component (`reasons` ->
  `reject_reasons`), and measured the groove against the TABLE when the table filled the view (now a ring of plate
  around the crack, `--plane local`).
- Log analysis of the 11-11 runs: `evidence/operator/smooth-run-2026-11-11/log_analysis_2026-11-12/README.md`.
- Recorded now: exposure, gain, median grey and saturation per burst (`smooth_run.json` `bursts`, depth session
  `view.json`), which the 11-11 records lacked.
- Still open: the ROS-side loader (`ros2_ws/.../crackvision_description/end_effector.py`) rejects the extra keys of
  the fitted and hand-eye files (`fit_status`, `fitted_uncertainty`, `observed_in_camera_optical_m`, `remap`,
  `uncertainty`); the Python pipeline used here does not go through it (HANDEYE_KIT.md §8).
