# Lab session 2026-11-15: hand-eye calibration, depth test, full pipeline (3 runs)

> **Public copy.** This folder holds the session record, the reports, the per-run summaries, the scripts and the videos. The raw 200 Hz runner logs (`runner_logs/*.csv`), the console transcripts, the slide clips and the camera frames (hand-eye views, depth-session frames, per-run stop and trace frames; about 360 MB) are kept in the private working repository and are available on request.

The three jobs of `docs/LAB_SESSION_2026-11-12.md` on the real arm and D405, plate `specimens/crack_01`. Every arm
run went through `~/rebot_setup/run-trajectory.sh` (guard pre-flight, hold at the fold). The operator was at the
arm with the 24 V switch and gave a go per job. The Enter at the fold was typed by `tools/he_auto.sh` (tmux driver,
stops on any refusal / abort / fault / non-`completed` outcome and never answers the J1 question). 8 arm runs, all
`completed`, no guard fault, no abort.

## Video

**[Overview video, 56 s](video/spec07_showcase.mp4)** (`tools/make_showcase_video.py --case spec07`): title, the three
sweep views with the network's crack, the 3D plan (time-lapse of the Rerun 3D view), the trace drawn only from what the
camera measured (the plate registered in every frame: the point below the fingertip and the path it took, with the
height and distance to the crack per frame), the depth groove, the results (from smooth_run.json, trace_accuracy.json
and the runner log), next steps.

![spec07 trace in the live view](video/spec07_trace.gif)

The real run spec07 in the live view, rebuilt from its saved data (`bash scripts/crack_pipeline.sh replay spec07`,
recorded from the Rerun viewer on a private X display): the trace at 3x above, the whole run at 2x in
[`video/spec07_live_view.mp4`](video/spec07_live_view.mp4). The green planned trace sits a few mm off the red crack
mask in the image: the calibration's remaining error, seen directly. Bottom left: the depth as depth below the plate's own surface (the repo's chain: burst fusion, pointcloud.local_surface with the crack masked out, the noise model, groove candidates, component evidence). On the trace frames the crack reads 0.4-0.6 mm below the plate (median; p90 ~1.5 mm; plate noise 0.2-0.4 mm): verdict "groove", against a true depth of 2-12 mm (the D405's stereo fills the narrow groove; see section 2).

## 1. Hand-eye calibration (session he01)

- Capture: 4 batches, 18/18 poses, 22-25/25 ChArUco corners, reprojection 0.14-0.28 px, J2 measured - planned
  within 28 mrad. Check square measured 49.7 mm, the operator chose 50.0 (likely line-centre measuring).
- Solve: **not consistent**. AX=XB 2.08 deg / 24.7 mm rms; board corners in base 20.1 mm rms, 38 mm max; methods
  disagree by 36 mm; board found at (0.339, -0.026, 0.010) m, 2.7 deg from level (the board was probably placed
  ~4 cm further out than planned: harmless for the solve).
- Validate (4 held-out poses): FAIL against 3 mm, but better than the alternatives on the same poses:

  | transform | corner spread rms / max (mm) |
  |---|---|
  | **handeye_20261115 (new)** | **16.4 / 25.7** |
  | fitted 2026-11-11 (was in force) | 30.1 / 44.3 |
  | CAD | 32.6 / 62.7 |

  The operator kept the new file (`config/project.yaml`); its sigma is the held-out 17.1 mm / 1.23 deg.
- Diagnosis (`tools/diag*.py`, saved data only): the board detection is good (depth vs PnP within ~2 mm), so the
  error is on the arm side. Not explained by joint zero offsets (5 free offsets of 100-190 mrad still leave 6 mm),
  a board moved between batches (9 mm), a loose mount (errors do not follow gravity, R^2 0.35) or a sign flip. The
  errors follow the joint angles (R^2 0.94 rotation); the sideways error flips with J1 (-20 mm at J1 -0.6 rad,
  +25 mm at +0.7): a J1 angle scale of 0.88-0.93 alone halves it (19 -> 8 mm). **Next: measure J1's real rotation
  against its encoder, and its play; then re-capture (5 min of arm time).**

## 2. Depth test (plate_a, views h30 + h25 only)

The 20 cm views were refused before the arm started: with the new transform the gripper would go to z 0.083 m
(< 0.085 = floor + 15 mm). Ran h30, h25 (+ 1280x720 at h25). Plate registered in both, centre spread 1.5 mm;
plate top reads 21.5 mm (15 mm true: the calibration's error), tilt 2.5-3.3 deg; plate-top rms 0.48 mm fused.
Groove depth from the D405's own depth: 7-9 % of the true depth per view, 17 % fused; 1280x720 12.5 % with far
fewer false grooves (44 vs 247 mm2); own stereo matcher: verdict "groove" at h25. `depth_session/plate_a/REPORT.md`.

## 3. Full pipeline

| run | plate | hover planned | outcome | fingertip above plate top (camera, at hover) | cross-track to the true centreline (at hover) |
|---|---|---|---|---|---|
| spec05 | centre ~0.25 m | - | swept, **no crack accepted** (crack beside the gripper in every view: the ring of the depth-step test took in the gripper, plane rms ~9 mm, tilt 78-87 deg) -> home | - | - |
| spec06 | moved out (~0.29 m) | 7.0 cm (guard floor 0.07 bound) | traced 128 mm, home | 58-61 mm (median 61.3) | median 4.05 mm, p95 32 |
| spec07 | same | 4.5 cm (floor 0.045, 2 sigma) | traced 130 mm, home | **35.5-39 mm (median 39.3)** | **median 3.7 mm, p95 6.2, max 8.0** |

Arm: J2 worst 32-38 mrad (abort 100), loop gap max 28-32 ms (abort 50), torque peaks J2 11.4-11.7 N m.

### Changes made during the session (operator's decisions)

- `config/project.yaml`: end-effector in force -> `end_effector.handeye_20261115.yaml`.
- Gripper_link floor 0.07 -> **0.045 m** (operator: "half the distance would be safe"): `config/robot/arm_guard.toml`
  (re-approved, `arm_guard.approved.json` quotes the chat approval), `arm_ik.GRIPPER_FLOOR_Z_M`, and the runner's
  `TABLE_Z_MIN` (`rebot_setup_runner/demo_move.py`, diff `demo_move_floor.diff`; the runner is not in git).
- `smooth_run --hover-sigma-k` (default 3): the hover floor in calibration sigmas, per run; spec07 used 2.
- `config/calibration/handeye_poses.json` refreshed for the new floor (same poses; verify OK).

## Files

`handeye/he01` (views, logs, plan, report), `depth_session/` (session + REPORT), `crack_trace/` (spec05-07: stop
images, overlays, components, segments, trace frames, trace_accuracy; preflights; the simulated rehearsal of spec07),
`runner_logs/` (every runner csv/json/chain of the day), `console/` (the tmux transcripts), `tools/` (the driver and
the diagnosis scripts; they read from the scratchpad paths of the session).

## Open

- J1 scale / play investigation, then a new hand-eye capture.
- The depth-step test should leave out the gripper (as plate registration does) so a crack next to it is not rejected.
- The 20 cm depth views need a view height that clears floor + 15 mm with the new transform.
