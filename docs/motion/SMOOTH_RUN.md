# Smooth run: one command, one go (2026-11-11)

```bash
scripts/crack_pipeline.sh smooth CASE [slow]      # real arm (default slow 2, gains j2=100/4,j3=80/4)
scripts/crack_pipeline.sh smooth-sim [IMAGE [X Y]] # the same run in simulation: fake bus, real guard rules, rendered camera
```

One enabled arm session from the fold back to the fold. You press **Enter once** at the fold, as with every
`run-trajectory.sh` run. `stop` + Enter (or Ctrl-C) parks to the fold and switches off at any time; `off` + Enter
switches off now (the arm drops); the 24 V switch is the e-stop.

| Step | What the arm does | What decides |
|---|---|---|
| 1. sweep | a quick pass, camera looking straight down from 25 cm, over **3 stops** (x 0.31, y -0.12/0/+0.12) | every view of the crack is lifted onto the table and merged into the whole crack |
| 2. move in | the camera goes in a straight line (still looking down) over the middle of the whole crack and holds | the lowest height >= **20 cm** where the move clears the floors (+15 mm) and the whole crack + 1.5 cm fits in the image |
| 3. scan | a 10-frame burst there: crack filter, paths, path3d | no accepted crack here -> home |
| 4. trace | the tool tip goes from the scan pose to the crack, follows it (hover = max(5 cm, 3 sigma of the calibration)), retracts | plan_trace from the scan pose |
| 5. home | back to the fold, every motor off | always, also after any failure |

Defaults are for the **3D-printed crack plate** (`--specimen`: groove filter on, band_plane lift, this run only;
`config/project.yaml` is unchanged). For a paper print, add `--no-specimen` to the smooth_run line in the script.

Live view: `VIZ=1 scripts/crack_pipeline.sh smooth CASE 2` (or `smooth-sim`) opens the Rerun viewer
(`crackvision.live_viz`): the arm (URDF meshes at the measured joints), the wrist camera's live image + crack mask,
the depth point cloud in place, each stop's views of the crack, the merged crack, the planned trace. Record instead:
`SMOOTH_ARGS="--viz-save run.rrd"`. The view only reads; an error in it turns the view off, never the run.

## Where the plate goes (2026-11-12)

**Crack within ~0.29 m of the J1 axis at every point**: plate centre ~25 cm in front of the arm on the centre line,
crack running left-right. With the gravity model on (the default), J2's feed-forward reaches its 10 N m cap, with
the runner's 0.05 rad sag margin, once a trace point is ~0.30 m out (0.20 m: 6.6 N m, 0.26 m: 8.6, 0.30 m: 9.9,
0.34 m: 11.2; hover makes little difference). `smooth_run` runs that check (`gravity_model.worst_ff_gravity`) on the
planned trace before sending it and goes home with "move the plate closer" (`--no-gravity-check` to skip it when
`DEMO_EXTRA` runs without `--gravity-model`). Sims 2026-11-12: crack at x 0.33 refused that way; at x 0.25 the whole
run completed (scan 20 cm, trace 155 mm at 8.7 cm hover). Lowest fingertip point in that run: the scan pose (61.8 mm
above the surface; the fingertip is 13.8 cm along the camera's view), 51 mm with 30 mrad J2 + 15 mrad J3 of sag.
Crack pointing at the robot instead (better for the D405's depth, see docs/camera/D405_EXPOSURE_AND_DEPTH_2026-11-12.md):
plate centre at x 0.20 (sim: J2 margin 0.91 N m incl. the sag box and the return; at x 0.22 only 0.24 N m). The
sweep at x 0.31 then sees the crack cut at the image edge (merged length 91 of 156 mm); the scan, re-centred 20 cm
above it, sees all of it. Session plan: [../LAB_SESSION_2026-11-12.md](../LAB_SESSION_2026-11-12.md).

## Measuring the trace from the camera (2026-11-12)

The run records colour + depth frames during the trace (`<case>_smooth/trace_frames/`, `--no-trace-frames` to skip);
`./env.sh python tools/trace_accuracy.py --case CASE` registers the plate in each and reports the fingertip's
cross-track distance to the true crack and its height above the plate, without kinematics or calibration.
`SIM_SPECIMEN="0.25 0.0 90" scripts/crack_pipeline.sh smooth-sim` rehearses it on the rendered 3D-printed plate
(the fake bus's plant uses plain URDF gravity, so with the fitted gravity model the simulated arm rides ~20 mm high:
the simulated numbers are the simulator's, not a prediction).

## How it works

- `~/rebot_setup/demo_move.py --chain DIR` (run-trajectory.sh passes it through `DEMO_EXTRA`): after the first
  segment (fold -> search stop 0) the runner HOLDS the segment's end and plays `DIR/seg_001.json`, `seg_002.json`, ...
  as they appear. Each one is checked in a background thread while the arm holds: first point within 0.03 rad of the
  held pose, joint limits and speed caps, the gripper floor, **the return from its end to the fold**, and the
  arm_guard pre-flight. A refused segment is written as `seg_NNN.refused.json` and the run goes home. `DIR/finish`,
  or 120 s with no next segment (e.g. the orchestrator died), -> the runner returns to the fold and switches off.
- `crackvision.smooth_run` never talks to the motors: it reads the runner's state file, captures at rest, decides,
  and writes the next segment. Record: `data/crack_trace/CASE_smooth/smooth_run.json` (+ stop images, the segments,
  `trace_preview.png`).
- The way home from every segment's end is checked too (path + arm_guard pre-flight); a check that takes more than
  30 s is a refusal. `status.json` in the chain directory says what has been played / refused.
- Control-loop gaps: a check runs beside the 200 Hz loop. Real runs on 2026-11-11 peaked at 27.8 ms (no viewer) and
  40.6 ms (viewer, while the orchestrator planned) against the 50 ms stall abort; since then the orchestrator runs
  `nice -n 10` with 4 math threads and the check hands over the GIL every few hundred microseconds. Watch the
  runner's `max gap` line.

## Floor

The gripper_link floor is **0.04 m** (was 0.12 m, the 2026-10-17 demo rule) in `config/robot/arm_guard.toml`,
`crackvision.arm_ik.GRIPPER_FLOOR_Z_M` and the runner's `TABLE_Z_MIN`. The planner keeps the tip 1.5 cm above it. The
guard refuses to run on the real arm until the operator re-approves the config:

```bash
cd ~/Projects/rebot_crack_vision && git diff config/robot/arm_guard.toml     # review: only the gripper_link z_min
~/miniconda3/envs/rebot/bin/python -m arm_guard approve --by <you> --note "gripper_link floor 0.04 for close tracing"
```

## Simulation results (2026-11-11)

| print at | result |
|---|---|
| (0.33, -0.02) | found at stop 1, scan at 15 cm, trace 157 mm at hover 5.6 cm, home; runner `completed` |
| (0.38, 0.17) | stop 1 no crack, found at stop 2 (cut by the image edge), the scan re-centred it, trace, home |
| out of reach | 6 stops, no crack, home; smooth_run exit 3 |

The hover now sits on the 3-sigma calibration floor (5.6 cm): hand-eye calibration (`docs/calibration/HANDEYE_KIT.md`)
is what brings it lower.
