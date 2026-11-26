# CRACK_TRACE_PIPELINE.md — show trajectories, and the camera-to-trace pipeline (2026-10-23)

> **Status note, 2026-11-26.** This document was written on 2026-10-23, before the pipeline ran on the arm. It has since run on the powered arm: first complete search, scan and trace on 2026-11-11, and repeated on 2026-11-15, 11-18 and 11-21 (`evidence/operator/`). Statements below such as "nothing here has run on the powered arm yet" describe that earlier date.

Two things are built on the guarded runner that already moves the arm (`~/rebot_setup/run-trajectory.sh` →
`demo_move.py`, arm_guard in front of every motor command, [FIRST_GUARDED_RUN.md](FIRST_GUARDED_RUN.md)):

1. **Show trajectories**: the gripper tip draws figures in the air (`tools/make_fancy_trajectory.py`).
2. **The crack pipeline**: the wrist D405 sees a crack, then the arm traces it (`scripts/crack_pipeline.sh`).

Both produce ordinary `crackvision.joint_trajectory/1` files, so the guard's pre-flight, the hold at the fold, Enter to
go and stop/off all work as before. **Nothing here has run on the powered arm yet.** Every arm step is the operator's.

## The shared piece: `crackvision.arm_ik`

- Inverse kinematics for the tool tip on the repo URDF (the file arm_guard checks against), solved by damped least
  squares, with an optional pointing direction for the tool's +X axis. The roll about that axis is left free.
- Paths are followed point by point, each solve starting from the previous one. A joint jump between neighbouring
  points is refused, not smoothed over.
- The tool moves along the path at a set speed with cosine ramps, so it starts and stops smoothly. Pieces marked
  `stop` (a star's corners) come to rest.
- Each trajectory is then slowed uniformly until every joint stays under a fraction of the runner's planned-speed caps
  (0.6 rad/s for J1–J3, 1.2 rad/s for J4–J6): 70 % for the shapes, 60 % for crack traces.
- gripper_link is kept at least 1 cm above arm_guard's 0.12 m floor.

**Workspace fact found on the way:** the tool can point **straight down** only with its tip between z ≈ 0.13 and
0.18 m. Above that, J4 reaches its 1.57 rad limit. Pointing forward, the tip reaches roughly x 0.25–0.45 m and
z 0.3–0.6 m.

## 1. Show trajectories

```bash
./env.sh python tools/make_fancy_trajectory.py --all --out-dir ~/rebot_setup/trajectories/fancy
./env.sh python tools/make_fancy_trajectory.py --shape heart --out OUT.json --x 0.32 --zc 0.45 --size 0.16
```

| Shape | What | Time at x1 |
|---|---|---|
| figure8, heart, rose, lissajous | closed curves drawn on a "wall" 32 cm in front, tool pointing forward | 10–23 s |
| star | 5-point star; stops at every point | 21 s |
| spiral | 3 turns out, then back in | 31 s |
| wave | a sine wave whose amplitude swells and fades, there and back | 19 s |
| helix | a corkscrew moving 8 cm toward the wall (3D) | 15 s |
| showreel | figure8, star and heart in one run | 41 s |
| raster | tool pointing down: a 5-pass lawnmower scan of a 16 × 10 cm patch at z 0.15 m | 30 s |
| crack | tool pointing down: a jagged crack-like line, the motion the pipeline produces | 6 s |

**Gate:** each shape was rehearsed with `run-trajectory.sh --rehearse` (fakebus plus the real guard config) at x1
and x2. That is 22 runs: all completed with no guard fault and a keep-out margin of at least 30 mm (41 mm for the
wall shapes). The IK tip error is under 0.1 mm. Peak joint speed is at most 70 % of the caps; only the helix needed
slowing, by 1.08×. Stills of the MuJoCo replays are in [figures/fancy/](figures/fancy/). The videos are in
`~/rebot_setup/renders/`; to make your own:
`MUJOCO_GL=egl ~/miniconda3/envs/navila/bin/python tools/render_arm_run.py RUN.csv OUT.mp4 --trail`.

**Running one on the arm (operator):**
```bash
cd ~/rebot_setup
DEMO_EXTRA="--gains j2=100/4,j3=80/4" ./run-trajectory.sh trajectories/fancy/figure8.json 2   # half speed first
```
The kd 4 override is recommended: these shapes change direction continuously, and that is what excites the 3.3 Hz
J2/J3 wobble seen on 2026-10-22. Whether kd 4 becomes the default is still the operator's decision.

## 2. Camera → crack → trace

```
search-plan IK: the camera, looking straight down, visits 6 stops over the table (base x 0.26/0.36, y -0.15/0/0.15,
            25 cm up, 3 s rest each; ~34 s). Each stop is IK-solved for the camera, and the sweep is rejected if the
            camera housing or mount would come within 3 cm of the table anywhere, including the runner's move from
            the fold and back. Stops that cannot be reached are dropped (fewer than 2 left = refused). Rehearsed.
search CASE ARM + CAMERA. run-trajectory.sh plays the sweep while crack_trace search-capture waits at every stop for
            the arm to rest, grabs a burst, runs the crack model on its 3 sharpest frames (burst vote), keeps the
            components the crack gate accepts, and lifts the best one's centroid to base_link (surface depth from a
            ring around it, plus the measured pose). The best stop is the highest-scoring accepted crack that does
            not touch the image edge. Result: data/crack_trace/CASE_search/search_result.json with per-stop overlays
            (accepted red, rejected yellow) and per-stop component tables.
scan-plan   (--from-search CASE centres it on that crack.) IK: camera 25 cm above the target (default table x=0.30, y=0), looking straight down
            -> data/crack_trace/scan.json (holds that pose 15 s), rehearsed
scan CASE   ARM + CAMERA. run-trajectory.sh drives the arm to the scan pose, with demo_move.py --state-file
            publishing the measured pose. Meanwhile crack_trace capture waits until the arm has rested at the scan
            pose, grabs a 10-frame burst, keeps the sharpest frame and writes the case: RGB, aligned depth, and the
            §9 capture record with the MEASURED joint angles. Then the crack gate (model on the 3 sharpest frames,
            vote, per-component table) and paths on the accepted components only. The arm returns to the fold.
plan CASE   path3d (pixels -> base_link surface points) -> trace: the tool tip follows the best accepted crack
            (its longest main-path segment; --all-paths: every crack and branch, up to 3 segments) at a hover
            height, pointing into the surface; approach and retract 4 cm above.
            Writes data/crack_trace/CASE_trace.json, a preview, and a plan report. Rehearsed at x1 and x2.
trace CASE  ARM. run-trajectory.sh plays the trace.
```

```bash
bash scripts/crack_pipeline.sh search-plan               # once
bash scripts/crack_pipeline.sh search crack01 2          # arm + camera: the camera looks down over the table (half speed)
bash scripts/crack_pipeline.sh scan-plan --from-search crack01   # scan pose centred on what it found
bash scripts/crack_pipeline.sh scan  crack01             # arm + camera (Enter at the fold, as usual)
bash scripts/crack_pipeline.sh plan  crack01             # then LOOK at data/crack_trace/crack01_trace_preview.png
bash scripts/crack_pipeline.sh trace crack01 2           # arm, half speed
bash scripts/crack_pipeline.sh demo                      # all of it offline, no hardware (about 3 minutes)

# the first run on the powered arm: follow docs/motion/FIRST_CRACK_RUN.md
bash scripts/crack_pipeline.sh preflight                 # go/no-go at the desk (rehearsals only; nothing moves)
bash scripts/crack_pipeline.sh bench --live              # camera, arm off: aim at the print (Ctrl-C to stop)
bash scripts/crack_pipeline.sh bench print01             # camera, arm off: crack gate table + overlay + verdict
bash scripts/crack_pipeline.sh session print01           # search -> scan-plan -> scan -> plan -> trace, yes per step
bash scripts/crack_pipeline.sh archive print01           # copy the run into evidence/operator/first-crack-run-<date>/
```

The operator's runbook for the first run on the arm, with the physical setup, the decisions that are the operator's
and a "you see / it means / do this" table, is [FIRST_CRACK_RUN.md](FIRST_CRACK_RUN.md).

**The preview is the human check.** It shows the camera image with the accepted crack components in red, the
components the crack gate rejected in yellow, and the planned path projected back into the image in green; a
circle marks the start. Each accepted component carries its number (`#id`) at its centroid, and the bottom left
lists them, best first: length and width in mm, mean probability, ridge fraction, flank asymmetry, tortuosity,
width variation and working distance (`JOINT?` when the straight-and-even flag is set). If green does not sit on
red, or the traced component is not the crack you laid down, do not run it.

### The crack gate (2026-10-28)

The model's argmax mask also holds crack-like background: texture blobs, specks that flicker between frames, and
on the 2026-10-22 desk recording a lamp frame 1.9 m away that the old chain called a crack in all 30 frames.
`crackvision.crack_filter` decides per connected component, before anything is skeletonised (measurements and
reasoning: [CRACK_SELECTION_RESEARCH.md](../perception/CRACK_SELECTION_RESEARCH.md)):

| Gate | Default (`config/project.yaml` `crack_filter:`) | Needs |
|---|---|---|
| hysteresis: a confident core | seed p > 0.9, grown into p > 0.5 | - |
| confidence | component mean p >= 0.8 | - |
| length | skeleton >= 15 px; >= 10 mm | -; depth |
| width | <= 10 mm | depth |
| working distance | ring depth 0.07-0.50 m | depth |
| in the surface | ring plane residual <= 3 mm, plane tilt <= 60 deg, interior within 5 mm of the plane | depth |
| dark ridge | >= 50 % of skeleton pixels on a black-hat response >= 8 grey levels | grey image |
| stable | pixel in >= 2 of the 3 sharpest burst frames | burst |
| joint / seam | tortuosity <= 1.08, width CV <= 0.30, width >= 2 px: **flagged, not rejected** (`joint_reject: false`) | - |
| printed text (2026-11-05) | straight (sideways spread <= 0.42 of its thickness) and its darkness interrupted >= 0.40 times per row height along its own axis: rejected `text_like` (`text_veto: true`) | grey image |
| groove (2026-11-05) | interior against the ring plane, threshold 3 x the measured depth noise (>= 1 mm): `verified` / `flat` / `raised` / `unverified`. **Off by default** (`groove_filter: false`: a crack printed on paper has no groove); on, `flat` and `raised` are rejected, unverified ones only flagged `depth_unverified` | depth |

The last two rows and their measurements: [OVERNIGHT_2026-11-05.md](../OVERNIGHT_2026-11-05.md) §5 (the 2026-10-30
search picked the printed caption under the crack photo; with the text row it is rejected at all four stops).

A gate without its input (no depth map) is skipped and named in the table's `gates_skipped`; with a depth map, a
component without valid surface depth around it is rejected. The table (`data/camera/CASE/CASE_components.json`,
schema in [INTERFACES.md §3.15](../INTERFACES.md)) is printed by `capture` and drawn on the preview.

Flags: `capture --no-filter` and `search-capture --no-filter` restore the previous behaviour exactly (batch
segment stage with TTA on the raw mask; whole-mask centroid, stops ranked by pixel count, `--min-px`).
`capture --tta` runs the in-process model with mirroring (124 ms instead of 56 ms a frame). `plan --all-paths`
traces every crack and branch, `--max-segments N` caps it. `scripts/camera.py snap --filter` and `live --filter`
use the same gate (off by default there). The Phase-1 batch chain (`run_test.sh`) is unchanged unless
`crack_filter.batch: true`.

Run time: the model on 3 frames takes 170 ms (the network is loaded and warmed up while the arm is still moving). The table takes 70-250 ms on the 848 px prints (2k-29k mask pixels), less on a single crack.

### How high the tool hovers, and why

- The hover is at least `--hover-m` (default 5 cm).
- It is at least 3σ of path3d's uncertainty along the surface normal. With today's **nominal** camera mount
  (CAD prior, σ 1 cm / 5°) that is about 7.5 cm at a 25 cm view.
- It is raised until the tool tip (= gripper_link while the tool is nominal) stays 1.5 cm above arm_guard's
  0.12 m floor. **For a crack on the table this is the binding rule: the tool traces about 14 cm above it.**
- Where the wrist cannot point straight down at that height, the whole segment is tilted 10°, 20° or 30° (away
  from the base). The tilt is chosen per segment, so the motion still mirrors the crack. The demo needed 10°.

The camera mount and the tool tip stay **nominal** until GEOM-05 (hand-eye) and GEOM-07 (tool pivot) calibrate them.
path3d therefore marks every real case `execution_eligible: false`, and the trace carries that flag and its reasons
in `source`. Expect the traced path to be offset from the crack by up to a few centimetres. The hover is sized for
this.

### Verification (offline, 2026-10-23)

- **Geometry chain against ground truth** (`tools/synth_scene3d.py` case, `crack_trace check`): the planned surface
  path is within **0.51 mm** of the true crack (mean 0.25 mm).
- **Real model, rendered scene, exact pose** (`make-replay` of crack test print #1 on the table, capture against a
  stationary state stream): the model found the crack. The planned surface path lies on the print's plane to
  **0.04 mm**, and the preview overlays the mask.
- **`demo`, end to end** ([evidence](../../evidence/crack_trace/offline_demo_2026-10-23/)):
  - the scan pose is rehearsed with the real guard config while demo_move.py publishes its simulated measured pose;
  - capture settles on that stream, and the model finds one 208 mm crack;
  - plan: hover 14.3 cm, tilt 10°, 14.6 s;
  - rehearsal at x1 and x2 completes with no guard fault and a keep-out margin of at least 18 mm.

  The surface comes out 5 mm low here, and that is expected. The image was rendered at the commanded scan pose, but
  the simulated arm sags 0.03 rad under gravity, and the capture correctly records the measured pose. On the real
  arm, image and pose come from the same moment.
- **The real D405 recording of 2026-10-22** (a desk, no crack): capture works on it and correctly reports *no crack
  found: nothing to trace* (exit 3).
- Tests: `tests/test_arm_ik.py` and `tests/test_crack_trace.py` (34). Runner: `test_guarded_runs.StateFile` (2), and
  all 43 runner tests pass with the change.

### Verification with the crack gate (offline, 2026-10-28)

`scripts/crack_pipeline.sh demo` (2 min 44 s, print #1 at (0.34, -0.12)): every one of the 6 stops accepts exactly
one component, 218-222 mm where the print is whole (75 and 115 mm at the two stops that cut it off at the image
edge). The best stop is now 5 (score 202; before, stop 0 by pixel count), with the centre at (0.336, -0.116). At the
scan, capture accepts 1 of 1 (218 mm, 3.0 mm wide, p 0.91, at 25 cm, depth used) and plan traces it as before: 209 mm,
hover 13.8 cm, tilt 10 deg, 14.6 s. Both rehearsals complete with no guard fault and a keep-out margin of at least
18 mm. On the crack-free desk recording the gate accepts nothing in 30 of 30 frames; before, all 30 counted as
a crack. Per-print numbers, the no-crack controls and what still gets through are in
[CRACK_SELECTION_RESEARCH.md, Results](../perception/CRACK_SELECTION_RESEARCH.md). Tests: `tests/test_crack_filter.py`
(17, including the real-model desk-frame and print-#1 checks).

### Runner change (`~/rebot_setup/demo_move.py` 2026-10-23.1)

`--state-file FILE`: about 20 times a second the runner writes the measured pose as `rebot.arm_state/1` JSON, with an
atomic replace. The file holds physical joint angles (the J1 reference is removed), the segment kind
(approach/trajectory/return), the velocities and the wall time. The option only adds output: a write error stops the
publishing, never the run. A stale file is deleted before the run starts. Snapshot:
[evidence/operator/rebot_setup_runner_2026-10-23](../../evidence/operator/rebot_setup_runner_2026-10-23/README.md).

### What "physically can't" is checked against

Every trajectory the pipeline writes is refused unless all of these hold; the runner's own path check and the guard's
pre-flight then check it again:
- every point is reachable by IK (position and pointing within tolerance), 0.05 rad inside the URDF joint limits;
- no jump between neighbouring joint solutions (a branch change);
- gripper_link at least 13.5 cm above the base plane (the guard's floor is 12 cm), and each tilt/hover candidate is
  followed through approach, trace and retract;
- **the D405 housing and its mount, and the arm's gripper boxes, at least 3 cm above the table over the whole run**,
  including the runner's min-jerk move from the fold to the first point and back (`arm_ik.check_motion_clearance`);
- joint peak speeds at most 60 % of the runner's caps; the runner and the guard pre-flight, with the real guard config,
  then accept every command cycle.

The scan pose clears the table by at least 209 mm at the camera and mount.

### The search, verified offline (2026-10-23)

`scripts/crack_pipeline.sh demo` (2 min 44 s) hides crack print #1 at (0.34, -0.12), off-centre. The sweep is rehearsed
at x1 and x2; the model runs at every stop (all six see it); the best stop (0) puts the crack at (0.337, -0.114),
within 6 mm; the scan re-centres on it (J1 -0.34 rad); the scan is captured; the trace is planned (209 mm, hover
13.9 cm); both rehearsals complete with no guard fault. A joint discontinuity found on the way (the roll about the
optical axis is free, so a separately solved stop pose differed by 0.04 rad from where the leg arrived; J6 would have
needed 0.86 rad/s) is fixed by resting each stop at its leg's arrival pose. The camera's footprint at 25 cm is about
49 x 27 cm of table.

### Before the first real crack run

Follow [FIRST_CRACK_RUN.md](FIRST_CRACK_RUN.md) (preflight, bench, session, archive). In short:

1. The D405 must be on the wrist mount as end_effector.yaml assumes: the gripper face that points up at the fold,
   with the stock 15° Seeed mount. Check it visually.
2. Lay the print flat at about x 0.30 m, y 0 (in front of the base), lit evenly, matte paper.
3. Run `scan-plan` and rehearse it, then run `scan` at x2 and look at the overlay. Run `plan`, look at the preview,
   then `trace` at x2 with the kd 4 override.
4. If the trace is offset from the crack, that offset is the calibration error, which GEOM-05/07 fix. Do not lower
   the hover to compensate.
