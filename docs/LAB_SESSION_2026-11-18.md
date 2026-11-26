# Lab session: feed-forward A/B and one tilted trace (prepared 2026-11-18)

**Run on the arm 2026-11-18: results in `evidence/operator/lab-session-2026-11-18/README.md`** (friction model: gripper
error on the crack 5.66 -> 1.67 mm rms; observer: no gain on the trace; tilt 30 alone: 3.71 mm). The text below is the
runbook as it was written before the session ("nothing here has run on the arm" refers to that time).

Five arm jobs, in this order. Every command runs from `~/Projects/rebot_crack_vision`. Nothing here has run on the
arm. "Sim" numbers come from the simulated runner (fake motor bus, real guard config) of 2026-11-18; "predicted"
numbers come from the tracking predictor of `docs/motion/CONTROL_RESEARCH_2026-11-17.md` §11, which matched the two
real traces of 2026-11-15 to within about 10 % (it reads about 10 % low). "Measured" numbers are from the real runs
spec06 / spec07 of 2026-11-15.

Words used below:
- **Feed-forward**: the torque the runner adds on top of each motor's own position spring. Today it is gravity (the
  fitted gravity model) plus a flat friction term that fades out at low speed.
- **Friction model** (`--friction-model`): a friction term that keeps working at the slow trace speed and switches
  side when a joint turns round.
- **Observer** (`--observer`): a slow correction (0.3 Hz, at most 2 Nm on J1-J3, 0.6 Nm on J4-J6) that learns what
  the model gets wrong. It stops learning 1.5 s after the arm comes to a stop, so it cannot creep during a hold.
- **Tilt**: the angle between the tool and the plate's normal (straight down = 0°).
- **Trace window**: the part of the trace segment where the fingertip follows the crack, from stop to stop (not the
  move from the scan pose, the descent or the retract).
- **Gripper error**: the distance between where the gripper is (forward kinematics of the measured joints) and where
  it was told to be (the same of the commanded joints). It shows joint tracking only, not calibration.

| # | Job | Arm? | Time | Compare with |
|---|---|---|---|---|
| 0 | Desk checks and rehearsals | no | 30 min | - |
| 1 | `box.json` A/B: today, + friction model, + observer | **yes**, 3 runs | 15 min | each other |
| 2 | Crack trace with today's feed-forward (`tr18_ff0`) | **yes** | 4 min | spec07 (2026-11-15) |
| 3 | Crack trace + friction model (`tr18_fric`) | **yes** | 4 min | job 2 |
| 4 | Crack trace + friction model + observer (`tr18_obs`) | **yes** | 4 min | jobs 2 and 3 |
| 5 | Crack trace tilted 30°, today's feed-forward (`tr18_tilt30`) | **yes** | 4 min | job 2 |
| 5b | Optional: tilted 30° + friction model + observer (`tr18_tilt30_laws`), only if jobs 3-4 were good | **yes** | 4 min | job 4 |

**Standing rules.** Every arm step is the operator's: Enter at the fold; `stop` + Enter parks; the 24 V switch is
the e-stop and drops a raised arm. Nothing below changes a guard limit, a torque cap, a gain or a pre-flight check. A
refused segment is read, never worked around. **The plate does not move between jobs 2 and 5**: mark its corners
with tape before job 2. The trace runs compare one crack under different settings; a moved plate makes the
comparison worthless.

**Before you start (2026-11-18 audit).**
- **Use a fresh shell.** Old tmux sessions `crack`, `crack2` and `smooth07` are still open from earlier sessions and may
  carry old `DEMO_EXTRA`, `SMOOTH_ARGS`, `SIM_SPECIMEN` or `REBOT_RUNNER` values (a set `DEMO_EXTRA` replaces the
  runner's default flags). Open a new terminal (or `tmux new -s lab18`) and check `env | grep -E
  'DEMO_EXTRA|SMOOTH_ARGS|SIM_|REBOT_RUNNER|OVERWRITE'` prints nothing.
- **The session's config files are not in git**: `config/robot/friction_model.yaml`, `ff_observer.yaml`,
  `trace_correction.yaml` and `gravity_model_2026-11-17.yaml` are untracked (`gravity_model.yaml` is tracked). A `git
  stash -u`, `git clean` or a branch switch removes them; do none of these today.
- **Runner**: `grep -o 'SCRIPT_VERSION = "[^"]*"' ~/rebot_setup/demo_move.py` must print `2026-11-18.3` (the audit
  fixes of the laws; see "Known behaviour with the new flags").
- **Case names are one per run.** `crack_pipeline.sh smooth CASE` refuses, before anything starts, a CASE whose folder
  `data/crack_trace/CASE_smooth/` already holds a run (`smooth_run.json` or `trace_frames/`): a new run would delete it
  at its start. Pick a new name (e.g. `tr18_ff0b`); `OVERWRITE=1` in front of the command replaces it on purpose.
- **A banner, not an abort**: every runner start (and every smooth-sim summary) prints `ABORT -> controlled PARK back to
  this start pose, then all motors off. 24 V switch = e-stop ...`. That line explains what an abort would do; it is
  printed every time. A real abort is `ABORT: [reason] ...` followed by `outcome: aborted_parked (trigger ...)`.

**Plate position (jobs 2-5):** as for spec07: plate centre **29 cm in front of the J1 axis (measured from the base
centre, not its front edge), on the centre line, crack running left-right**. spec07's crack lay at x 0.28-0.31 m,
y -0.08 to +0.05 m.

---

## 0. Desk checks and rehearsals (arm off)

```bash
bash scripts/lab_session.sh check --quick      # camera USB 3 + lit, board, poses; GO / NO-GO
cd ~/rebot_setup
R=$HOME/Projects/rebot_crack_vision/config/robot
BASE="--gains j2=100/4,j3=80/4 --gravity-model $R/gravity_model.yaml"
FR="--friction-model $R/friction_model.yaml"; OB="--observer $R/ff_observer.yaml"
DEMO_EXTRA="$BASE" ./run-trajectory.sh --rehearse trajectories/box.json 2
DEMO_EXTRA="$BASE $FR" ./run-trajectory.sh --rehearse trajectories/box.json 2
DEMO_EXTRA="$BASE $FR $OB" ./run-trajectory.sh --rehearse trajectories/box.json 2
cd ~/Projects/rebot_crack_vision
```
`lab_session.sh check --quick` is the 2026-11-12 session's desk check, unchanged: the hand-eye board PDF, the
hand-eye pose list, the depth-session views and the camera (it OPENS the D405: connected, USB 3, lit; nothing else may
hold the camera). It checks nothing specific to today: not the runner version, not the friction / observer files, not
the smooth runs (those are the lines below). Its last line says `GO ... Next: docs/LAB_SESSION_2026-11-12.md job 1`:
ignore that pointer; today GO only means the camera is up, and the next step is the rest of this job 0. `--quick`
skips the 11-12 preflight's rehearsals.

Each rehearsal ends `outcome: completed`. The startup lines must name the files: `gravity model for this run`,
`friction model for this run: .../friction_model.yaml (sha256 7ac47a76ce5e...)`, `observer for this run:
.../ff_observer.yaml (sha256 83aa9a8e84d2...)`. A different sha256 means the file changed since this was written.

Rehearse the smooth runs (simulated runner + rendered plate; about 2-3 min each; they write
`data/crack_trace/smoothsim_*`, never a `tr18_*` case):
```bash
R=$PWD/config/robot
BASE="--gains j2=100/4,j3=80/4 --gravity-model $R/gravity_model.yaml"
FR="--friction-model $R/friction_model.yaml"; OB="--observer $R/ff_observer.yaml"
export SIM_SPECIMEN="0.29 0.0 90"
SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2"                     bash scripts/crack_pipeline.sh smooth-sim
SIM_SPECIMEN="0.25 0.0 90" DEMO_EXTRA="$BASE $FR" SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2"  bash scripts/crack_pipeline.sh smooth-sim
DEMO_EXTRA="$BASE $FR $OB" SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2"  bash scripts/crack_pipeline.sh smooth-sim
SIM_SLOW=2 SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2 --trace-tilt 30" bash scripts/crack_pipeline.sh smooth-sim
unset SIM_SPECIMEN
```
**Pass** = the last line of each is `smooth smoothsim_<UTC>: arm run exit 0, smooth_run exit 0; record ...`, with
`runner: outcome: completed` above it, a `tracing the crack ...` line (`tilt_deg=30.0` for the last) and `trace frames
recorded  frames=N`, N > 0. The `runner: ABORT -> controlled PARK ...` line near the top of each summary is the
runner's start banner, not an abort.

The friction-model-alone rehearsal (second line) puts the rendered plate 4 cm closer (`SIM_SPECIMEN="0.25 0.0 90"` for
that line only). At the spec07 spot it fails in the simulator: 4 of 4 rehearsals on 2026-11-18 (runners 2026-11-18.2
and .3) ended `arm run exit 1, smooth_run exit 1` with `runner: ABORT: [tracking] j2 |ref-pos| 0.100 > 0.1` and
`runner: outcome: aborted_parked (trigger tracking: j2 |ref-pos| 0.100 > 0.1)` during the trace, J2 then peaking at
0.124-0.126 rad in the park. That is the simulator's motor model (a fixed rest-pose gravity load: at the spec07 spot its
J2 lags 85-97 mrad in EVERY rehearsal, today's feed-forward 93, both laws 85), not a prediction for the arm (spec07's
real J2 worst: 31 mrad). With the plate at 0.25 it completed 3 of 3 (J2 worst 88 mrad). If you run it at 0.29 anyway,
that abort is the known simulated failure; any other abort reason is not. At `SIM_SLOW=2` it completed 2 of 2 at 0.29
too, but its trace segment check took 27.9-28.3 s of the 30 s allowed, so it is no reliable rehearsal either.

Rehearse the trace lines at the default slow 1, not `SIM_SLOW=2`: at slow 2 the simulated runner checks the trace
segment for 28-30 s and more (it refused 2 of 3 slow-2 rehearsals on 2026-11-18 with `chain: seg_004.json REFUSED ...
the check did not finish within 30 s`), while the real arm checked spec07's in 20.0 s. The tilted trace is short
enough to rehearse at slow 2 (check 11.6-12.9 s). Last re-run of these four lines exactly as written: 2026-11-18,
runner 2026-11-18.3, all `exit 0`.

## 1. `box.json` A/B (ARM, 3 runs)

As in `docs/motion/CONTROL_RESEARCH_2026-11-17.md` §10.4 (b), from `~/rebot_setup` with `R`, `BASE`, `FR`, `OB` as
in job 0, one at a time, the next only if the previous one ended `outcome: completed` with no `GUARD FAULT` and no
`WARNING`:
```bash
DEMO_EXTRA="$BASE" ./run-trajectory.sh trajectories/box.json 2
DEMO_EXTRA="$BASE $FR" ./run-trajectory.sh trajectories/box.json 2
DEMO_EXTRA="$BASE $FR $OB" ./run-trajectory.sh trajectories/box.json 2
```
Afterwards (nothing moves): `python3 ~/Projects/rebot_crack_vision/tools/control_research/ab_compare.py traj_box`
for the newest one, or with the three run names (`traj_box_<stamp>` each; `ls ~/rebot_setup/runs/traj_box_*.csv`) or
their full paths. A short name resolves to the newest MAIN log of that name in `~/rebot_setup/runs` by the UTC stamp in
its name; the side files `<run>.aux.csv` / `<run>.tc.csv` are never taken for a run, the file used is printed first
(`run log for 'traj_box': .../traj_box_<stamp>.csv (newest of N)`), and a name that fits two different runs stops
with the list (2026-11-18 audit: before, `traj_box` could silently read an older run and a `--trace` name could read an
aux file and crash). What to look for: §10.5 of the control report. **Go on to the
crack traces only if the friction-model and observer runs show no ringing (a visible 2 Hz shake), no creep while
holding and no larger worst case than the run as today.**

## 2-4. Three crack traces: today, + friction model, + observer (ARM)

```bash
R=$PWD/config/robot
BASE="--gains j2=100/4,j3=80/4 --gravity-model $R/gravity_model.yaml"
FR="--friction-model $R/friction_model.yaml"; OB="--observer $R/ff_observer.yaml"
SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2"                    bash scripts/crack_pipeline.sh smooth tr18_ff0 2
DEMO_EXTRA="$BASE $FR"     SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2" bash scripts/crack_pipeline.sh smooth tr18_fric 2
DEMO_EXTRA="$BASE $FR $OB" SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2" bash scripts/crack_pipeline.sh smooth tr18_obs 2
```
- `SMOOTH_ARGS` is what spec07 ran with (hover 4.5 cm after the floor rule, hover floor 2 sigma).
- Job 2 has no `DEMO_EXTRA`: the script's default is exactly `$BASE`. **A set `DEMO_EXTRA` replaces the default**, so
  jobs 3 and 4 repeat `$BASE`. Leaving out `--gravity-model` would make the runner refuse `--friction-model` at start
  ("needs --gravity-model"), nothing enabled.
- At the start the runner prints the files and their sha256 (job 0). Check it says `friction model for this run`
  (job 3) and also `observer for this run` (job 4) **before** pressing Enter.
- A case name that already holds a run is refused before anything starts (`case 'tr18_ff0' already holds a run ...
  Nothing was started`): pick a new name, never reuse one to "try again" (the old run's frames and record would be
  deleted). `OVERWRITE=1` only if the earlier run is really to be thrown away.

### What to watch

| When | Expect | Stop (`stop` + Enter) if |
|---|---|---|
| each `chain: seg_00N.json accepted (X s, ...)` | X is the segment's PLAYED length, not the check time (the runner log has no timestamps). The check is what you wait for between `found; checking it while holding` and `accepted`: seg 1-3 about 6 s, **seg_004 (the trace) about 20 s** (spec07: 20.0 s, limit 30 s). Exact check times afterwards from the chain directory (see "The 30 s segment check") | - |
| seg_004 refused `the check did not finish within 30 s` | not expected for a crack like spec07's (sim of the real trace: 19.4-19.7 s with every law set) | nothing to stop: the arm goes home by itself; note it, see "The 30 s segment check" |
| sweep stops and the scan pose (holds of 6-27 s) | the arm still; with the observer it stops learning 1.5 s into each hold | any creep or slow hunting in a hold (observer on): stop, do not run job 4 again |
| the trace | spec07: J2 worst 31 mrad (abort 100), loop gap max 28-32 ms (abort 50) | an audible buzz or a visible shake that grows |
| the end | `outcome: completed`, `all motors DISABLED (confirmed)` | - |

The fingertip in spec07 passed 35.5-39 mm over the plate top (camera, at hover). The new laws make J2 sag less and
swing less, so its lowest point should come out the same or higher. If the fingertip visibly comes within about 2 cm
of the plate: stop. (The rehearsals cannot show this: the simulated motors carry a fixed rest-pose gravity load, so
in them J2 lags up to 85-97 mrad on the tilt-0 trace (62 mrad tilted; the abort is at 100, see job 0) and the
fingertip rides 15-25 mm high. That is the simulation, not a
prediction; spec07's real J2 worst was 31 mrad.)

### Afterwards (nothing moves)

```bash
bash scripts/lab_session.sh after smooth tr18_ff0                 # runner summary + camera-only trace accuracy, per run
bash scripts/lab_session.sh after smooth tr18_fric
bash scripts/lab_session.sh after smooth tr18_obs
python3 tools/control_research/ab_compare.py --trace traj_tr18_ff0_first traj_tr18_fric_first
python3 tools/control_research/ab_compare.py --trace traj_tr18_ff0_first traj_tr18_obs_first
python3 tools/control_research/ab_compare.py --trace traj_spec07_first traj_tr18_ff0_first   # today vs 11-15
./env.sh python tools/trace_tracker_eval.py --cases tr18_ff0 tr18_fric tr18_obs --no-synthetic --out /tmp/trace_tr18_trio
```
The `ab_compare.py` names resolve as in job 1 (newest main log of that name, side files never taken, the file used
printed; full paths work too). `trace_tracker_eval.py --cases` needs its own `--out` (it never writes into the
2026-11-17 evidence); a case whose trace was refused or aborted has no frame on the trace and is skipped with a
`WARNING ... skipped` line, the others are still written. The eval runs the crack model on the GPU (`nvidia-smi`
first). Each `lab_session.sh after` writes `data/arm_run_summary_<case>.json`.
`ab_compare.py --trace` (new, 2026-11-18) measures the trace window only (the crack itself) and the capture holds:
per joint rms / max / mean error (mrad), gripper error rms / max / height (mm), hold offsets, and for law runs the
observer and friction state at the trace start; the last block is B - A. On the real spec07 log it reproduces the
control report's numbers exactly (6.17 mm rms, 11.41 mm max, J2 21.9 mrad).

### What the simulation predicts (trace window, spec07's crack, slow 2)

| | Gripper error rms / max (mm) | J2 rms (mrad) | Capture-hold offsets J1 / J2 / J3 (mrad) | Fingertip height along the trace (camera) |
|---|---|---|---|---|
| spec07 measured (as today) | **6.17 / 11.41** | 21.9 | 6.2 / 11.3 / 13.2 | -4.8 mm mean, 4.4 mm sd vs the plan |
| job 2, today | 5.5 / 9.4 predicted (expect ~6 / ~11, as spec07) | 20.8 | as spec07 | as spec07 |
| job 3, + friction model | 1.8 / 3.4 | 3.7 | about 2 / 2.5 / 6.5 | sd falls toward 1.5-2 mm; mean stays near -4 mm |
| job 4, + observer | 1.15 / 2.7 | 3.6 | 1.5 or less | as job 3 or better |
| job 5, tilt 30, today's feed-forward | 2.8 / 6.8 | 9.9 | as spec07 | fewer frames scored (below) |

- If job 3 comes out near 1.8 mm, the predictor is right where it matters. If it is near 2.7 mm, the real friction is
  about 1.3x the fitted one (predicted then: 2.7 mm; observer then 2.8 mm at tilt 0). Worse than job 2 = stop and
  report.
- The camera's cross-track offset (spec07: tool 3.7 mm median left of the crack) is calibration, not tracking: it
  should not change between jobs 2-4. The height spread should.
- With the observer, J2's extra term (friction + observer) is trimmed at its 10 Nm cap for about 36 % of this trace
  segment in the prediction (16 % with the friction model alone; spec07 35.7 / 15.6 %, spec06 34.7 / 15.5 %, as in
  `docs/motion/CONTROL_RESEARCH_2026-11-17.md` §11.3): at this reach the arm needs more than the cap allows. That limits
  what the observer can do on J2; it is not a fault. At tilt 30 it is never trimmed.

## 5. Crack trace with the tool tilted 30° (ARM)

```bash
SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2 --trace-tilt 30" bash scripts/crack_pipeline.sh smooth tr18_tilt30 2
```
`--trace-tilt 30` (new, 2026-11-18) forces the planner's tilt to 30° for this trace only (allowed 0-30; without it the
planner picks the first of 0, 10, 20, 30° that works, which on spec07 was 0°). It runs with today's feed-forward so
it compares with job 2. If the laws were good in jobs 3-4, an optional **job 5b** (case `tr18_tilt30_laws`, compare
with job 4) runs the same trace with both laws:
```bash
DEMO_EXTRA="$BASE $FR $OB" SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2 --trace-tilt 30" bash scripts/crack_pipeline.sh smooth tr18_tilt30_laws 2
```

**Which way it tilts.** The tool leans 30° away from the arm's base (the wrist moves toward the base, the fingertip
stays on the crack). For a crack running left-right in front of the arm that lean is **sideways to the direction of
travel** (93° from it), not a lead or a lag. The trace line `tracing the crack ... tilt_deg=30.0` confirms it.

**What it changes (planned on spec07's own crack and scan pose, `tools/control_research/tilt_check.py`):**

| | Tilt 0 (spec07) | Tilt 20 | Tilt 30 |
|---|---|---|---|
| Hover above the crack (fingertip) | 45 mm | 45 mm | 45 mm |
| Lowest gripper_link origin (guard floor 45 mm, planner floor 60 mm) | 65.6 mm | 68.7 mm | 70.1 mm |
| Lowest camera housing / mount box (floor 30 mm) | 136 mm | 140 mm | 139 mm |
| Smallest margin to a joint limit | 0.29 rad | 0.51 rad | 0.48 rad |
| Peak J3 speed (share of the planner cap) | 0.60 (slowed 1.39x to keep it) | 0.40 | 0.28 |
| Trace played at slow 2 | 35.1 s, tool 7.4 mm/s | 25.3 s, 10.3 mm/s | 25.3 s, 10.2 mm/s |
| Smooth run J2 pre-check (cap 10 Nm) | 8.71 Nm | 6.37 Nm | 5.28 Nm |
| Runner pre-flight worst J2 / J3 feed-forward, today's ff (cap 10 / 10 Nm) | 8.71 / 7.43 Nm | - | 4.77 / 7.52 Nm |
| Same with friction model + observer (trimmed at 9.95) | 9.95 / 9.95 Nm | - | 8.32 / 9.95 Nm |
| Runner segment check (simulated runner / offline, today's ff) | 19.5 s / 14.6 s | 13.9 s (full sim) | 11.4 s / 8.7 s |
| Guard: accepted, keep-out margin | yes, 21 mm | yes, 25 mm | yes, 25-26 mm |
| Camera axis vs the plate normal | 31° | 11° | 1.5° (looks straight down) |
| Crack in the image on the trace (geometry) | all of it, nearest point 83 px from the fingertip | all, 49 px | all, 31 px |
| Camera to plate along its axis | 169 mm | 177 mm | 182 mm |
| Simulated trace frames: plate registered / crack measured, on the trace | 10 / 10 of 10 | 8 / 11 of 12 | 7 / 8 of 12 |
| Predicted gripper error rms / max, today's ff / both laws | 5.5 / 9.4, 1.15 / 2.7 mm | 3.4 / 7.0, 0.8 / 3.0 mm | 2.8 / 6.8, 0.8 / 2.9 mm |

- **The camera keeps the crack but loses the plate.** At tilt 0 the D405 looks at the plate 31° off straight down; at
  30° tool tilt it looks almost straight down from 18 cm, and the crack stays in the image with the part near the
  fingertip closer to it (31 px instead of 83). But the image then covers only ~35 x 20 cm and the crack sits in its
  lower part, so the plate's outline runs off the image edge: in the simulation 9-11 of 21 trace frames registered the
  plate (tilt 0: all), and on the trace itself the crack model measured the fingertip offset in 8 of 12 frames (tilt 0:
  10 of 10). `trace_accuracy.py` and `trace_tracker_eval.py` will therefore score fewer frames, mostly missing the
  first ~35 mm of the crack. The tracking numbers from `ab_compare.py` (encoders) are not affected. At 20° the
  simulation kept 11 of 12 measured frames: if the camera numbers matter more than the largest tracking gain, run
  `--trace-tilt 20` instead (predicted 3.4 mm rms instead of 2.8).
- **Fingertip assumption.** The fingertip is a fixed point in the camera's frame; tilting does not change that. What
  changes is where a fingertip error lands: an error along the camera's view axis (the least certain one: the far
  side of the finger can be ~10 mm further along it) was 85 % height + 52 % sideways (5 % along) at tilt 0, and is 100 % height,
  2.4 % sideways (2.9 % along) at 30° (`tilt_check.py`, `tip_error_map_per_mm_of_optical_axis`). So the cross-track offset measured by the camera may differ from job 2 (it is calibration
  error and depends on the pose); the height may come out up to ~1.5 mm lower than at tilt 0 for the same finger.
- **Predicted** (trace window, today's feed-forward): gripper error 2.8 / 6.8 mm rms / max instead of 5.5 / 9.4, J2
  9.9 instead of 20.8 mrad rms. About half of that comes from the higher tool speed (the J3 speed limit no longer slows
  the trace), the rest from J2 carrying less load (gravity peak 4.8 instead of 8.2 Nm). With both laws: 0.8 / 2.9 mm.
  J2's extra term never reaches its cap. Only tilt-0 traces at ~7 mm/s have been checked against the arm: this one is
  outside what the predictor was validated on.
- **Rehearsed** end to end at slow 2 (rendered plate at the spec07 spot): today's feed-forward and both laws, each
  `outcome: completed`, trace accepted in 11.8 / 12.9 s, 21 trace frames.

**Watch** as for jobs 2-4, plus: the wrist turns visibly during the move from the scan pose to the crack (that is the
tilt); the trace is about 10 s shorter. **Afterwards:**
```bash
bash scripts/lab_session.sh after smooth tr18_tilt30
python3 tools/control_research/ab_compare.py --trace traj_tr18_ff0_first traj_tr18_tilt30_first
./env.sh python tools/trace_tracker_eval.py --cases tr18_ff0 tr18_tilt30 --no-synthetic --out /tmp/trace_tr18_tilt
# job 5b, if run:
bash scripts/lab_session.sh after smooth tr18_tilt30_laws
python3 tools/control_research/ab_compare.py --trace traj_tr18_obs_first traj_tr18_tilt30_laws_first
./env.sh python tools/trace_tracker_eval.py --cases tr18_obs tr18_tilt30_laws --no-synthetic --out /tmp/trace_tr18_tilt_laws
```

## Optional add-on: the live trace tracker in shadow mode (jobs 2-5)

`--trace-tracker shadow` (new, 2026-11-18; `docs/perception/TRACE_TRACKER.md`, "Live tracker") runs the trace tracker
DURING the trace: every trace frame goes to a worker thread that measures the fingertip against the crack, keeps the
filter and logs one line per frame to `data/crack_trace/<case>_smooth/trace_tracker_live.jsonl`. In shadow mode
nothing goes to the runner: the trace segment is byte for byte the one without the option, no file is written to the
chain directory, and today's runner is used unchanged (no `DEMO_EXTRA` change).

**It is not a separate run.** The flag is ADDED to the `SMOOTH_ARGS` of the job 2-5 commands themselves; same case
names, same `DEMO_EXTRA`, one run per job. Use EITHER these commands OR the plain ones of jobs 2-5, not both (a second
run with the same case name is refused before it starts, see "Before you start"). With the add-on, jobs 2-5 (and 5b)
are, in full (R, BASE, FR, OB as in jobs 2-4):

```bash
SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2 --trace-tracker shadow"                    bash scripts/crack_pipeline.sh smooth tr18_ff0 2     # job 2
DEMO_EXTRA="$BASE $FR"     SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2 --trace-tracker shadow" bash scripts/crack_pipeline.sh smooth tr18_fric 2    # job 3
DEMO_EXTRA="$BASE $FR $OB" SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2 --trace-tracker shadow" bash scripts/crack_pipeline.sh smooth tr18_obs 2     # job 4
SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2 --trace-tilt 30 --trace-tracker shadow"     bash scripts/crack_pipeline.sh smooth tr18_tilt30 2  # job 5
DEMO_EXTRA="$BASE $FR $OB" SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2 --trace-tilt 30 --trace-tracker shadow" bash scripts/crack_pipeline.sh smooth tr18_tilt30_laws 2   # job 5b (optional)
```

**It can simply be on for all four trace runs.** Why it cannot slow or disturb the recording: the frame loop hands
the frame to the tracker with a non-blocking put before it writes the PNGs and never waits for it (a frame arriving
while the tracker is busy replaces the waiting one, logged as skipped); the tracker shares the already-loaded crack
model (no second copy on the GPU) and reads the runner's state file only; any failure in it is logged per frame and
never reaches the run (a tracker that fails to start is logged and the trace runs as without it). Measured on the
recorded spec06/spec07 frames (the loop's PNG/JSON writes with and without the tracker thread on the GPU): the loop's
work per frame grew by 11-13 ms (226 -> 240 ms median; 1.5 % of the 0.8 s period), every frame was recorded; in the
simulated runs the runner's loop gap stayed at 12-14 ms with and without it. The model is warmed up for the tracker
while the runner checks the trace segment (3-4 s, in the tracker's thread), not during the trace. Not measured on
the arm itself: the D405 read inside the loop.
Look for the line `trace tracker  frames=N, on_trace=M, measured=K, written=0, latency_ms_median=...` after `trace
frames recorded`; `written` is always 0 in shadow mode.

**Afterwards (nothing moves; GPU):** for each job run with the add-on (here job 2; the others with their case name),
compare what the live tracker logged with an offline re-run of the same frames, then score both against the plate:
```bash
for c in tr18_ff0 tr18_fric tr18_obs tr18_tilt30; do        # + tr18_tilt30_laws if job 5b ran
  ./env.sh python tools/trace_tracker_replay.py --case $c \
      --live-log data/crack_trace/${c}_smooth/trace_tracker_live.jsonl --out /tmp/replay_$c
done
./env.sh python tools/trace_tracker_eval.py --cases tr18_ff0 --no-synthetic --out /tmp/trace_tr18_ff0
grep -o '"host_minus_color_ms": [0-9.-]*' data/crack_trace/tr18_ff0_smooth/trace_tracker_live.jsonl | sort | uniq -c | tail -5
```
The replay prints first which runner CSV it uses (`runner CSV: ~/rebot_setup/runs/traj_tr18_ff0_first_<stamp>.csv`:
the newest main log of that name, never its `.aux.csv` side file; `--runner-csv FILE` to give one), reads it for the
joint state at each frame, re-runs the same stages and prints `replay vs live log (max |diff|)` per quantity. Expect:
the same frames measured except frames the live tracker skipped (a few skips are normal: the tracker's bench on
spec06/spec07 skipped 2 transit frames per run, frames before the trace that needed the full frame; they appear in the
live log as `skipped: the tracker was still busy` and in the replay's `measured_only_in_one` list; a skipped frame
only means that frame got no live estimate), measurement differences ~0 on the frames both measured (same model, same
ROI path), bias differences of a few tenths of a mm (50 ms published states vs the 200 Hz CSV), latency median ~0.4 s.
Anything else (many skipped frames on the trace, measurement differences over ~0.1 mm, other on-trace flags): keep the
log, do not go on to `apply`. The `grep` line is the camera's measured lag (exposure stamp to host arrival; new,
2026-11-18, TRACE_TRACKER.md "Frame time"): note it; it is logged only, nothing uses it.

`--trace-tracker apply` is NOT part of this session: it needs the runner's `--trace-correction` flag, a shadow run
that matched its re-run, and its own rehearsal (TRACE_TRACKER.md, "Order for the arm").

## The 30 s segment check

The runner checks every segment it is given (path, limits, the guard's pre-flight of every command, the gravity
margin, the way home) while it holds, and refuses a segment whose check takes over 30 s. The arm then stays held and
the smooth run sends it home: safe, but the trace is lost. The runner log does not show the check time (its lines
have no timestamps, and `accepted (35.1 s, ...)` is the segment's played length). It is the time from the segment
file to the runner's verdict file in the chain directory; after a run (here job 2; `runs_sim` for a smooth-sim):
```bash
C=$(ls -d ~/rebot_setup/runs/chain_tr18_ff0_* | tail -1); for s in $C/seg_0??.json; do for v in accepted refused; do a=${s%.json}.$v.json; [ -f "$a" ] && echo "$(basename $s) $v after $(awk "BEGIN{printf \"%.1f\", $(stat -c %.Y $a) - $(stat -c %.Y $s)}") s"; done; done
```
(spec07's chain prints `seg_004.json accepted after 20.0 s`.) Measured that way:

| Trace segment | Played | Check |
|---|---|---|
| spec06 real (2026-11-15) | 36.0 s | 20.4 s |
| spec07 real (2026-11-15) | 35.1 s | 20.0 s |
| spec07 trace in the simulated runner, today / + friction / + both laws | 35.1 s | 19.5 / 19.7 / 19.4 s |
| spec07 trace replanned at tilt 30, simulated runner, today / + friction / + both | 25.3 s | 11.4 / 11.8 / 11.9 s |
| full simulated smooth run at slow 1 (rendered plate at the spec07 spot, its own 20-21 s trace), today / + friction / + both laws | 19.7-20.8 s | 14.1-14.6 / 13.9-14.2 / 18.3-20.5 s |
| full simulated smooth run at slow 2 (same) | 39-42 s | 27.7 s, and > 30 s twice (refused) |
| same, with the runner's `--trace-correction` and the tracker's basis (2026-11-18; not part of this session) | 39.6 s | > 30 s, refused 2 of 2 (without the flag: 27.3 s) |

The check time grows with the played length of the trace (the runner's own gravity sums dominate it). What the two
laws cost is not settled: about 5 % offline (`chain_check.py`); nothing measurable when spec07's recorded trace is
checked in the simulated runner (19.5 / 19.7 / 19.4 s); but about +4 to +6 s (30-45 %) in the full simulated smooth
runs at slow 1 with both laws (18.3-20.5 s against 13.9-14.6 s without the observer; 2026-11-18, runners 18.2 and 18.3).
On the arm, expect the trace check of jobs 4 / 5b to be the longest of the session; spec07 needed 20.0 s of the 30 s. A tilt-0 trace about 50 % longer than spec07's
(a crack of ~19 cm instead of 13 cm, or the same crack planned slower) would pass 30 s on the arm. The tilted trace is shorter and checks in about two thirds of the time.

## If something goes wrong

| You see | Do |
|---|---|
| `crack_pipeline: case '...' already holds a run ... Nothing was started` | nothing moved: give the run a new case name (and use that name in the afterwards commands) |
| `usage error: --friction-model needs --gravity-model` | `DEMO_EXTRA` lost `$BASE`: set it again as above |
| `seg_004.json REFUSED ... did not finish within 30 s` | the arm goes home; note the crack length; do not shorten checks |
| `trace refused before sending ... move the plate closer` | the plate moved out: put it back on the tape marks |
| `no trace: segment 0 ... cannot be traced at tilt [30.0] deg` (job 5) | the planner could not follow 30° here; the arm goes home. Try `--trace-tilt 20` |
| The arm aborts on `tracking` (0.10 rad) | stop; note the joint and where |
| Creep or hunting in a hold with the observer on | stop; do not raise `bw_hz`; report |

## Known behaviour with the new flags (runner 2026-11-18.3)

- **At a stop, an abort or a guard hold the friction term no longer steps.** Park and guard hold start from the
  MEASURED pose; the friction model keeps its side and counts travel from the new reference, so its term is continuous
  across the jump (before 2026-11-18.3 a reference jump the arm did not travel was counted as travel, so the term
  could step there). In a guard hold it then fades to 0
  (with the observer's decay time; without the observer the runner's own fade); a park continues from the same value
  and follows the park's own travel.
- The observer does not wind up against the cap: a joint whose friction + observer term was trimmed at the cap in the
  previous cycle does not integrate further toward that side (relevant for J2 in jobs 3-4, trimmed ~16-36 % of the
  trace segment in the prediction).
- A law that raises inside the loop is dropped for the rest of the run, the feed-forward falls back to today's
  (gravity model + flat friction) and the run aborts to a normal park: an `ABORT` line naming the law, then
  `outcome: aborted_parked`. Note it; do not rerun that job.
- The pre-flight report now gives the gravity-only margin and the worst-case total margin separately; the refusal rule
  is unchanged.

## What changed for this session (2026-11-18)

Audit fixes of 2026-11-18 (after the first version of this runbook):
- `crack_pipeline.sh smooth`: a case name that already holds a run is refused before anything starts (`OVERWRITE=1`).
- `ab_compare.py` / `arm_run_summary.py` / `lab_session.sh after` / `trace_tracker_replay.py` / `replay_run.py`: a
  run name resolves to the newest main log by UTC stamp, never to a `.aux.csv` / `.tc.csv` side file, the file used is
  printed, and an ambiguous name stops (`src/crackvision/runner_runs.py`).
- `trace_tracker_eval.py`: a case without frames on the trace is skipped with a warning; the others are written.
- `trace_tracker_replay.py`: finds smooth-sim runs too (`runs_sim/`, `$REBOT_RUNNER`, `--runner-dir`), reads
  `<run>.tc.csv` for an apply run's planned reference, maps the simulated runner's clock piecewise, `--latency-ms`.
- `smooth_run`: the camera's own frame timestamps logged next to the arrival time (shadow log);
  `--trace-tracker-latency-ms` (default 0); `--trace-tracker-max-age-s` above 1.5 s refused on the arm; on a refused
  or early-ended trace the tracker is stopped without waiting (the arm goes home at once).
- `crack_trace.plan_trace`: a nearly straight crack whose crack-only plane fit is ill-determined takes the depth
  surface's normal (logged; never the case for any recorded crack: their plans are bit-identical).


- `smooth_run --trace-tracker off|shadow|apply` (`src/crackvision/trace_tracker_live.py`): opt-in; off (default) leaves
  the trace segment byte for byte as before (`tests/test_trace_tracker_live.py`). Optional shadow add-on above.
- `tools/trace_tracker_replay.py`: a recorded run through the live tracker; the check after a shadow run.

- `smooth_run --trace-tilt DEG` (`src/crackvision/smooth_run.py`): opt-in; without it the trace call is unchanged
  (`tests/test_smooth_run_options.py` reproduces the recorded spec07 trace through the new code).
- `scripts/crack_pipeline.sh smooth-sim`: `SIM_SLOW=2` rehearses at the real slow factor (default 1, as before).
- `tools/control_research/ab_compare.py --trace`: compares the crack trace of two smooth runs.
- `tools/control_research/chain_check.py`: the runner's own segment check offline (time, worst feed-forward per joint);
  `--flags "... --trace-correction config/robot/trace_correction.yaml"` also runs the runner's correction-envelope
  check on a segment that carries a basis (2026-11-18).
- `tools/control_research/tilt_check.py`: the tilt table above.
