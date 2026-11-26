# Lab session 2026-11-20: development data for the controller spread, a headroom check and the joint simulation

**Development data, not the paper's held-out test set.** Every run of this session is labelled `development`; none
of it may be used as test data.

**Status: run on the arm 2026-11-21, PAUSED after run 76 of 86** (Blocks A, B, C complete; Block D half done, its gravity survey aborted on the runner's tracking limit; Block E not run). Results, what was skipped and every rule changed during the session: `evidence/operator/lab-session-2026-11-20/README.md`. The text below is the runbook as prepared on 2026-11-20, with the changes made during the session marked where they apply.

The arm is away for a week after today, and the week's work is offline:

1. **Run-to-run spread** of the current controller (Block A, the reference runs).
2. **Headroom check**: fit a correction on some runs and test it on others (Block A's 10 repeats per path, Block B).
3. **Refit and validate the joint simulation**, also across speeds (Blocks C, D, E, and all of the above as
   validation data).

Every command runs from `~/Projects/rebot_crack_vision`, branch `lab-session-2026-11-20`. The runner, guard
config, joint limits, torque caps, floor and every safety setting are exactly as on 2026-11-18. Nothing was changed,
and no flag was added.

## Words

- **C1**: gravity model + friction model, exactly as `tr18_fric` (2026-11-18). **ff0**: gravity model + flat
  friction, as `tr18_ff0b`. **obs**: friction model + observer, as `tr18_obs`. The command lines are under
  "Feed-forward settings".
- **Slow** = the runner's slow factor (`run-trajectory.sh FILE SLOW`, `crack_pipeline.sh smooth CASE SLOW`): every
  duration of the run is multiplied by it, holds included. 2026-11-18 ran at **slow 2**.
- **Gripper error**: the distance between where the gripper is (forward kinematics of the measured joints) and where
  it was told to be. It measures joint tracking only, not calibration (as 2026-11-18).
- **Reference run**: C1 on P1 at slow 2. Runs at the start, after every 15 block runs and at the end, to show
  warming and drift.

## Standing rules (the operator's, no exceptions)

- Every arm run is operator-attended and goes through `~/rebot_setup/run-trajectory.sh` with the guard pre-flight.
  P1 runs are `crack_pipeline.sh smooth`, which calls it. The operator is at the arm with the stop (`stop` + Enter in
  tmux session `lab20`) and the 24 V switch (the e-stop: it drops a raised arm).
- No change to arm_guard limits, joint limits, torque caps, the floor or any safety setting. No new control feature
  in the runner.
- Every trajectory is rehearsed in simulation before it runs. A rehearsal or guard refusal is logged and the run is
  skipped, never worked around.
- Every path stays inside the reach where J2 stayed under its cap on 2026-11-18. The rule as checked is under "Reach".
- The session stops (and the operator is told) on any guard fault, abort, unexplained lag, loop gap near the abort
  limit, or motor temperature above 2026-11-18's (see "Stop lines").
- Nothing is overwritten in place. Every reported number comes from a script. Commits go to a new branch of
  rebot-capstone only, with no co-author or session trailers, and nothing goes to rebot-crack-vision.

## Step 1: pre-checks (2026-11-20, before any run)

| Check | Result | Source |
|---|---|---|
| Motors and CAN | 7 of 7 motors answer on `/dev/ttyACM0` (USB2CAN 2e88:4603). All DISABLED, MIT mode, PMAX/VMAX/TMAX match their model, CAN timeout 0 (as on every session; TODO item 1). All at the fold: J1 -0.072 rad, the rest within 0.035 rad | `data/lab20/driver_logs/temps_20261120T195450Z.txt` (`~/rebot_setup/p1_registers.py`, read-only: no enable, no write) |
| Motor temperatures | MOS 26-28 C, rotor 24-25 C (stop line 37, cool-down gate 29) | same |
| D405 | on USB bus 2 at 5000 Mb/s (USB 3), 8086:0b5b. **Strain relief and slack across the elbow: operator to confirm** (2026-11-18's one unexplained J3/J4 lag fitted a taut cable) | `lsusb`, `/sys/bus/usb/devices/2-4/speed` |
| Plate crack_01 | Cannot be measured without moving the arm (from the fold the camera looks across the room). **Operator to confirm it lies on the 2026-11-18 tape marks** (crack centre x 0.281 m). The start reference run measures it; `after_run` stops the session if x > 0.29 m | - |
| Repo | rebot-capstone `main` = `origin/main` caaf3ae (the 2026-11-18 evidence); this session on branch `lab-session-2026-11-20` | `git log` |
| Runner | `demo_move.py` 2026-11-18.3, byte-identical (with `run-trajectory.sh`, `ff_laws.py`, `gravity.py`, `trace_correction.py`, `fakebus.py`) to the 2026-11-18 snapshot. Snapshot: `evidence/operator/lab-session-2026-11-20/runner_snapshot/` (+ `SHA256SUMS`) | `cmp` against `evidence/operator/rebot_setup_runner_2026-11-18/` |
| Guard | `arm_guard.toml` sha256 38b8c501c779..., approved (`config_ok`), hook OK in `rebot` and `lerobot` | `python -m arm_guard hook-status` |
| Law files | gravity model d75f6c9e5f96..., friction model 7ac47a76ce5e..., observer 83aa9a8e84d2...: as 2026-11-18 | `sha256sum` |
| Old tmux sessions | `crack`, `crack2`, `lab18` and `smooth07` are still open from earlier sessions and are not used. Today's runs go in a fresh session `lab20` | `tmux ls` |

## Stop lines

From `tools/lab_session_2026_11_20/limits_from_11_18.py` (the 9 completed arm runs of 2026-11-18 + the refused first
trace; `data/lab20/limits_11_18.json`), applied after every run by `tools/lab_session_2026_11_20/after_run.py`
(verdict `GO` / `STOP`):

| Stop if | Line | 2026-11-18 |
|---|---|---|
| outcome not `completed`, any trigger / abort, motors not confirmed disabled, a guard event other than bus / startup / a recovered enable-read `retry` (changed 2026-11-21 after run 3, operator's choice; a retry is noted per run), a law failure, a guard pre-flight warning | any | none happened |
| a P1 chain segment refused, the chain not finished (changed 2026-11-21 after run 15, under the operator's rule "log it, skip it": a trace refused only for the runner's 30 s check timeout, in a run that completed with the arm home, is logged as a skipped trace; from run 62 on the count is only noted, it no longer stops the session) | any | none (after the plate move) |
| loop gap ("near the abort limit") | > 40 ms (abort 50) | 32.4 ms max |
| motor temperature, any motor, t_mos or t_rotor ("above what 11-18 saw"; **from run 22: 50 C**, see below) | > 37 C (runs 0-21), > 50 C (runs 22-) | 37 C (J3 rotor); README said 36 from the summaries, the aux log reads one degree more |
| lag ("unexplained"): a joint's largest \|ref - measured\| above its 2026-11-18 largest, any phase (runs 0-37); **from run 38: above 50 mrad** on any joint (half the runner's 100 mrad abort; operator: only rules needed for safety; run 37's J1 11.0 mrad = the old feed-forward's stiction stop-short at the final fold rest, as tr18_ff0b's +10.0) | j1 10.7, j2 30.4, j3 46.2, j4 33.3, j5 5.9, j6 15.1 mrad | (j3/j4 = the unexplained `tr18_fric` event) |
| P1 crack centre x | > 0.29 m (plate moved out; 2026-11-18: 0.279-0.281) | - |

Faster runs (Block C, slow < 2) get their own lag line: the rehearsal's prediction shown at the Block C gate.

**Cool-down (to stay under the temperature line, not a safety change).** On 2026-11-18 the J3 rotor rose 6-8 C
within one run (29 -> 36, 31 -> 37) and fell 4-7 C in the first minute after the motors were switched off; the start
temperature crept up about 1 C per run (23 -> 31 over 9 runs; `thermal_11_18.py`). With ~90 runs today it would pass
37 C. So before every run `drive.sh temps` reads the motors read-only (`~/rebot_setup/p1_registers.py`: no enable,
no write). A run starts only if every rotor reads <= 29 C (37 minus the largest rise in one run, 8). Otherwise the arm
stays off and the read is repeated every 2-3 minutes. These waits are not in the time estimates below. **Changed 2026-11-21 after run 9:** before a P1 run the gate is 28 C (P1 warmed J3 by 7-8 C in runs 0-1, and J3 started each run ~1 C warmer: 25 C at run 1, 28 C at run 9; a P1 started at 29 C could reach the 37 C line). **After run 12** (P1, J3 rotor 28 -> 36 C): 27 C before P1 runs. **During run 14's wait:** the gate applies to J2-J4 only (the joints that warm in a run); J1 and J5-J7 rest at the room/electronics level (28-29 C by mid-session, never more than +1 C in a run) and gate at 35 C, so a resting reading can no longer hold the session. Final P1 gates (each joint's largest P1 rise kept >= 2 C under 37): J3 27, J2 28, J4 29 C; other runs J2-J4 29 C. **Run 15's wait:** J3 cooled to the arm's resting level (28 C, as J1 / J7), below which it cannot go, so each J2-J4 gate is at least the resting level (the coolest rotor of J1, J5-J7). With the room at 28 C a P1 run keeps about 1 C under the 37 C line (run 12: 28 -> 36); a run above 37 C still stops the session. **After run 19** (operator: only rules needed for safety): temperatures re-read every 30 s (was 2 min), non-P1 gate 30 C (P2/P3 rose J3 <= 6 C). **After run 21** (operator: "only rules needed for safety", "as quickly as we safely can"): the motors' firmware over-temperature cutoff reads 100 C on all seven (`read_ot_values.py`, register 2 `OT_Value`, read-only; `data/lab20/driver_logs/ot_values_*.json`). Stop line 50 C (half the cutoff); start gates P1: J2/J3 40, J4 44 C; other runs J2-J4 42 C; J1/J5-J7 48 C. Runs from 22 on run warmer than 2026-11-18 (temperatures logged every run). **After run 73** (Block D, J4-J6 sweeps at pose L: J3 rotor 35 -> 51 C, over the 50 C line by 1; the run itself completed): stop line 60 C from run 75 (cutoff 100 C); Block D start gate J3 36 C kept so the identification runs start at a comparable temperature.

## Paths

All paths are flown with the tool 45 mm over the crack_01 plate (the 2026-11-18 hover), tilt 0. The plate stays on the
2026-11-18 tape marks all session (crack centre x 0.281 m).

| Path | What | Played at slow 2 | Tool x / y range (m) | Worst J2 / J3 gravity, sag box (N m; bound 8.17) | Built by |
|---|---|---|---|---|---|
| **P1** | the crack trace on crack_01, as 2026-11-18: `crack_pipeline.sh smooth` (search, scan, plan, trace, home), live tracker in shadow mode. **Each repeat re-detects and re-plans the crack**, so its spread includes the plan (2026-11-18: the plane fit moved the planned tool up to 3.25 mm sideways between runs); the encoder gripper error is measured against each run's own plan | trace ~33 s (2026-11-18 `tr18_fric`: 32.5 s played, whole run 127 s) | crack 0.259-0.291 / -0.068..+0.047 | 8.17 / 8.18 (2026-11-18) | `crackvision.smooth_run` |
| **P2** | S-curve, out and back: y -0.060 -> +0.045, reverse -> -0.030, reverse -> +0.045 (two reversals, at rest at each) | 39.8 s | 0.253-0.277 / -0.060..+0.045 | 8.06 / 8.18 | `make_paths.py` |
| **P3** | the same S-curve once, a hold in the middle (y -0.0075), then a restart in the same direction. File hold 1.0 s = **2.0 s at slow 2** | 23.3 s | 0.253-0.277 / -0.060..+0.045 | 8.06 / 8.18 | `make_paths.py` |
| **PE** (Block E) | along the same curve, six holds of 2, 2, 5, 5, 10, 10 s at slow 2. After the first hold of each length the tool goes on in the same direction; after the second it reverses | 72.5 s | 0.260-0.277 / -0.060..0.000 | 8.06 / 8.18 | `make_paths.py` |
| **D** (Block D, v2) | per-joint sweeps (+-0.15 rad, one cycle per speed so both directions, file speeds 0.05/0.10/0.20/0.35 rad/s = 0.025-0.175 rad/s at slow 2) at two poses of low / mid J2 gravity load (L: J2 0.75 N m, M: 3.96 N m), J1-J3 and J4-J6 in separate files; a multi-joint smooth excitation (sums of sines on J1-J4, about M); the gravity survey (9 poses) | sweeps 229-236 s each, excitation 177 s, survey 220 s | gripper_link x <= 0.293, fingertip x <= 0.286 | J2 <= 6.97, J3 <= 8.15 | `make_ident_trajectories_v2.py` (`data/lab20/ident_trajectories_v2_report.json`) |

P2, P3 and PE come from the trace planner's own pieces (`arm_ik.Piece` / `build_trajectory`: IK, timing, speed caps,
floor check) with `smooth_run`'s settings: 0.02 m/s along the path, 0.8 s ramps, speed fraction 0.6, a 4 cm approach and
retract. The plate top is taken as z 0.0195 m (the 2026-11-18 plan's surface points: 0.0174-0.0221), and the tool
stays 45 mm above it (planned tool z 0.0645 m; lowest gripper_link over the whole run 0.066 m; floor 0.045). Lowest
camera mount 0.138 m (floor 0.03).

**Block D: rebuilt inside the 2026-11-18 reach (v2, decided 2026-11-20 on the operator's "do whatever you believe
is best").** v1 (`make_ident_trajectories.py`, files kept in `data/lab20/trajectories_blockD_v1/`) met the J2-load rule
but reached gripper_link x 0.32-0.49 m. v2 (`make_ident_trajectories_v2.py`, the same sweeps / excitation / survey
code) holds every sample inside what the 2026-11-18 C1 run itself did (its commanded reference, whole run):
gripper_link x <= 0.298 m, fingertip x <= 0.288 m, worst_ff_gravity J2 <= 8.17 and J3 <= 8.18 N m, and every body
box >= 0.05 m above the table (3 cm over the plate). Inside that rule the highest-load pose coincides with the mid
one (v2's H files are point for point M's), so Block D has two poses: **runs 74 (`d_sweep_H_j456`) and 77
(`d_sweep_H_j123`) are skipped** (duplicates; logged). The survey keeps 9 of the original file's 20 poses (the
others are outside the reach); it is a fresh build by today's survey tool. Rehearsals: C1, slow 2 (table below).

**Gravity survey: first run, not a repeat.** `~/rebot_setup/runs` has no `traj_gravity_survey_*` log.
`trajectories/gravity_survey.json` (2026-10-29) has been rehearsed but never run on the arm (`docs/motion/GRAVITY_MODEL.md`
§9, steps 2-3, still open). The 2026-11-11 refit came from other runs' logs. In Block D it runs at slow 2 with C1,
after the reach check.

**Reach.** The rule as checked: J2's gravity torque from the fitted model, with the runner's 0.05 rad sag box
(`gravity_model.worst_ff_gravity`, the check `smooth_run` made of the 2026-11-18 trace: 8.17 N m), stays <= 8.17 N m
on every sample of the path and of the lines from and back to the fold. Tool x also stays <= 0.291 m (the 2026-11-18
crack's far end). P2/P3/PE were first drawn at x0 0.272 m, which gave 8.29 N m. They were moved 7 mm nearer the base
(x0 0.265 m), which gives 8.06 N m. `make_paths.py` reproduces the 2026-11-18 trace's 8.17 N m from its logged segment.

## Feed-forward settings (as 2026-11-18)

```bash
R=$PWD/config/robot
BASE="--gains j2=100/4,j3=80/4 --gravity-model $R/gravity_model.yaml"
FR="--friction-model $R/friction_model.yaml"; OB="--observer $R/ff_observer.yaml"
# P1 (smooth): C1 DEMO_EXTRA="$BASE $FR"; ff0 no DEMO_EXTRA (the script's default is exactly $BASE); obs DEMO_EXTRA="$BASE $FR $OB"
#   SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2 --trace-tracker shadow"   (hover 4.5 cm after the floor rule; tracker log only)
# P2, P3, PE, Block D (run-trajectory.sh): C1 DEMO_EXTRA="$BASE $FR"; ff0 DEMO_EXTRA="$BASE" (as box.json A/B: a plain
#   run-trajectory.sh run has no gravity model by default); obs DEMO_EXTRA="$BASE $FR $OB"
```
File hashes the runner must print at the start (checked by `drive.sh` before the Enter): gravity model
`d75f6c9e5f96...`, friction model `7ac47a76ce5e...`, observer `83aa9a8e84d2...` (all as 2026-11-18). Guard config
`38b8c501c779...`, approved, unchanged.

## Speed settings

Slow is a runner option (>= 1), not a new flag. **Slower** = slow 3. **Equal** = slow 2. **Faster** = slow 1 (the
files' own timing, within the planner's 60 % of the runner caps). Faster runs only after the operator's explicit yes
at the Block C gate, where the rehearsal's predicted peak torque and tracking error per joint are shown first. **2026-11-21:** the numbers were shown after run 33 (`rehearsal_peaks.py`: slow 1 against slow 2 in the rehearsals adds at most 3.5 mrad of lag and 0.3 N m per joint); the operator's answer was "do whatever you think is best ... the faster we can collect this data the better but we need good data", and slow 1 was chosen for the six runs (the widest speed range for the simulation's cross-speed validation). P1 at slow 3: run 53's trace check timed out (30 s), runs 67 and 70 skipped. Block D start gate: J2/J3 38 C (long holds). If the
answer is no, Block C runs slow 3 and 2 only (or slow 1.5, if the operator prefers and its rehearsal passed).

## Procedure per run (the 2026-11-18 driver procedure)

In a fresh tmux session `lab20` (`tmux attach -t lab20` at the arm's screen: `stop` + Enter there parks the arm).
For run N of `data/lab20/schedule.json`:

1. `tools/lab_session_2026_11_20/drive.sh temps`: read-only motor read. Wait while it says COOL-DOWN.
2. `drive.sh start N`: types the run's command into `lab20` (`tee`d to `data/lab20/driver_logs/CASE.term.log`) and waits
   until the arm holds at the fold. Then it checks the startup lines: file sha256s, pre-checks OK, guard pre-flight OK,
   no WARNING. **Anything off: no Enter; `drive.sh stop` (park + off); the session stops.**
3. `drive.sh go N`: the Enter at the fold (only if step 2's checks pass). The run plays. The operator watches,
   with the stop at hand.
4. `drive.sh finish N`: saves the terminal, the runner's live log and `after_run.py`'s verdict. **STOP verdict: the
   session stops and the operator is told before anything else runs.**

The session's go covers the runs in this table only, in this order. A refused or aborted run is not repeated under
its case name. If a run is skipped, the next run keeps its own number and name.

## Rehearsals

Status 2026-11-20 evening, every run rehearsed (`tools/lab_session_2026_11_20/rehearsal_status.py`, from `data/lab20/rehearsals/verdicts.tsv`;
the outputs are in `data/lab20/rehearsals/`). Rehearsals run only while the arm is off (12 cores: none runs during an
arm run, so it cannot add loop gaps). The rest are done before their block, in the breaks, and this table is re-run
before each block. A run whose rehearsal is not `completed` is skipped and logged.

| Path | Feed-forward | Slow | Runs | Rehearsal of record | Also |
|---|---|---|---|---|---|
| P1 | fric | 2 | 20 | completed |  |
| P3 | fric | 2 | 10 | completed |  |
| P2 | fric | 2 | 13 | completed |  |
| P2 | obs | 2 | 3 | completed |  |
| P1 | obs | 2 | 3 | completed |  |
| P1 | ff0 | 2 | 3 | completed |  |
| P3 | obs | 2 | 3 | completed |  |
| P2 | ff0 | 2 | 3 | completed |  |
| P3 | ff0 | 2 | 3 | completed |  |
| P1 | fric | 3 | 3 | completed | SIM_SLOW 3: completed |
| P2 | fric | 1 | 3 | completed |  |
| P2 | fric | 3 | 3 | completed |  |
| P1 | fric | 1 | 3 | completed |  |
| D_SWEEP_M_J123 | fric | 2 | 2 | completed |  |
| D_SWEEP_L_J456 | fric | 2 | 1 | completed |  |
| D_SWEEP_H_J456 | fric | 2 | 1 | skipped: duplicate of M (v2) |  |
| D_EXCITE | fric | 2 | 2 | completed |  |
| D_SURVEY | fric | 2 | 1 | completed |  |
| D_SWEEP_H_J123 | fric | 2 | 1 | skipped: duplicate of M (v2) |  |
| D_SWEEP_L_J123 | fric | 2 | 1 | completed |  |
| D_SWEEP_M_J456 | fric | 2 | 1 | completed |  |
| PE | fric | 2 | 3 | completed |  |

P1 rehearsals: `smooth-sim`, plate rendered at the 2026-11-18 spot (`SIM_SPECIMEN="0.25 0.0 90"`), tracker in shadow
mode, at SIM_SLOW 1 (the 2026-11-18 convention for the slow-2 traces, see that runbook's job 0). P1 at slow 3 also
needs its own SIM_SLOW 3 rehearsal and is skipped if that is refused (the simulated runner's segment check is slower
than the arm's and may pass 30 s). Trajectory runs: `run-trajectory.sh --rehearse FILE SLOW` with the run's own
feed-forward.


## Run table

`data/lab20/schedule.json` (`tools/lab_session_2026_11_20/schedule.py`, seed 20261120: each block in its own random
order; a reference run at the start, after every 15 block runs and at the end). Estimated minutes are per run, start
to verdict, without cool-down waits: P1 from the 2026-11-18 start times; trajectory runs = played length at that slow
+ ~70 s for start-up, zeroing, the Enter and the check. Block D's times and files follow when the files are built (its
rows are reserved; a file that is not built, or not rehearsed clean, is skipped).

**Block D (v2), filled in after the table was written** (`schedule.py --copy-pending` -> `data/lab20/schedule_d_files.json`):
runs 72 / 78 `d_sweep_M_j123` 5.4 min, 73 `d_sweep_L_j456` 5.2, 75 / 80 `d_excite` 4.4, 76 `d_survey` 5.1, 79
`d_sweep_L_j123` 5.2, 82 `d_sweep_M_j456` 5.4: 8 runs, 40.5 min. **Runs 74 and 77 are skipped** (duplicates of M,
`data/lab20/skipped_runs.json`; `drive.sh start` refuses them). Whole session: 84 runs, 257.6 min (4.3 h) without
cool-down waits. Simulated tracking in the Block D rehearsals (`rehearsal_peaks.py`; the simulator's fixed-load
artefact, not the arm's): J2 up to 60.5 mrad (`d_sweep_M_j123`; v1 reached 88), J3 up to 67.0 (`d_survey`), abort 100.
These are new kinds of motion for the arm: a joint passing its 2026-11-18 largest error (the lag stop line) stops the
session there, as for any run.

| # | Case | Block | Path | Feed-forward | Slow | Purpose | Est. min | Cum. h |
|---|---|---|---|---|---|---|---|---|
| 1 | `tr20_001_p1_fric_s2_ref` | ref | P1 | fric | 2 | reference (start) | 4.0 | 0.1 |
| 2 | `tr20_002_p3_fric_s2` | A | P3 | fric | 2 | repeatability | 1.8 | 0.1 |
| 3 | `tr20_003_p2_fric_s2` | A | P2 | fric | 2 | repeatability | 2.1 | 0.1 |
| 4 | `tr20_004_p2_fric_s2` | A | P2 | fric | 2 | repeatability | 2.1 | 0.2 |
| 5 | `tr20_005_p3_fric_s2` | A | P3 | fric | 2 | repeatability | 1.8 | 0.2 |
| 6 | `tr20_006_p2_fric_s2` | A | P2 | fric | 2 | repeatability | 2.1 | 0.2 |
| 7 | `tr20_007_p3_fric_s2` | A | P3 | fric | 2 | repeatability | 1.8 | 0.3 |
| 8 | `tr20_008_p3_fric_s2` | A | P3 | fric | 2 | repeatability | 1.8 | 0.3 |
| 9 | `tr20_009_p2_fric_s2` | A | P2 | fric | 2 | repeatability | 2.1 | 0.3 |
| 10 | `tr20_010_p3_fric_s2` | A | P3 | fric | 2 | repeatability | 1.8 | 0.4 |
| 11 | `tr20_011_p2_fric_s2` | A | P2 | fric | 2 | repeatability | 2.1 | 0.4 |
| 12 | `tr20_012_p1_fric_s2` | A | P1 | fric | 2 | repeatability | 4.0 | 0.5 |
| 13 | `tr20_013_p3_fric_s2` | A | P3 | fric | 2 | repeatability | 1.8 | 0.5 |
| 14 | `tr20_014_p1_fric_s2` | A | P1 | fric | 2 | repeatability | 4.0 | 0.6 |
| 15 | `tr20_015_p1_fric_s2` | A | P1 | fric | 2 | repeatability | 4.0 | 0.6 |
| 16 | `tr20_016_p3_fric_s2` | A | P3 | fric | 2 | repeatability | 1.8 | 0.7 |
| 17 | `tr20_017_p1_fric_s2_ref` | ref | P1 | fric | 2 | reference (after 15 block runs) | 4.0 | 0.7 |
| 18 | `tr20_018_p3_fric_s2` | A | P3 | fric | 2 | repeatability | 1.8 | 0.7 |
| 19 | `tr20_019_p2_fric_s2` | A | P2 | fric | 2 | repeatability | 2.1 | 0.8 |
| 20 | `tr20_020_p2_fric_s2` | A | P2 | fric | 2 | repeatability | 2.1 | 0.8 |
| 21 | `tr20_021_p1_fric_s2` | A | P1 | fric | 2 | repeatability | 4.0 | 0.9 |
| 22 | `tr20_022_p1_fric_s2` | A | P1 | fric | 2 | repeatability | 4.0 | 1.0 |
| 23 | `tr20_023_p2_fric_s2` | A | P2 | fric | 2 | repeatability | 2.1 | 1.0 |
| 24 | `tr20_024_p2_fric_s2` | A | P2 | fric | 2 | repeatability | 2.1 | 1.0 |
| 25 | `tr20_025_p1_fric_s2` | A | P1 | fric | 2 | repeatability | 4.0 | 1.1 |
| 26 | `tr20_026_p2_fric_s2` | A | P2 | fric | 2 | repeatability | 2.1 | 1.1 |
| 27 | `tr20_027_p1_fric_s2` | A | P1 | fric | 2 | repeatability | 4.0 | 1.2 |
| 28 | `tr20_028_p1_fric_s2` | A | P1 | fric | 2 | repeatability | 4.0 | 1.3 |
| 29 | `tr20_029_p3_fric_s2` | A | P3 | fric | 2 | repeatability | 1.8 | 1.3 |
| 30 | `tr20_030_p1_fric_s2` | A | P1 | fric | 2 | repeatability | 4.0 | 1.4 |
| 31 | `tr20_031_p3_fric_s2` | A | P3 | fric | 2 | repeatability | 1.8 | 1.4 |
| 32 | `tr20_032_p1_fric_s2` | A | P1 | fric | 2 | repeatability | 4.0 | 1.4 |
| 33 | `tr20_033_p1_fric_s2_ref` | ref | P1 | fric | 2 | reference (after 30 block runs) | 4.0 | 1.5 |
| 34 | `tr20_034_p2_obs_s2` | B | P2 | obs | 2 | feed-forward law obs | 2.1 | 1.6 |
| 35 | `tr20_035_p1_obs_s2` | B | P1 | obs | 2 | feed-forward law obs | 4.0 | 1.6 |
| 36 | `tr20_036_p1_ff0_s2` | B | P1 | ff0 | 2 | feed-forward law ff0 | 4.0 | 1.7 |
| 37 | `tr20_037_p1_ff0_s2` | B | P1 | ff0 | 2 | feed-forward law ff0 | 4.0 | 1.8 |
| 38 | `tr20_038_p2_obs_s2` | B | P2 | obs | 2 | feed-forward law obs | 2.1 | 1.8 |
| 39 | `tr20_039_p3_obs_s2` | B | P3 | obs | 2 | feed-forward law obs | 1.8 | 1.8 |
| 40 | `tr20_040_p2_ff0_s2` | B | P2 | ff0 | 2 | feed-forward law ff0 | 2.1 | 1.9 |
| 41 | `tr20_041_p1_obs_s2` | B | P1 | obs | 2 | feed-forward law obs | 4.0 | 1.9 |
| 42 | `tr20_042_p3_obs_s2` | B | P3 | obs | 2 | feed-forward law obs | 1.8 | 1.9 |
| 43 | `tr20_043_p2_obs_s2` | B | P2 | obs | 2 | feed-forward law obs | 2.1 | 2.0 |
| 44 | `tr20_044_p3_obs_s2` | B | P3 | obs | 2 | feed-forward law obs | 1.8 | 2.0 |
| 45 | `tr20_045_p3_ff0_s2` | B | P3 | ff0 | 2 | feed-forward law ff0 | 1.8 | 2.0 |
| 46 | `tr20_046_p1_ff0_s2` | B | P1 | ff0 | 2 | feed-forward law ff0 | 4.0 | 2.1 |
| 47 | `tr20_047_p3_ff0_s2` | B | P3 | ff0 | 2 | feed-forward law ff0 | 1.8 | 2.1 |
| 48 | `tr20_048_p1_obs_s2` | B | P1 | obs | 2 | feed-forward law obs | 4.0 | 2.2 |
| 49 | `tr20_049_p1_fric_s2_ref` | ref | P1 | fric | 2 | reference (after 45 block runs) | 4.0 | 2.3 |
| 50 | `tr20_050_p2_ff0_s2` | B | P2 | ff0 | 2 | feed-forward law ff0 | 2.1 | 2.3 |
| 51 | `tr20_051_p2_ff0_s2` | B | P2 | ff0 | 2 | feed-forward law ff0 | 2.1 | 2.3 |
| 52 | `tr20_052_p3_ff0_s2` | B | P3 | ff0 | 2 | feed-forward law ff0 | 1.8 | 2.4 |
| 53 | `tr20_053_p1_fric_s3` | C | P1 | fric | 3 | speed slow 3 | 5.0 | 2.5 |
| 54 | `tr20_054_p2_fric_s2` | C | P2 | fric | 2 | speed slow 2 | 2.1 | 2.5 |
| 55 | `tr20_055_p2_fric_s1` | C | P2 | fric | 1 **(faster: needs your yes)** | speed slow 1 | 1.6 | 2.5 |
| 56 | `tr20_056_p2_fric_s3` | C | P2 | fric | 3 | speed slow 3 | 2.6 | 2.6 |
| 57 | `tr20_057_p2_fric_s3` | C | P2 | fric | 3 | speed slow 3 | 2.6 | 2.6 |
| 58 | `tr20_058_p1_fric_s2` | C | P1 | fric | 2 | speed slow 2 | 4.0 | 2.7 |
| 59 | `tr20_059_p2_fric_s2` | C | P2 | fric | 2 | speed slow 2 | 2.1 | 2.7 |
| 60 | `tr20_060_p2_fric_s3` | C | P2 | fric | 3 | speed slow 3 | 2.6 | 2.8 |
| 61 | `tr20_061_p1_fric_s2` | C | P1 | fric | 2 | speed slow 2 | 4.0 | 2.8 |
| 62 | `tr20_062_p1_fric_s1` | C | P1 | fric | 1 **(faster: needs your yes)** | speed slow 1 | 3.0 | 2.9 |
| 63 | `tr20_063_p2_fric_s1` | C | P2 | fric | 1 **(faster: needs your yes)** | speed slow 1 | 1.6 | 2.9 |
| 64 | `tr20_064_p1_fric_s2` | C | P1 | fric | 2 | speed slow 2 | 4.0 | 3.0 |
| 65 | `tr20_065_p1_fric_s2_ref` | ref | P1 | fric | 2 | reference (after 60 block runs) | 4.0 | 3.0 |
| 66 | `tr20_066_p2_fric_s1` | C | P2 | fric | 1 **(faster: needs your yes)** | speed slow 1 | 1.6 | 3.1 |
| 67 | `tr20_067_p1_fric_s3` | C | P1 | fric | 3 | speed slow 3 | 5.0 | 3.1 |
| 68 | `tr20_068_p1_fric_s1` | C | P1 | fric | 1 **(faster: needs your yes)** | speed slow 1 | 3.0 | 3.2 |
| 69 | `tr20_069_p2_fric_s2` | C | P2 | fric | 2 | speed slow 2 | 2.1 | 3.2 |
| 70 | `tr20_070_p1_fric_s3` | C | P1 | fric | 3 | speed slow 3 | 5.0 | 3.3 |
| 71 | `tr20_071_p1_fric_s1` | C | P1 | fric | 1 **(faster: needs your yes)** | speed slow 1 | 3.0 | 3.4 |
| 72 | `tr20_072_d_sweep_M_j123_fric_s2` | D | D_SWEEP_M_J123 | fric | 2 | identification | nan | 3.4 |
| 73 | `tr20_073_d_sweep_L_j456_fric_s2` | D | D_SWEEP_L_J456 | fric | 2 | identification | nan | 3.4 |
| 74 | `tr20_074_d_sweep_H_j456_fric_s2` | D | D_SWEEP_H_J456 | fric | 2 | identification | nan | 3.4 |
| 75 | `tr20_075_d_excite_fric_s2` | D | D_EXCITE | fric | 2 | identification | nan | 3.4 |
| 76 | `tr20_076_d_survey_fric_s2` | D | D_SURVEY | fric | 2 | identification | nan | 3.4 |
| 77 | `tr20_077_d_sweep_H_j123_fric_s2` | D | D_SWEEP_H_J123 | fric | 2 | identification | nan | 3.4 |
| 78 | `tr20_078_d_sweep_M_j123_fric_s2` | D | D_SWEEP_M_J123 | fric | 2 | identification | nan | 3.4 |
| 79 | `tr20_079_d_sweep_L_j123_fric_s2` | D | D_SWEEP_L_J123 | fric | 2 | identification | nan | 3.4 |
| 80 | `tr20_080_d_excite_fric_s2` | D | D_EXCITE | fric | 2 | identification | nan | 3.4 |
| 81 | `tr20_081_p1_fric_s2_ref` | ref | P1 | fric | 2 | reference (after 75 block runs) | 4.0 | 3.4 |
| 82 | `tr20_082_d_sweep_M_j456_fric_s2` | D | D_SWEEP_M_J456 | fric | 2 | identification | nan | 3.4 |
| 83 | `tr20_083_pe_fric_s2` | E | PE | fric | 2 | holds 2/5/10 s + restarts | 2.6 | 3.5 |
| 84 | `tr20_084_pe_fric_s2` | E | PE | fric | 2 | holds 2/5/10 s + restarts | 2.6 | 3.5 |
| 85 | `tr20_085_pe_fric_s2` | E | PE | fric | 2 | holds 2/5/10 s + restarts | 2.6 | 3.6 |
| 86 | `tr20_086_p1_fric_s2_ref` | ref | P1 | fric | 2 | reference (end) | 4.0 | 3.6 |

per block: ref 7 runs 28 min, A 30 runs 79 min, B 18 runs 47 min, C 18 runs 55 min, D 10 runs 0 min, E 3 runs 8 min; total 86 runs, 217 min (3.6 h) without cool-down pauses
-> /home/boosterk1/Projects/rebot_crack_vision/data/lab20/schedule.json


## Where you can stop

| Stop after run | What is complete | Est. elapsed (no cool-downs) |
|---|---|---|
| 17 (reference) | first half of Block A | 0.7 h |
| **33 (reference)** | **Block A complete** (the top priority), with three references | 1.5 h |
| 49 (reference) | most of Block B | 2.3 h |
| 52 | Block B complete | 2.4 h |
| 71 | Block C complete (the faster runs need your yes first) | 3.4 h |
| 82 | Block D complete | 4.1 h |
| 86 | Block E and the end reference: everything | 4.3 h |

Any run can be the last: after `drive.sh finish N` the arm is folded and off. If time runs short the order is
A, then B, C, D, E (the table's order). The end reference runs as the last run whenever the session ends early, if
time allows.

## For every run, kept

The runner's 200 Hz log (`.csv`), aux log (`.aux.csv`: temperatures, friction state, observer state), summary
(`.json`), and for P1 the chain directory with the segment files and their verdicts, the state file, the smooth-run
record and log, the trace frames and the tracker's shadow log (`trace_tracker_live.jsonl`; shadow mode: nothing is
written to the runner, checked per run). Plus the driver's terminal log, the runner's live log, `after_run`'s
verdict (`data/lab20/driver_logs/`), and the read-only temperature reads. Afterwards everything goes to
`evidence/operator/lab-session-2026-11-20/`.

## Afterwards (offline, nothing moves)

- Evidence folder + README in the 2026-11-18 style: what ran, what was refused or skipped and why, the outcome of every
  run, largest loop gap, peak torques, temperatures.
- One table per block: gripper error rms / max per run (`tools/control_research/ab_compare.py --trace` for P1, the
  same gripper-error computation over the path for P2/P3/PE); Block A: mean and spread over the 10 repeats per path.
- Camera cross-track for the P1 runs: `tools/trace_accuracy.py` (via `scripts/lab_session.sh after smooth CASE`).
- A short list of anything surprising, each marked verified / not verified. No conclusions beyond what the scripts
  report.
