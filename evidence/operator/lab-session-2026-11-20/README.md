# Lab session 2026-11-20 (run on the arm 2026-11-21): development data for the controller spread, a headroom check and the joint simulation

> **Public copy.** This folder holds the session record, the schedule, the guard events, the runner snapshot and the offline analysis (tables, and three of the 27 per-run montages). The raw 200 Hz runner logs, the per-run camera frames, the driver logs and the rehearsal archive (about 1.4 GB) are kept in the private working repository and are available on request.

**Development data, not the paper's held-out test set.** Every run here is labelled `development`.

**Status: PAUSED after run 76 of 86.** Blocks A, B and C are complete; Block D is half done (its gravity survey aborted,
see "Run 76"); Block E and the last two reference runs were not run. The session can be resumed at run 78 (see
"To resume"). The offline analysis of the brief's step 5 is done for the runs made ("Offline analysis" below):
gripper-error tables per block with the Block A mean and spread, and the camera cross-track of the P1 traces.

Runbook, with every rule and every change made during the session: `docs/LAB_SESSION_2026-11-20.md`. Prepared and
rehearsed 2026-11-20 (the operator had no time that day), run 2026-11-21; the case names keep `tr20_`. Runner
`demo_move.py` 2026-11-18.3, byte-identical to the 2026-11-18 snapshot (`runner_snapshot/`); guard config, limits, caps
and floor unchanged; no flag added. Every arm run went through `~/rebot_setup/run-trajectory.sh` (guard pre-flight,
hold at the fold), typed into tmux session `lab20` by `tools/lab_session_2026_11_20/drive.sh` /
`session_loop.sh`, the Enter sent only after the startup lines passed their checks; the operator was at the arm
with the stop and the 24 V switch for every run.

Words: **C1 / fric** = gravity model + friction model (as `tr18_fric`); **ff0** = gravity model + flat friction (as
`tr18_ff0b`); **obs** = friction model + observer (as `tr18_obs`). **Slow** = the runner's slow factor (2026-11-18 ran
at 2). **P1** = the crack trace on plate crack_01 (`crack_pipeline.sh smooth`, each run re-detects and re-plans the
crack, live tracker in shadow mode: it wrote nothing to the runner in any run). **P2** = S-curve with two reversals,
**P3** = the same curve with a 2 s hold, **PE** = holds of 2 / 5 / 10 s; **D** = identification files. **Lag** = a
joint's largest |reference - measured|.

## What ran (`tools/lab_session_2026_11_20/session_report.py`, `session/analysis/session_runs.md`)

```
runs in the table: 87 (the placement check + 86 scheduled); run on the arm: 74; completed: 73; aborted: 1; skipped: 4; not run: 9
largest loop gap: 35.0 ms (run 46 tr20_046_p1_ff0_s2); hottest motor reading: 51 C (run 73 tr20_073_d_sweep_L_j456_fric_s2)
  j1: largest |ref - measured| 11.1 mrad (run 37); peak |torque| 1.63 N m (run 31)
  j2: largest |ref - measured| 27.0 mrad (run 37); peak |torque| 11.21 N m (run 32)
  j3: largest |ref - measured| 78.4 mrad (run 76); peak |torque| 14.8 N m (run 76)
  j4: largest |ref - measured| 100.5 mrad (run 76); peak |torque| 5.97 N m (run 76)
  j5: largest |ref - measured| 5.4 mrad (run 36); peak |torque| 0.37 N m (run 34)
  j6: largest |ref - measured| 26.1 mrad (run 76); peak |torque| 1.02 N m (run 76)
recovered enable-read retries: 16 in 15 runs
P1 runs: 29; traces accepted 27 (check 12.0-29.9 s of 30), refused on the 30 s check: [15, 53]
```

No guard fault and no guard latch in any run. One abort (run 76, the runner's own tracking limit). All motors
confirmed disabled at the end of every run.

## What was refused, skipped or not run, and why

| Run | What | Why |
|---|---|---|
| 15 | P1, C1, slow 2: the trace segment | refused by the runner: its 30 s segment check did not finish (the longest trace so far, 19.9 s in the file). The arm went home; search and scan data are kept. Logged and skipped (the operator's rule) |
| 53 | P1, C1, slow 3: the trace segment | the same refusal: at slow 3 the trace plays 50 % longer and the check cannot finish in 30 s |
| 67, 70 | P1, C1, slow 3 | skipped after run 53: the same trace at the same slow would be refused the same way |
| 74, 77 | Block D sweeps at pose "H" | skipped: inside the 2026-11-18 reach the high-load pose is the mid pose (the H files are point for point the M files) |
| 76 | Block D gravity survey | **aborted** 55 s into the path, see below. Not repeated |
| 78-86 | Block D sweeps / excitation repeats, reference 81, Block E (PE x3), reference 86 | not run: the operator paused the session after run 76 |

## Run 76: the gravity survey aborted (the only abort)

First run of a gravity survey on this arm (`session/trajectories/d_survey.json`, 9 poses; `~/rebot_setup/runs` held no
earlier survey log). At its second pose (J2 -0.817, J3 -1.250, J4 +0.933 rad) the arm held with J3 37.5 mrad and J4
33.8 mrad off the reference, J3 giving -11.3 N m against a feed-forward of -8.27 and J4 -3.2 N m against -1.85. When the
next move began, J4's error went from 34 to 100 mrad in under a second: `ABORT: [tracking] j4 |ref-pos| 0.100 > 0.1`,
a controlled park to the fold, all motors confirmed disabled, no guard event. Peak torques in that run: J3 14.8 N m,
J4 5.97 N m. In the three other Block D runs (72, 73, 75), at nearby poses, the holding torques were within about
1 N m of the feed-forward (J3 error 6-13 mrad at the hold). Cause **not verified**: the operator, at the arm, thinks
it was the camera cable (taut across the elbow at that pose); the same signature (J3 and J4 lagging together, J2
unaffected) is the unexplained `tr18_fric` event of 2026-11-18. A gravity-model error in that corner of the workspace
is the other candidate.

## Rules changed during the session (all recorded in the runbook when they were made)

The runbook's stop lines came from the 2026-11-18 maxima. During the session the operator said "I dont need rules
unless they are actually needed for safety" and "go as quickly as we safely can", and the lines were moved:

| When | Change | Basis |
|---|---|---|
| after run 3 | a recovered enable-read `retry` guard event is noted, not a stop | one dropped register reply at enable, recovered by the guard's retry; a failed retry refuses the enable |
| runs 9-19 | cool-down gates before each run adjusted several times (28 / 27 C before P1, J2-J4 only, floor at the resting level; re-read every 30 s) | to stay under the 37 C line; 68 of the first 93 minutes (runs 1-17) were cool-down waits, about 30 of them from a gate set below the arm's resting temperature (my error, run 14) |
| after run 15 | a trace refused only for the 30 s check timeout is logged and skipped | the operator's rule for refusals |
| after run 21 | temperature stop line 37 C -> 50 C | firmware over-temperature cutoff read from all seven motors: 100 C (`tools/lab_session_2026_11_20/read_ot_values.py`, `session/driver_logs/ot_values_*.json`) |
| after run 37 | lag stop line: the 2026-11-18 per-joint maxima -> 50 mrad on any joint (half the runner's 100 mrad abort); above the 2026-11-18 maxima is noted | run 37: J1 11.1 mrad against 10.7, at the final fold rest with the old feed-forward |
| before run 55 | the runs faster than 2026-11-18 (slow 1) were run | rehearsal numbers shown to the operator, who left the choice open ("do whatever you think is best"); run 55 at slow 1 came out as run 54 at slow 2 (J2 9.4 / 9.5 mrad, J3 24.3 / 24.6) |
| after run 61 | the count of check timeouts no longer stops the session | a timed-out check sends the arm home |
| after run 73 | temperature stop line 50 C -> 60 C; Block D start gate J3 36 C | run 73: J3 rotor 35 -> 51 C in a 4 min loaded hold |

Consequence for the data: runs 0-21 ran with rotors at 23-36 C, runs 22 on at up to 44 C (Block D up to 51 C); every
run's temperatures are in its aux log and summary.

## Things that were surprising (each marked)

- **Dropped register replies at enable**: 16 recovered retries in 15 runs (2026-11-18 and before: 1 in the guard's
  whole log), on different motors each time. Verified from the guard events (`guard_events_2026-11-21.jsonl`). Cause
  not verified (the USB-CAN link is the suspect: it re-enumerated overnight).
- **The trace segment check sits near its 30 s limit**: 12.0-29.9 s on the accepted traces, two refused. Verified
  (file times, `session/driver_logs/*.after*.json`; `runner_logs/FILE_TIMES.tsv` keeps the times git does not).
  Check time varies run to run for traces of similar length (17.7-29.9 s at slow 2 with C1, 18 traces): cause not verified.
- **Slow 1 tracked like slow 2** on P1 and P2. Verified: Block C gripper error rms, mean of 3 runs each, P1 1.83 mm
  at slow 1 against 1.81 at slow 2, P2 2.05 against 2.08 (and 2.04 at slow 3).
- **Camera cross-track with C1 is larger than 2026-11-18's one C1 run**: median 6.23 mm (mean of 15 runs, sd 0.83)
  against `tr18_fric`'s 1.50 mm; the old feed-forward's three runs read 3.71 mm. Verified as measurements; the cause
  is not verified (plan plane fit, the re-placed plate and calibration are the candidates).
- **Block D heats J3 far more than a trace**: +12 and +16 C in the two 4 min sweep runs (+8 in the excitation, +10 in the aborted survey) against +1 to +8 C in runs 0-71. Verified (aux logs).
- **Run 76's extra load at the survey's second pose**: verified in the log; cause not verified (above).
- **The plate**: put back by hand on 2026-11-21 (no tape marks from 2026-11-18); a check run (`tr20_000`) registered it
  2.6 mm further out and 0.8 deg turned against 2026-11-18 (`session/placement/`), then taped. Verified.

## Offline analysis (the brief's step 5; `analysis/`)

Done 2026-11-21 for the 74 runs made; Block E and the rest of Block D have no data yet. Numbers only: no conclusion
is drawn here beyond what the scripts print.

**Gripper error** (`tools/lab_session_2026_11_20/block_tables.py`; per run in `analysis/block_tables.md`): the distance
between the gripper's position from the measured joints and from the reference joints, mm. Joint tracking only, not
calibration. P1: the trace window (the function behind `ab_compare.py --trace`); P2 / P3: the legs of the path. Mean,
sample sd, min and max over the runs of each row, of the per-run rms and of the per-run max.

Block A, repeatability (C1, slow 2; P1 has 9 traces because run 15's was refused):

| Path | FF | Slow | Runs | rms: mean | sd | min | max | max: mean | sd | min | max |
|---|---|---|---|---|---|---|---|---|---|---|---|
| P1 | fric | 2 | 9 | 2.04 | 0.31 | 1.47 | 2.61 | 4.04 | 0.50 | 3.32 | 4.65 |
| P2 | fric | 2 | 10 | 2.35 | 0.12 | 2.20 | 2.59 | 5.45 | 0.26 | 5.01 | 5.91 |
| P3 | fric | 2 | 10 | 2.51 | 0.36 | 2.07 | 2.98 | 5.23 | 0.20 | 5.00 | 5.74 |

Reference runs (C1 on P1, slow 2; runs 1, 17, 33, 49, 65):

| Path | FF | Slow | Runs | rms: mean | sd | min | max | max: mean | sd | min | max |
|---|---|---|---|---|---|---|---|---|---|---|---|
| P1 | fric | 2 | 5 | 2.15 | 0.35 | 1.80 | 2.59 | 4.26 | 0.78 | 3.33 | 5.35 |

Block B, other feed-forward laws (slow 2):

| Path | FF | Slow | Runs | rms: mean | sd | min | max | max: mean | sd | min | max |
|---|---|---|---|---|---|---|---|---|---|---|---|
| P1 | ff0 | 2 | 3 | 4.82 | 0.26 | 4.52 | 5.00 | 9.06 | 1.25 | 7.63 | 9.97 |
| P1 | obs | 2 | 3 | 2.01 | 0.18 | 1.85 | 2.20 | 4.71 | 0.47 | 4.18 | 5.09 |
| P2 | ff0 | 2 | 3 | 3.99 | 0.13 | 3.87 | 4.13 | 8.14 | 0.31 | 7.85 | 8.47 |
| P2 | obs | 2 | 3 | 1.70 | 0.02 | 1.68 | 1.71 | 5.13 | 0.30 | 4.82 | 5.42 |
| P3 | ff0 | 2 | 3 | 4.29 | 0.12 | 4.19 | 4.42 | 7.10 | 0.04 | 7.05 | 7.14 |
| P3 | obs | 2 | 3 | 1.75 | 0.11 | 1.63 | 1.85 | 4.95 | 0.16 | 4.78 | 5.10 |

Block C, speed (C1; P1 at slow 3 has no trace: the 30 s check):

| Path | FF | Slow | Runs | rms: mean | sd | min | max | max: mean | sd | min | max |
|---|---|---|---|---|---|---|---|---|---|---|---|
| P1 | fric | 1 | 3 | 1.83 | 0.51 | 1.38 | 2.38 | 3.80 | 0.50 | 3.27 | 4.27 |
| P1 | fric | 2 | 3 | 1.81 | 0.13 | 1.68 | 1.93 | 3.46 | 0.22 | 3.21 | 3.62 |
| P2 | fric | 1 | 3 | 2.05 | 0.08 | 1.96 | 2.13 | 4.53 | 0.21 | 4.31 | 4.73 |
| P2 | fric | 2 | 3 | 2.08 | 0.16 | 1.98 | 2.26 | 4.76 | 0.91 | 4.14 | 5.81 |
| P2 | fric | 3 | 3 | 2.04 | 0.21 | 1.86 | 2.26 | 5.15 | 0.67 | 4.41 | 5.73 |

**Camera cross-track of the P1 traces** (`tools/trace_accuracy.py` on each run's trace frames, tabulated by
`cross_track_table.py`; per run in `analysis/cross_track.md`, per-run output and montage in `analysis/acc_<case>/`):
the unsigned sideways distance of the fingertip from the true crack centreline on the frames at hover, camera only.
Mean / sd / min / max of the per-run medians (mm), and the height above the plate top:

| Group | Runs | Cross-track median: mean | sd | min | max | Height median: mean | sd |
|---|---|---|---|---|---|---|---|
| A + ref + check, fric, slow 2 | 15 | 6.23 | 0.83 | 4.41 | 7.53 | 39.8 | 0.45 |
| A only, fric, slow 2 | 9 | 6.29 | 0.72 | 5.08 | 7.26 | 39.7 | 0.38 |
| B, ff0, slow 2 | 3 | 3.71 | 1.57 | 2.08 | 5.22 | 40.3 | 0.64 |
| B, obs, slow 2 | 3 | 6.23 | 0.53 | 5.84 | 6.84 | 39.5 | 0.15 |
| C, fric, slow 1 | 3 | 6.53 | 0.31 | 6.17 | 6.73 | 40.2 | 0.50 |
| C, fric, slow 2 | 3 | 6.24 | 1.55 | 5.02 | 7.99 | 40.3 | 0.53 |

Each P1 run re-detects the crack and re-plans the trace, so the camera spread includes the plan. For comparison,
2026-11-18's single runs (its README): `tr18_fric` 1.50, `tr18_ff0b` 4.35, `tr18_obs` 7.19 mm median, where the
run-to-run difference was traced to the plan's plane fit. Whether that explains today's 6.2 mm with C1 has **not**
been checked (not verified).

## Per run

### Placement check

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | `tr20_000_p1_fric_s2_check` | P1 | fric | 2 | completed | 31.9 | 5.5 / 13.6 / 24.5 / 13.5 | 1.36 / 11.11 / 10.26 / 2.5 | 23 -> 31 | 22.0 (accepted) |  |

### Reference runs (C1 on P1, slow 2)

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | `tr20_001_p1_fric_s2_ref` | P1 | fric | 2 | completed | 30.1 | 5.3 / 12.0 / 24.4 / 16.4 | 1.32 / 11.12 / 10.25 / 2.51 | 25 -> 32 | 19.2 (accepted) |  |
| 17 | `tr20_017_p1_fric_s2_ref` | P1 | fric | 2 | completed | 27.7 | 7.5 / 12.6 / 24.2 / 15.3 | 1.55 / 11.18 / 10.24 / 2.59 | 28 -> 36 | 24.1 (accepted) |  |
| 33 | `tr20_033_p1_fric_s2_ref` | P1 | fric | 2 | completed | 29.7 | 7.2 / 12.8 / 24.0 / 14.4 | 1.55 / 11.1 / 10.4 / 2.6 | 36 -> 42 | 25.0 (accepted) |  |
| 49 | `tr20_049_p1_fric_s2_ref` | P1 | fric | 2 | completed | 30.8 | 6.8 / 12.3 / 24.0 / 14.4 | 1.51 / 11.15 / 10.39 / 2.51 | 38 -> 43 | 23.6 (accepted) |  |
| 65 | `tr20_065_p1_fric_s2_ref` | P1 | fric | 2 | completed | 26.7 | 6.7 / 12.6 / 24.6 / 13.4 | 1.51 / 11.15 / 10.44 / 2.55 | 37 -> 43 | 20.7 (accepted) |  |
| 81 | `tr20_081_p1_fric_s2_ref` | P1 | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
| 86 | `tr20_086_p1_fric_s2_ref` | P1 | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |

### Block A: repeatability

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 2 | `tr20_002_p3_fric_s2` | P3 | fric | 2 | completed | 14.6 | 7.1 / 11.8 / 24.5 / 15.9 | 1.54 / 10.8 / 10.3 / 2.5 | 26 -> 31 |  |  |
| 3 | `tr20_003_p2_fric_s2` | P2 | fric | 2 | completed | 16.0 | 7.1 / 11.3 / 24.5 / 16.3 | 1.54 / 10.74 / 10.26 / 2.49 | 26 -> 31 |  | 1 enable-read retry (recovered) |
| 4 | `tr20_004_p2_fric_s2` | P2 | fric | 2 | completed | 15.1 | 7.1 / 11.4 / 24.5 / 15.4 | 1.52 / 10.76 / 10.25 / 2.49 | 27 -> 32 |  | 1 enable-read retry (recovered) |
| 5 | `tr20_005_p3_fric_s2` | P3 | fric | 2 | completed | 14.8 | 7.2 / 10.9 / 24.6 / 15.6 | 1.52 / 10.66 / 10.25 / 2.49 | 27 -> 31 |  |  |
| 6 | `tr20_006_p2_fric_s2` | P2 | fric | 2 | completed | 17.4 | 7.3 / 10.9 / 24.5 / 15.5 | 1.55 / 10.71 / 10.29 / 2.5 | 27 -> 33 |  | 1 enable-read retry (recovered) |
| 7 | `tr20_007_p3_fric_s2` | P3 | fric | 2 | completed | 13.6 | 7.4 / 10.1 / 24.6 / 15.5 | 1.57 / 10.59 / 10.28 / 2.48 | 27 -> 32 |  |  |
| 8 | `tr20_008_p3_fric_s2` | P3 | fric | 2 | completed | 14.7 | 7.4 / 9.9 / 24.5 / 15.5 | 1.54 / 10.62 / 10.29 / 2.49 | 28 -> 32 |  |  |
| 9 | `tr20_009_p2_fric_s2` | P2 | fric | 2 | completed | 15.9 | 7.2 / 10.9 / 24.6 / 15.4 | 1.54 / 10.67 / 10.26 / 2.49 | 28 -> 33 |  |  |
| 10 | `tr20_010_p3_fric_s2` | P3 | fric | 2 | completed | 14.4 | 6.8 / 10.9 / 24.6 / 15.4 | 1.51 / 10.73 / 10.25 / 2.48 | 28 -> 33 |  | 1 enable-read retry (recovered) |
| 11 | `tr20_011_p2_fric_s2` | P2 | fric | 2 | completed | 17.0 | 7.1 / 10.5 / 24.6 / 15.3 | 1.52 / 10.66 / 10.22 / 2.5 | 28 -> 33 |  | 1 enable-read retry (recovered) |
| 12 | `tr20_012_p1_fric_s2` | P1 | fric | 2 | completed | 31.1 | 6.8 / 12.7 / 24.4 / 15.4 | 1.48 / 11.17 / 10.26 / 2.59 | 28 -> 36 | 26.0 (accepted) |  |
| 13 | `tr20_013_p3_fric_s2` | P3 | fric | 2 | completed | 16.8 | 7.1 / 9.4 / 24.5 / 14.9 | 1.55 / 10.41 / 10.36 / 2.49 | 29 -> 34 |  |  |
| 14 | `tr20_014_p1_fric_s2` | P1 | fric | 2 | completed | 30.1 | 5.8 / 11.3 / 23.9 / 15.4 | 1.4 / 11.03 / 10.21 / 2.6 | 27 -> 35 | 18.3 (accepted) | 1 enable-read retry (recovered) |
| 15 | `tr20_015_p1_fric_s2` | P1 | fric | 2 | completed | 28.6 | 4.6 / 10.1 / 23.7 / 15.0 | 1.26 / 6.61 / 10.35 / 2.59 | 28 -> 35 | 30.0 (refused) | trace refused: check > 30 s (arm went home) |
| 16 | `tr20_016_p3_fric_s2` | P3 | fric | 2 | completed | 15.1 | 7.6 / 10.4 / 24.3 / 15.0 | 1.55 / 10.56 / 10.35 / 2.49 | 28 -> 33 |  |  |
| 18 | `tr20_018_p3_fric_s2` | P3 | fric | 2 | completed | 15.6 | 8.2 / 10.1 / 24.3 / 14.9 | 1.62 / 10.4 / 10.33 / 2.49 | 29 -> 33 |  |  |
| 19 | `tr20_019_p2_fric_s2` | P2 | fric | 2 | completed | 15.5 | 7.4 / 9.9 / 24.6 / 15.2 | 1.55 / 10.58 / 10.26 / 2.49 | 29 -> 34 |  | 1 enable-read retry (recovered) |
| 20 | `tr20_020_p2_fric_s2` | P2 | fric | 2 | completed | 15.9 | 7.5 / 9.5 / 24.4 / 15.1 | 1.58 / 10.56 / 10.22 / 2.5 | 29 -> 34 |  |  |
| 21 | `tr20_021_p1_fric_s2` | P1 | fric | 2 | completed | 28.6 | 7.3 / 12.9 / 23.9 / 15.2 | 1.54 / 11.08 / 10.22 / 2.6 | 28 -> 36 | 22.5 (accepted) |  |
| 22 | `tr20_022_p1_fric_s2` | P1 | fric | 2 | completed | 33.7 | 6.6 / 11.3 / 24.2 / 14.9 | 1.48 / 11.04 / 10.4 / 2.59 | 31 -> 38 | 27.3 (accepted) |  |
| 23 | `tr20_023_p2_fric_s2` | P2 | fric | 2 | completed | 14.4 | 7.1 / 9.4 / 24.4 / 14.9 | 1.54 / 10.56 / 10.36 / 2.48 | 33 -> 37 |  |  |
| 24 | `tr20_024_p2_fric_s2` | P2 | fric | 2 | completed | 18.5 | 7.0 / 10.6 / 24.6 / 14.5 | 1.51 / 10.5 / 10.26 / 2.5 | 34 -> 37 |  |  |
| 25 | `tr20_025_p1_fric_s2` | P1 | fric | 2 | completed | 32.6 | 7.3 / 13.2 / 24.3 / 14.5 | 1.55 / 11.06 / 10.28 / 2.61 | 34 -> 39 | 24.6 (accepted) | 2 enable-read retry (recovered) |
| 26 | `tr20_026_p2_fric_s2` | P2 | fric | 2 | completed | 17.8 | 7.0 / 9.2 / 24.6 / 13.9 | 1.51 / 10.47 / 10.39 / 2.49 | 34 -> 38 |  |  |
| 27 | `tr20_027_p1_fric_s2` | P1 | fric | 2 | completed | 27.3 | 6.9 / 12.1 / 24.3 / 14.1 | 1.5 / 11.08 / 10.28 / 2.59 | 34 -> 40 | 25.0 (accepted) |  |
| 28 | `tr20_028_p1_fric_s2` | P1 | fric | 2 | completed | 30.1 | 6.1 / 11.5 / 24.0 / 14.3 | 1.44 / 10.93 / 10.39 / 2.59 | 35 -> 41 | 18.8 (accepted) | 1 enable-read retry (recovered) |
| 29 | `tr20_029_p3_fric_s2` | P3 | fric | 2 | completed | 14.9 | 7.4 / 9.4 / 24.4 / 14.1 | 1.54 / 10.52 / 10.37 / 2.5 | 36 -> 39 |  |  |
| 30 | `tr20_030_p1_fric_s2` | P1 | fric | 2 | completed | 30.2 | 6.1 / 12.4 / 24.3 / 14.8 | 1.46 / 11.02 / 10.24 / 2.61 | 35 -> 41 | 24.8 (accepted) |  |
| 31 | `tr20_031_p3_fric_s2` | P3 | fric | 2 | completed | 15.1 | 8.1 / 9.4 / 24.6 / 13.8 | 1.63 / 10.35 / 10.4 / 2.5 | 36 -> 39 |  |  |
| 32 | `tr20_032_p1_fric_s2` | P1 | fric | 2 | completed | 29.9 | 7.2 / 13.0 / 23.8 / 14.6 | 1.57 / 11.21 / 10.25 / 2.6 | 36 -> 42 | 24.0 (accepted) |  |

### Block B: other feed-forward laws

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 34 | `tr20_034_p2_obs_s2` | P2 | obs | 2 | completed | 15.8 | 7.4 / 12.7 / 21.2 / 13.9 | 1.58 / 10.37 / 10.4 / 2.47 | 33 -> 38 |  |  |
| 35 | `tr20_035_p1_obs_s2` | P1 | obs | 2 | completed | 27.7 | 9.2 / 12.1 / 21.2 / 15.3 | 1.46 / 10.89 / 10.41 / 2.54 | 35 -> 42 | 27.8 (accepted) |  |
| 36 | `tr20_036_p1_ff0_s2` | P1 | ff0 | 2 | completed | 26.6 | 9.6 / 25.7 / 25.0 / 16.0 | 1.46 / 10.35 / 10.54 / 2.5 | 36 -> 41 | 15.0 (accepted) |  |
| 37 | `tr20_037_p1_ff0_s2` | P1 | ff0 | 2 | completed | 29.0 | 11.1 / 27.0 / 25.0 / 16.8 | 1.57 / 10.43 / 10.63 / 2.48 | 37 -> 41 | 16.5 (accepted) | lag j1 11.1 mrad above 2026-11-18's largest 10.7 (below the 50.0 stop line) |
| 38 | `tr20_038_p2_obs_s2` | P2 | obs | 2 | completed | 14.6 | 7.5 / 12.9 / 21.9 / 11.8 | 1.52 / 10.36 / 10.44 / 2.42 | 35 -> 39 |  |  |
| 39 | `tr20_039_p3_obs_s2` | P3 | obs | 2 | completed | 13.3 | 8.5 / 15.3 / 21.2 / 14.9 | 1.48 / 10.24 / 10.4 / 2.46 | 36 -> 39 |  |  |
| 40 | `tr20_040_p2_ff0_s2` | P2 | ff0 | 2 | completed | 16.0 | 9.9 / 25.3 / 25.0 / 16.1 | 1.55 / 10.14 / 10.29 / 2.44 | 36 -> 39 |  |  |
| 41 | `tr20_041_p1_obs_s2` | P1 | obs | 2 | completed | 29.8 | 9.2 / 11.1 / 22.0 / 14.1 | 1.52 / 10.92 / 10.4 / 2.45 | 36 -> 42 | 28.7 (accepted) |  |
| 42 | `tr20_042_p3_obs_s2` | P3 | obs | 2 | completed | 13.2 | 8.7 / 14.9 / 21.2 / 15.3 | 1.55 / 10.43 / 10.35 / 2.44 | 37 -> 40 |  |  |
| 43 | `tr20_043_p2_obs_s2` | P2 | obs | 2 | completed | 13.6 | 7.4 / 12.8 / 21.2 / 14.9 | 1.54 / 10.35 / 10.33 / 2.45 | 36 -> 40 |  |  |
| 44 | `tr20_044_p3_obs_s2` | P3 | obs | 2 | completed | 18.8 | 7.6 / 12.4 / 21.2 / 14.9 | 1.55 / 10.28 / 10.35 / 2.46 | 37 -> 40 |  |  |
| 45 | `tr20_045_p3_ff0_s2` | P3 | ff0 | 2 | completed | 15.2 | 9.6 / 26.5 / 25.0 / 16.4 | 1.52 / 10.18 / 10.33 / 2.43 | 37 -> 40 |  |  |
| 46 | `tr20_046_p1_ff0_s2` | P1 | ff0 | 2 | completed | 35.0 | 8.1 / 23.9 / 25.0 / 15.5 | 1.42 / 9.85 / 10.24 / 2.52 | 37 -> 41 | 13.5 (accepted) |  |
| 47 | `tr20_047_p3_ff0_s2` | P3 | ff0 | 2 | completed | 13.5 | 9.9 / 26.6 / 25.0 / 16.4 | 1.54 / 10.2 / 10.37 / 2.45 | 38 -> 41 |  |  |
| 48 | `tr20_048_p1_obs_s2` | P1 | obs | 2 | completed | 28.7 | 9.5 / 11.2 / 22.4 / 14.1 | 1.61 / 11.04 / 10.46 / 2.54 | 37 -> 43 | 28.5 (accepted) |  |
| 50 | `tr20_050_p2_ff0_s2` | P2 | ff0 | 2 | completed | 15.1 | 9.9 / 25.3 / 25.0 / 15.9 | 1.51 / 10.18 / 10.47 / 2.47 | 38 -> 41 |  | 1 enable-read retry (recovered) |
| 51 | `tr20_051_p2_ff0_s2` | P2 | ff0 | 2 | completed | 15.0 | 9.6 / 24.9 / 25.0 / 16.3 | 1.51 / 10.1 / 10.43 / 2.45 | 38 -> 41 |  |  |
| 52 | `tr20_052_p3_ff0_s2` | P3 | ff0 | 2 | completed | 14.4 | 9.1 / 25.6 / 25.0 / 16.0 | 1.5 / 10.13 / 10.51 / 2.44 | 38 -> 41 |  |  |

### Block C: speed

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 53 | `tr20_053_p1_fric_s3` | P1 | fric | 3 | completed | 31.1 | 6.3 / 10.2 / 24.2 / 11.8 | 1.47 / 6.63 / 10.58 / 2.5 | 37 -> 44 | 30.0 (refused) | trace refused: check > 30 s (arm went home) |
| 54 | `tr20_054_p2_fric_s2` | P2 | fric | 2 | completed | 14.7 | 7.7 / 9.5 / 24.6 / 12.6 | 1.58 / 10.36 / 10.37 / 2.56 | 37 -> 41 |  |  |
| 55 | `tr20_055_p2_fric_s1` | P2 | fric | 1 | completed | 16.6 | 5.5 / 9.4 / 24.3 / 13.6 | 1.36 / 10.46 / 10.28 / 2.6 | 33 -> 37 |  |  |
| 56 | `tr20_056_p2_fric_s3` | P2 | fric | 3 | completed | 16.7 | 6.9 / 9.3 / 24.6 / 12.3 | 1.48 / 10.47 / 10.54 / 2.49 | 34 -> 40 |  | 1 enable-read retry (recovered) |
| 57 | `tr20_057_p2_fric_s3` | P2 | fric | 3 | completed | 17.4 | 7.4 / 9.4 / 24.6 / 16.6 | 1.54 / 10.48 / 10.59 / 2.55 | 36 -> 40 |  |  |
| 58 | `tr20_058_p1_fric_s2` | P1 | fric | 2 | completed | 29.2 | 5.6 / 11.3 / 24.6 / 15.9 | 1.48 / 11.03 / 11.11 / 2.56 | 36 -> 42 | 17.7 (accepted) | 1 enable-read retry (recovered) |
| 59 | `tr20_059_p2_fric_s2` | P2 | fric | 2 | completed | 15.8 | 7.1 / 9.4 / 24.6 / 13.1 | 1.51 / 10.35 / 10.92 / 2.57 | 36 -> 40 |  |  |
| 60 | `tr20_060_p2_fric_s3` | P2 | fric | 3 | completed | 17.8 | 7.0 / 9.3 / 24.6 / 12.8 | 1.5 / 10.33 / 10.65 / 2.49 | 36 -> 41 |  | 1 enable-read retry (recovered) |
| 61 | `tr20_061_p1_fric_s2` | P1 | fric | 2 | completed | 27.8 | 7.1 / 12.0 / 24.6 / 13.0 | 1.54 / 11.08 / 10.48 / 2.48 | 37 -> 42 | 29.9 (accepted) |  |
| 62 | `tr20_062_p1_fric_s1` | P1 | fric | 1 | completed | 24.4 | 4.6 / 10.6 / 24.3 / 14.1 | 1.35 / 10.67 / 10.37 / 2.62 | 38 -> 42 | 12.4 (accepted) |  |
| 63 | `tr20_063_p2_fric_s1` | P2 | fric | 1 | completed | 15.4 | 5.5 / 9.5 / 24.6 / 13.3 | 1.36 / 10.29 / 10.29 / 2.59 | 38 -> 40 |  |  |
| 64 | `tr20_064_p1_fric_s2` | P1 | fric | 2 | completed | 26.1 | 6.8 / 11.8 / 24.6 / 12.6 | 1.51 / 10.84 / 10.5 / 2.52 | 37 -> 42 | 23.2 (accepted) |  |
| 66 | `tr20_066_p2_fric_s1` | P2 | fric | 1 | completed | 17.5 | 4.6 / 9.5 / 24.6 / 13.4 | 1.29 / 10.33 / 10.29 / 2.59 | 39 -> 40 |  |  |
| 67 | `tr20_067_p1_fric_s3` | P1 | fric | 3 | **skipped** | | | | | | P1 at slow 3: the runner's 30 s segment check cannot finish a slow-3 trace (run 53 tr20_053_p1_fric_s3 refused, 'the check did not finish within 30 s'); the operator's rule for refusals: log it, skip it. Decided 2026-11- |
| 68 | `tr20_068_p1_fric_s1` | P1 | fric | 1 | completed | 29.3 | 5.2 / 13.5 / 24.2 / 14.5 | 1.35 / 11.0 / 10.32 / 2.62 | 38 -> 41 | 12.0 (accepted) |  |
| 69 | `tr20_069_p2_fric_s2` | P2 | fric | 2 | completed | 16.1 | 7.2 / 9.9 / 24.6 / 12.7 | 1.51 / 10.33 / 10.61 / 2.56 | 37 -> 41 |  |  |
| 70 | `tr20_070_p1_fric_s3` | P1 | fric | 3 | **skipped** | | | | | | P1 at slow 3: the runner's 30 s segment check cannot finish a slow-3 trace (run 53 tr20_053_p1_fric_s3 refused, 'the check did not finish within 30 s'); the operator's rule for refusals: log it, skip it. Decided 2026-11- |
| 71 | `tr20_071_p1_fric_s1` | P1 | fric | 1 | completed | 27.0 | 5.0 / 12.9 / 24.0 / 14.2 | 1.37 / 10.89 / 10.39 / 2.62 | 38 -> 41 | 15.6 (accepted) | 1 enable-read retry (recovered) |

### Block D: identification

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 72 | `tr20_072_d_sweep_M_j123_fric_s2` | D_SWEEP_M_J123 | fric | 2 | completed | 20.0 | 7.1 / 21.1 / 24.6 / 13.6 | 1.51 / 7.73 / 10.85 / 2.47 | 34 -> 46 |  |  |
| 73 | `tr20_073_d_sweep_L_j456_fric_s2` | D_SWEEP_L_J456 | fric | 2 | completed | 17.1 | 5.5 / 7.0 / 24.1 / 13.9 | 1.37 / 2.47 / 10.4 / 2.57 | 35 -> 51 |  | 1 enable-read retry (recovered) |
| 74 | `tr20_074_d_sweep_H_j456_fric_s2` | D_SWEEP_H_J456 | fric | 2 | **skipped** | | | | | | Block D v2 (inside the 2026-11-18 reach) has no separate high-load pose: its H files are point for point the M files (d_sweep_M_j456 runs as 82); skipped as a duplicate, decided 2026-11-20 |
| 75 | `tr20_075_d_excite_fric_s2` | D_EXCITE | fric | 2 | completed | 17.2 | 5.8 / 15.3 / 24.1 / 14.0 | 1.44 / 6.87 / 10.47 / 2.46 | 35 -> 43 |  |  |
| 76 | `tr20_076_d_survey_fric_s2` | D_SURVEY | fric | 2 | aborted_parked | 16.7 | 5.2 / 26.0 / 78.4 / 100.5 | 1.32 / 4.44 / 14.8 / 5.97 | 35 -> 45 |  | abort: j4 |ref-pos| 0.100 > 0.1; lag j6 26.1 mrad above 2026-11-18's largest 15.1 (below the 50.0 stop line) |
| 77 | `tr20_077_d_sweep_H_j123_fric_s2` | D_SWEEP_H_J123 | fric | 2 | **skipped** | | | | | | Block D v2 has no separate high-load pose: its H files are point for point the M files (d_sweep_M_j123 runs as 72 and 78); skipped as a duplicate, decided 2026-11-20 |
| 78 | `tr20_078_d_sweep_M_j123_fric_s2` | D_SWEEP_M_J123 | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
| 79 | `tr20_079_d_sweep_L_j123_fric_s2` | D_SWEEP_L_J123 | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
| 80 | `tr20_080_d_excite_fric_s2` | D_EXCITE | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
| 82 | `tr20_082_d_sweep_M_j456_fric_s2` | D_SWEEP_M_J456 | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |

### Block E: holds

| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 83 | `tr20_083_pe_fric_s2` | PE | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
| 84 | `tr20_084_pe_fric_s2` | PE | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |
| 85 | `tr20_085_pe_fric_s2` | PE | fric | 2 | **not run** | | | | | | session paused after run 76 (the gravity survey's abort) |

## To resume (9 runs left)

`tools/lab_session_2026_11_20/session_loop.sh 78 86` (tmux session `lab20`, operator at the arm), after: the camera
cable re-routed with slack at the elbow, a fresh `drive.sh temps`, the runner / config hashes checked against
`runner_snapshot/SHA256SUMS`, and the rehearsals re-run if anything changed. Run 76 (the survey) is not repeated; a
new survey needs its own design and rehearsal. The trajectories, case copies, schedule and rehearsal verdicts are in
`session/` (a copy of the git-ignored `data/lab20/`: copy it back there to resume on a fresh clone).

## Files

- `runner_logs/`: per run the runner's 200 Hz log (`.csv`), aux log (`.aux.csv`: temperatures, friction state,
  observer state) and summary (`.json`); per P1 run the chain directory (segments + verdicts) and the state file.
  `FILE_TIMES.tsv`: every file's modification time and size on the day (the segment check times come from them).
- `crack_trace/`: per P1 case the first segment, the smooth-run log and record, sweep and scan frames, the trace
  frames and the tracker's shadow log `trace_tracker_live.jsonl`.
- `session/` (= `data/lab20/`): `trajectories/` (P2, P3, PE, Block D v2), `trajectories_blockD_v1/` (the first Block D
  build, outside the reach, never run), `trajectories_v0/` (P2/P3/PE at x0 0.272, over the J2 bound, never run),
  `cases/` (the per-run copies), `schedule.json` + `schedule_d_files.json` + `skipped_runs.json`, `limits_11_18.json`,
  `rehearsals/` (every rehearsal's output + `verdicts*.tsv`), `driver_logs/` (per run the terminal log, the runner's
  live log, the tmux pane, `after_run`'s verdict files incl. the first verdict where a rule changed afterwards, the
  read-only temperature reads, the loop logs, `ot_values_*.json`), `placement/`, `analysis/` (as `analysis/` here, plus the links to the frames),
  the Block D build reports.
- `analysis/`: `session_runs.md/json` (the per-run table above), `block_tables.md/json` (gripper error per run and
  per group), `cross_track.md/json` + `acc_<case>/` (camera trace accuracy per P1 run), `trace_accuracy_all.txt`.
- `rehearsal_sim_logs_2026-11-20.tar.gz`: the simulated runner's logs of the rehearsals (`~/rebot_setup/runs_sim`).
- `guard_events_2026-11-21.jsonl`: the guard's event log for the day. `runner_snapshot/`: the runner as run.
