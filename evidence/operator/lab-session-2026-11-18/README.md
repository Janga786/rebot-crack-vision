# Lab session 2026-11-18: feed-forward A/B on the arm, tilted trace, live tracker in shadow mode

> **Public copy.** This folder holds the session record, the per-run summaries and the offline analysis with its scripts and figures. The raw 200 Hz runner logs (`runner_logs/*.csv`) and the camera frames under `crack_trace/` (about 210 MB) are kept in the private working repository and are available on request.

All jobs of `docs/LAB_SESSION_2026-11-18.md` on the real arm and D405, runner `demo_move.py` 2026-11-18.3
(snapshot: `evidence/operator/rebot_setup_runner_2026-11-18/`), plate `specimens/crack_01`. Every arm run went through
`~/rebot_setup/run-trajectory.sh` (guard pre-flight, hold at the fold). The operator was at the arm with the stop and
the 24 V switch; the runs were started in a tmux session and the Enter at the fold was sent after the startup lines
(files, sha256, pre-checks, guard pre-flight) had been checked. 9 arm runs, all `outcome: completed`, all motors
confirmed disabled, no guard fault, no abort, no warning. Largest loop gap 32.4 ms (abort 50), motors at most 36 C.

Words: **gripper error** = distance between where the gripper was (forward kinematics of the measured joints) and
where it was told to be; joint tracking only, not calibration. **Trace window** = the part of the trace segment on the
crack. **Cross-track** = sideways distance of the fingertip from the crack, seen by the camera against the registered
plate; + = fingertip left of the crack looking along the travel.

## 1. `box.json` A/B (3 runs, slow 2)

| Run | Feed-forward | Gripper error on the path, rms / max |
|---|---|---|
| `traj_box_20261118T213054Z` | as before (gravity model + flat friction) | 4.4 / 12.8 mm |
| `traj_box_20261118T213405Z` | + friction model | 3.6 / 13.1 mm |
| `traj_box_20261118T213737Z` | + friction model + observer | 3.3 / 15.8 mm |

- The maximum in all three is mostly J3 resting 21-23 mrad short of zero at the fold (it does so in every run of the
  session), not tracking along the path.
- Friction model: lower error in nearly every 3 s window of the path, no added fast error (1 s detrended rms J2 1.30
  -> 1.25, J3 2.61 -> 2.54 mrad), no drift in the holds.
- Observer: best average, two start-up transients the others do not have. Leaving the fold J3 starts late (24 mrad lag
  for about 1 s). When J1 moves again after a 2 s pause it leads its reference by 9.8 mrad for about 1 s: during the
  pause the observer had settled at -1.3 to -1.4 Nm against the latched friction term (+0.94 Nm), and at the
  reversal both push the same way until the observer unwinds (-1.29 -> -0.11 Nm in 2 s). Bounded (observer clamp
  2 Nm), no creep in the holds.

## 2. Crack traces (5 runs, slow 2, hover 4.5 cm, all with `--trace-tracker shadow`)

A first attempt (`tr18_ff0`) was refused before the trace was sent, as designed: the plate lay too far out (crack
centre x 0.328 m, reaching 0.343 m from the J1 axis; J2 would need 10.06 Nm against its 10 Nm cap). The arm went home.
The plate was moved about 4 cm closer (crack centre x 0.281 m) and stayed there for the five runs below.

| Case | Feed-forward | Tilt | Gripper error on the crack, rms / max | Predicted | J2 rms | Trace segment played / checked (limit 30 s) |
|---|---|---|---|---|---|---|
| `tr18_ff0b` | as before | 0 | 5.66 / 9.49 mm | 5.5 / 9.4 | 22.1 mrad | 35.6 / 18.3 s |
| `tr18_fric` | + friction model | 0 | **1.67 / 4.12 mm** | 1.8 / 3.4 | 5.1 mrad | 32.5 / 15.2 s |
| `tr18_obs` | + friction model + observer | 0 | 1.95 / 5.16 mm | 1.15 / 2.7 | 5.2 mrad | 39.8 / 28.2 s |
| `tr18_tilt30` | as before | 30 | 3.71 / 6.22 mm | 2.8 / 6.8 | 8.2 mrad | 25.2 / 12.8 s |
| `tr18_tilt30_laws` | + friction model + observer | 30 | 1.92 / 4.44 mm | 0.8 / 2.9 | 3.4 mrad | 25.3 / 12.8 s |

(`tools/control_research/ab_compare.py --trace`; spec07 of 2026-11-15, as before: 6.17 / 11.41 mm.)

- **The friction model is the gain**: 3.4 times less tracking error on the crack, and the prediction was right.
- **The observer did not improve the trace window** (1.95 against 1.67 mm at tilt 0; the prediction was 1.15). It
  does tighten the offsets in the capture holds (J3 8.3 -> 5.2, J4 5.0 -> 0.7 mrad). Its trace check took 28.2 s of
  the 30 s allowed (its planned segment was the longest, 39.8 s).
- **Tilt 30 alone** helps (5.66 -> 3.71 mm), less than predicted. Tilt 30 with both laws is no better than the
  friction model alone at tilt 0. Tilt 30 with the friction model alone was not run.
- The predictor is good for the friction model and too optimistic for the observer and for the tilt.
- **One unexplained event**: in `tr18_fric`, on the first move from the fold to the first search stop, J3 lagged 46
  mrad and J4 33 mrad (as before: 16 and 21; abort 100). J3 gave 1.5-2 Nm more torque than in `tr18_ff0b` at the same
  reference while moving slower, J2 was unaffected, and both joints released together 1 s into the hold. That pattern
  fits a force between forearm and upper arm; the camera cable was then given slack and the lag did not come back in
  the three later runs (two with the friction model + observer). Not proven: the friction-model-only run was not
  repeated.

## 3. Camera side (offline, `analysis/`)

Camera against the registered plate, frames on the trace:

| | ff0b | fric | obs | tilt30 | tilt30_laws | spec07 (11-15) |
|---|---|---|---|---|---|---|
| Cross-track, unsigned median / p95 (mm) | 4.35 / 8.40 | 1.50 / 3.93 | 7.19 / 9.40 | 4.37 / 5.45 | 0.98 / 2.75 | 3.7 median |
| Height against the plan, mean / sd (mm) | -6.15 / 3.83 | -5.06 / 2.56 | -6.92 / 1.91 | +1.48 / 1.22 | +0.29 / 1.26 | -4.76 / 4.41 |
| Measurement error cross-track, rms (mm) | 0.64 | 0.56 | 0.62 | 0.92 | 0.92 | 0.60 |
| Signed cross-track: mean / joint part / rest (mm) | 5.00 / 0.83 / 4.17 | 1.64 / -0.05 / 1.69 | 7.38 / -0.32 / 7.70 | 3.98 / 2.47 / 1.51 | -0.35 / -0.12 / -0.23 | 4.07 / 1.65 / 2.42 |
| Cross-track with a camera correction one frame late (replay), median / p95 | 1.35 / 6.25 | 1.70 / 3.80 | 1.52 / 6.79 | 1.08 / 3.94 | 1.49 / 7.49 | |
| Live tracker: measured / on trace / skipped | 40 / 26 / 2 | 37 / 23 / 1 | 46 / 28 / 1 | 25 / 18 / 2 | 28 / 18 / 1 | |
| Frame lag (camera stamp to host arrival), median ms | 16.6 | 16.5 | 15.9 | 18.1 | 17.3 | |

- **The live tracker matches its offline re-run** in all five runs: measurement differences 0.000 mm on the trace at
  tilt 0 (at most 0.054 mm at tilt 30), bias differences at most 0.2 mm, the skipped frames were transit frames before
  the trace. Latency median 398-441 ms. It never wrote to the runner (shadow).
- **Frame lag** (first measurement): 13-24 ms from the camera's `global_time` stamp to arrival on the host. Where
  that stamp sits within the exposure is not verified.
- **Why the cross-track offset differs from run to run (0.7 to 8.3 mm at the last frame):** not the crack line (the
  five planned crack lines agree within 1 mm in the base frame and lie on the true crack within 0.2 mm mean), and not
  joint tracking. It is the plate plane the planner fits through the crack's own points: against the registered plate
  it tilted +0.20, -2.33, +4.14, +2.56, -0.19 degrees about the crack axis in the five runs, which moves the planned
  fingertip +0.16, -1.83, +3.25, +2.01, -0.15 mm sideways at 45 mm hover. With that removed, the three tilt-0 runs
  agree within 0.9 mm (4.01, 3.52, 4.45 mm). The planner's fallback for near-straight cracks did not apply (ratio
  0.092-0.094, gate 0.075).
- **A fixed offset remains at tilt 0 only**: about 4 mm left and 4.5-5 mm low, as on spec06 / spec07; at tilt 30 it
  is -0.5 mm and +0.3 mm. Inferred, not verified: a kinematic or hand-eye error that depends on the pose.
- At tilt 30 the camera measures worse (0.92 against 0.6 mm rms, its claimed sigma about 1.5 times too small) and
  scores fewer frames (the plate outline leaves the image), as expected.
- On `tr18_tilt30_laws`, where the offset is already near zero, the one-frame-late correction would have made the p95
  worse (7.5 against 2.9 mm): a correction must not be applied when the measured offset is within its own noise.

## 4. What follows from the session

1. Use the friction model for traces; leave the observer off until its start-up transient after a hold is dealt with.
2. Take the plate normal for the trace plan from the depth surface or the registered plate, not from the crack's own
   points: that alone removes up to 3 mm of sideways error per run.
3. Speed up the runner's segment check (`~/rebot_setup/gravity.py hold_torques`): 28.2 s of 30 s on `tr18_obs`.
4. The remaining 4 mm / 5 mm offset at tilt 0 is calibration; the tracker in `apply` mode (or a tilted trace) is what
   addresses it. `apply` still needs its own rehearsal and a gate for small offsets (see `tr18_tilt30_laws` above).

## Files

- `crack_trace/`: per case the first segment, the smooth-run log and record, sweep and scan frames, the trace frames
  and the shadow log `trace_tracker_live.jsonl`. `tr18_ff0_*` is the refused first attempt.
- `runner_logs/`: the runner's 200 Hz logs (`.csv`), summaries (`.json`), motor temperatures / observer / friction
  state (`.aux.csv`), the chain directories (segments and verdicts) and the state files. The segment check times above
  are the file times of `seg_004.json` and `seg_004.accepted.json` on the day (git does not keep them).
- `analysis/`: `after_all.txt` and `arm_run_summary_*.json` / `acc_*` (runner summary and camera-only trace accuracy
  per case), `eval_all/` (`tools/trace_tracker_eval.py`), `replay_*` (`tools/trace_tracker_replay.py`, live log
  against the offline re-run), `plate_in_base.*` and `scripts/` (the plane and offset decomposition),
  `session_scripts/` (the checks run between jobs: per-phase maxima, fast error, the J1 and J3 events).
