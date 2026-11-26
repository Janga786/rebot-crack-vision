# Runner snapshot, 2026-11-18

`~/rebot_setup` is not under git; this is the runner at **demo_move.py 2026-11-18.3** (audit fixes, below) with the
opt-in bounded trace correction (`trace_correction.py`, 2026-11-18.1/.2) and the 2026-11-17 feed-forward laws
(`ff_laws.py`). **Nothing here has run on the arm.** Since 2026-11-18.3 the snapshot is complete: with `gravity.py`,
`fakebus.py`, `first_move_j1.py`, `model/` (the URDF `gravity.py` reads) and all six test files it runs on its own.
Pre-change copies in `~/rebot_setup/`: `backup_pre_audit_fixes_2026-11-18/` (= 2026-11-18.2),
`backup_pre_tc_corners_2026-11-18/` (18.1), `backup_pre_trace_correction_2026-11-18/` (= the 2026-11-17 snapshot next to
this folder).

## Audit fixes: 2026-11-18.3

Fixes for the audit of 2026-11-18.2 (laws on only). **Without `--friction-model`, `--observer` and
`--trace-correction` the MIT command stream, the run CSV and the aux CSV are byte-identical to before** (the
DefaultUnchanged tests against the 2026-11-17 and pre-trace-correction runners, and the auditor's `r6`: choreography,
`--ff-bias` + `--friction`, J1 offset, tracking abort: all identical). Pre-fix copy:
`~/rebot_setup/backup_pre_audit_fixes_2026-11-18/`. Nothing here has run on the arm; everything below is fakebus +
the real guard config (`--simulate --guard-sim`) or the repo's twin.

### F1: the friction term no longer flips at stops, aborts and guard faults

`ff_laws.DahlFriction.reanchor(q)` (the next update counts travel from q, the friction side u is kept) and
`DahlFriction.fade(dt, tau)` (u fades to 0). `demo_move.LoopLaws` re-anchors the friction model at **every change of
control mode** (settle, to_zero, wait_go, path, chain_hold, final_hold, park, guard_hold: this covers park and guard
hold starting at the measured pose, a stop typed in a still hold, a guard fault inside a park, the park after a guard
reset, chain segment starts and holds, the zeroing and the wait at the fold). In a guard hold it re-anchors every
cycle and fades with the observer's `decay_s` (1.0 s in `ff_observer.yaml`; `DAHL_HOLD_DECAY_S` = 1.0 s without
`--observer`). A park continues from the value it had and follows its own travel.

| ff step at the event, Nm (j1 / j2 / j3 / j4) | without friction model | with, before | with, after |
|---|---|---|---|
| Ctrl-C at 12 s, path -> park (FIRST) | 0.000 / 0.053 / 0.177 / 0.000 | 1.074 / 0.960 / 3.150 / 0.185 | 0.000 / 0.000 / 0.000 / 0.000 |
| guard trip at 9 s, path -> guard hold | 0.000 / 1.000 / 2.001 / 0.000 | 1.074 / 0.903 / 2.362 / 0.185 | 0.000 / 0.000 / 0.001 / 0.000 |
| ... guard hold -> park (operator reset) | 0.000 / 0.000 / 0.000 / 0.000 | 0.000 / 0.872 / 2.144 / 0.029 | 0.000 / 0.000 / 0.000 / 0.000 |
| J1 stuck at 6 s, tracking abort -> park | 1.000 / 0.001 / 0.001 / 0.501 | 1.692 / 0.934 / 3.149 / 0.253 | 0.000 / 0.001 / 0.001 / 0.001 |
| spec07 chain replay, stop 6 s into seg_004 (+ observer) | - | j2 **4.508** | j2 0.011 (j1 0.001, j3 0.005, j4 0.003) |
| spec07 chain replay, guard fault 6 s into seg_004 (+ observer) | - | - | 0.000 / 0.001 / 0.000 / 0.000 |

In the spec07 replay with the guard fault the friction term and the observer then fade together (J2: -2.249 / -2.000
Nm at the fault, -0.789 / -0.736 after 1 s, -0.106 / -0.100 after 3 s); after the reset the park starts from the faded
value. With the stop, the park starts at -2.249 (J2) and turns to +2.06 over the park's first second of travel toward
the fold (real travel, the friction model is meant to follow it).

**Behaviour change with the laws on (operator):** the re-anchor at a mode change also drops the travel of the first
cycle of each new mode where the reference was continuous (rest points: µrad, ~3e-8 Nm), so a laws-on command stream is
no longer bit-identical to 2026-11-18.2 from the first mode change on (settle -> to_zero: the zeroing starts at the pose
measured before enabling, the settle holds the one measured at enable). In a guard hold the friction term now fades to 0
within a few seconds (before it stayed, wrongly flipped).

### F2: a law that raises no longer drops the arm

`control()`: any non-`Abort` exception from `LoopLaws.begin` / the feed-forward with the laws is caught once, logged
(`ERROR: --friction-model / --observer law failed ...`), the laws are dropped for the rest of the run (the feed-forward
is the runner's default: gravity model + its flat friction term, same trim at the cap; the aux columns go blank) and
the run aborts to a normal park (`trigger ff_law`; summary `law_failure`, `stats.ff_law_failure`). A failure first seen
inside a park or a guard hold only switches to the default feed-forward there. The trace-correction hook: a failure
zeroes the correction (`zero_events: ["failure"]`) and parks (`trigger trace_correction`); a failure building the
`--state-file` block is reporting only (logged once, the block is `null`).
Auditor's `r5` (DahlFriction.update raises from the 1800th call): before `aborted_park_failed`, motors disabled with
the arm raised (J2 -0.119, J3 -0.198 rad); after `aborted_parked`, `PARK complete`, last row J2 -0.008, J3 -0.022 rad.

### F3: observer anti-windup at the cap trim

`SlowObserver.update(..., no_push={joint: side})`: for a joint whose friction + observer term was trimmed at the cap
in the previous cycle (side = the sign of the trim, `demo_move.trim_side`, the same rule as `model_feed_forward`), the
observer does not move further toward that side; it may unwind. Summary: `observer.anti_windup_cycles`.
The repo's twin (`tools/control_research/runner_laws_in_twin.py` with the runner's real `ff_laws.py` and config files;
the "after" run is a scratch copy that passes `no_push` exactly as the runner does), the two real crack traces:

| | before | after |
|---|---|---|
| spec06+07 tip rms, A / D' / E' / G' (all-runs fit) | 6.05 / 2.88 / 2.50 / 1.59 mm | 6.05 / 2.88 / 2.50 / 1.59 mm (unchanged) |
| G' leave-one-out; D'+obs gravity in force | 1.59; 1.59 mm | 1.59; 1.60 mm |
| G' J2 path rms / max / hold, mrad (true friction 1.0) | 2.7 / 17.0 / 0.8 | 2.7 / 17.0 / 0.8 |
| G' J3 path rms / max / hold | 4.5 / 26.7 / 1.5 | 4.4 / 26.7 / 1.4 |
| share of trace time trimmed at the cap, G' (J2 / J3) | 44.7 / 8.0 % | 38.4 / 6.4 % |

The documented predictions (6.05 -> 2.88 -> 1.59 mm rms) do not change; the anti-windup shortens the time J2 sits at
the cap by about a seventh. Fakebus (J3 plant load +0.6 Nm past the cap): 646 cycles held back, the observer never
moves toward a trim it saw.

### F4: `validate_command` never raises

Ints too large for a float in `c_mm` / `h_mm` / a sigma, and times outside int64 ns, are refused as `bad_field`;
anything unforeseen is `internal`. `LoopCorrection._read` also catches a failing file read (`read_error`) and a failing
validation (`internal`). Auditor's `r3`: before OverflowError (-> internal abort -> park), after `(None, 'bad_field')`
for both cases; 3000 random malformed commands never raise.

### F5: with `--trace-correction` the friction model follows the uncorrected plan

The observer keeps the command actually sent. Auditor's scenario at the runner level (`LoopLaws`, real Corrector, real
`friction_model.yaml`, c = 2 +- 0.3 mm at 5 Hz on a still J3): before 23 sign flips in 9 s, -0.94 .. +0.75 Nm; after
0 flips, -1.59 Nm throughout. (The auditor's own `r4` drives `DahlFriction` directly with the corrected reference and
still shows 25 flips: that is the law itself, which the runner no longer feeds with the correction.) Fakebus chain run
with a 5 Hz jittering writer: the friction model's J3 reference = the plan in every corrected cycle, 0 flips.

### F6: pre-flight margins reported separately

`guard_preflight.gravity_margin_nm` is again the gravity-only margin (as without the laws: box.json slow 2, j2 8.718,
j3 2.018, j4 0.517 with and without the laws); with the laws `worst_case_total_margin_nm` is the margin of the
worst-case total (BASE+FR: j3 0.424; BASE+FR+OB: j3 0.05, j4 0.05: the numbers the old field showed). The refusal
uses the worst-case total exactly as before: problems and worst identical to the pre-audit runner on 60 random poses
(refused and accepted ones) and on a `--check-only` run.

### F8: strict law files

`load_friction_model` / `load_observer` refuse unknown top-level keys. Allowed: friction `schema, created_utc, producer,
runs, excluded_runs, method, fit, runner_flat_friction_nm, joints`; observer `schema, created_utc, producer,
freeze_after_s, decay_s, joints` (exactly the keys of the two real files, which load unchanged: sha256 7ac47a76... and
83aa9a8e... as quoted in the runbook).

### Not fixed (pre-existing, noted)

A `--chain` segment check that times out (30 s) keeps running in its thread beside the next motion.

### Rehearsals and replays (2026-11-18.3)

- Job 0, `run-trajectory.sh --rehearse trajectories/box.json 2`: BASE, BASE+FR, BASE+FR+OB all `outcome: completed`,
  the startup lines name the files with sha256 7ac47a76... / 83aa9a8e...
- spec07 chain replayed (`--simulate --guard-sim --chain`, slow 2, spec07 gains + gravity model + both laws, real
  seg_001..004): completed (seg_004 35.1 s accepted, 15 re-anchors); stop 6 s into the trace: `aborted_parked`;
  guard fault 6 s into the trace: hold, operator reset, `aborted_parked` (numbers in the F1 table).
- Loop cost (auditor's `r2`, box.json slow 2, fake clock, wall per cycle): median 1.49 / 1.54 / 1.55 ms (before
  1.51 / 1.53 / 1.57) for BASE / +FR / +FR+OB.

### Tests

`env -u PYTHONPATH ~/miniconda3/envs/rebot/bin/python -m unittest <file>` with 2026-11-18.3, each file on its own:
test_first_move_j1 53 OK (1 skipped, as before), test_demo_move 45 OK, test_guarded_runs 26 OK, test_chain_mode 7 OK,
test_ff_laws 56 OK (was 31: + reanchor / fade units, observer anti-windup units, strict loaders, LoopLaws units incl. the
trim rule = model_feed_forward's and the old loop winding up to its clamp, the F1 fakebus regressions per event type
(stop mid-path, tracking abort, guard fault hold, reset + park, every transition of a completed run, stop in a still
chain hold + chain segment starts / holds; with the friction model the ff step is <= the step without it + 0.05 Nm,
and the same check fails on the pre-audit runner), the guard-hold fade with the observer's decay_s, law failures
(friction model, observer, begin, at enable, first in a park, first in a guard hold), anti-windup in a run, margin
report + identical refusals), test_trace_correction 43 OK (was 38: huge ints / 3000 random malformed commands, the read
never raises, the friction model follows the plan with a jittering writer, a correction failure zeroes and parks, a
state-report failure is reporting only). Total 230, 0 failures.
`test_trace_correction.DefaultUnchanged.test_gravity_model_and_both_laws` (laws on, no `--trace-correction`) now
compares with the pre-trace-correction runner only through the settle: from the first mode change on, the laws-on
stream differs by design (F1 re-anchor, F3). The no-flag comparisons are unchanged and byte-identical. The stream
comparisons now report the first difference instead of unittest's list diff (which ran for hours on a 20000-command
mismatch).

## 2026-11-18.2: the envelope check without exact duplicates

The repo side found that with its default (cross-track only, the basis asks for `h_mm [0, 0]`) the envelope check
still evaluated 4 corners, two of them repeated, and the trace of the full simulated smooth run (slow 2) was refused on
the 30 s limit with the flag on. Only exact duplicates were removed; every check is as before:

- `Basis.corners()`: the DISTINCT corners of the effective corridor: 4 for c and h, 2 for cross-track only, none for
  `[0, 0] x [0, 0]` (the correction is then identically 0, so the command is the nominal one). (0, 0) as one end of a
  larger range stays a corner: the other scalar can move through it at the rate limit, which only the corner check covers.
- The correction's own speed term (rate x |B|) counts only a scalar whose range is not a single value (the other never
  moves); the guard gets one tick instead of two where both ends of the velocity range are the same value.
- `tc_gravity` no longer evaluates the plain URDF for J1 (not in the gravity model's scale list): its term is exactly 0
  by the code's own arithmetic (axis exactly vertical on the base, gravity exactly along -z; checked from the model at
  run time, and 0.0 at 2000 random poses). One `hold_torques` per pose instead of two.

Offline check time (median of 3; the repo's own basis, `crackvision.trace_tracker_live.correction_basis`, method pose,
on the real spec07 seg_004; spec07 gains + gravity model, slow 2):

| Segment / basis | no flag | flag, 18.1 | flag, 18.2 | envelope 18.1 -> 18.2 |
|---|---|---|---|---|
| spec07, cross-track only (c +-5, h [0, 0]) | 14.5 s | 16.8 s | 15.5 s | 2.05 -> 0.85 s |
| spec07, c +-5, h [0, 4.9] | 14.5 s | 17.0 s | 16.3 s | 2.28 -> 1.67 s |
| spec07 cross-track, + friction model + observer | 15.3 s | - | 16.3 s | 0.86 s |
| simulated smooth run's trace (19.9 s, window 11.8 s), cross-track | 21.6 s | 32.0 s | 25.3 s | 9.99 -> 3.23 s |

Simulated runner (`--simulate --guard-sim --chain`, slow 2, chain replayed): spec07 seg_004 18.96 s without the flag
(earlier runs 20.4 s: about +-1.5 s from run to run), envelope part inside the check thread 1.43 s (cross-track) /
2.65 s (c + h), accepted. **The simulated smooth run's trace is still refused with the flag** (nominal check 26.8 s,
limit 30 s; the envelope needs about 4 s in the runner): it sits within 0.75 Nm of the J2 cap (9.25 Nm nominal worst,
9.81 Nm with the correction), so 212 of its samples need the exact gravity sag grid at both corners
(about 11,000 gravity evaluations). That is not a duplicate; making it fit needs a decision (see the report).

## What it does

`demo_move.py --trace-correction config/robot/trace_correction.yaml` (per run, needs `--chain`; pass it through
`DEMO_EXTRA`). A chain segment that carries a `trace_correction` basis (rad/mm per joint at each point, written by the
repo's smooth run) is pre-flighted over the whole allowed correction envelope, and while it plays the runner sends

    q_cmd = q_ref + c * Bc(t) + h * Bh(t),   v_cmd = v_ref + c dBc/dt + h dBh/dt + c' Bc + h' Bh

with Bc, Bh interpolated exactly like the reference (same knots x slow, same monotone cubic), and c, h following
`<chain dir>/trace_correction.json` (polled <= 20 Hz, <= 4096 bytes, never trusted) clamped to the corridor, at the rate
limit, held when commands stop, back to 0 later; 0 outside the window, and out of the command in holds, park, guard
hold and after any abort. The corrected command is what the guard, the feed-forward laws (Dahl friction, observer),
the tracking abort, the CSV `ref` columns and `--state-file` see. Without the flag the basis is never read.

Hard limits in code (a config outside them is refused): |c| <= 6 mm, 0 <= h <= 8 mm, rate <= 5 mm/s, per-joint offset
<= 60 mrad, poll <= 20 Hz, hold_after 0.2-5 s, decay_after hold..10 s.

## Interface (as built)

- Config `config/robot/trace_correction.yaml`, schema `crackvision.trace_correction/1`: `c_mm` [lo, hi] (contains 0),
  `h_mm` [0, hi], `rate_mm_s`, `hold_after_s`, `decay_after_s`, `joint_offset_max_mrad`, `poll_hz` (all required;
  `notes` / `provenance` / `created_utc` / `producer` allowed; anything else refused).
- Segment key `trace_correction` (schema `crackvision.trace_correction_basis/1`): all keys required incl. `limits`;
  `t_s` = the segment's point times; `window_s` ends must be point times; rows at or outside the window ends exactly 0;
  per-joint offset bound (c_max |Bc| + h_max |Bh|) <= `joint_offset_max_mrad`. The corridor used is the tighter of
  config and `limits`.
- Command file `<chain dir>/trace_correction.json` (`crackvision.trace_correction_cmd/1`): `seq`, `segment` (basename),
  `c_mm`, `h_mm`, `t_meas_unix_ns`, `t_write_unix_ns` required; refused (counted by reason) when malformed, too large,
  wrong schema / segment, seq not increasing within the segment, non-finite, meas after write, write older than
  `hold_after_s` or > 1 s in the future.
- Outputs with the flag only: `<run>.tc.csv` (every cycle of a basis segment: t_s, mode, seg, segment, t_traj_s,
  in_window, state, targets, c, h, seq, age, per joint plan + off), trailing `tc_*` columns in `<run>.aux.csv`,
  `trace_correction` in the `--state-file` document (applied c / h, targets, seq, age, state, offset_rad, ref_plan_rad;
  `ref_rad` there and `jN_ref` in the main CSV are the command SENT), `trace_correction` in the summary (config, per
  segment counters / extremes, zero events, poll cost) and in `seg_NNN.accepted.json` (envelope report).

## Pre-flight for a segment with a basis (in the check thread, inside the 30 s limit)

Nominal checks unchanged, then over the window: limits and planned speed at the 4 corners of the (c, h) box every
5 ms (the correction's own speed at the rate limit added); every 50 ms at each corner: gripper_link z >= 0.045 m and
the guard's own `preflight.check_plan` (joint windows, speed + stopping distance at both ends of the velocity range,
gains, keep-out >= 0; tau sent as 0 because tau_ff_max >= the runner cap is checked and the runner never sends more than
its cap); gravity: today's sag rule applied to the corrected reference (slope bound from masses + rigid chain distances,
exact corner evaluation where the bound is not enough).

spec07 seg_004 + synthetic basis (repo `crackvision.arm_ik`, damped LS, plate normal +z, raised-cosine ramp 0.6 s),
`--gains j2=100/4,j3=80/4 --gravity-model`, slow 2, the real guard config:

| | offline check (median of 3) | envelope part | simulated runner check |
|---|---|---|---|
| without the flag | 14.7 s | - | 20.4 s |
| flag, position + orientation basis (36 mrad bound) | 17.2 s | 2.3 s | 23.4 s (no writer) / 22.6 s (writer) |
| flag, position-only basis (22 mrad bound) | 16.8 s | 1.7 s | - |
| + friction model + observer, without / with the flag | 15.6 / 18.2 s | 2.4 s | - |

The real arm took 20.0 s for this segment without the flag (limit 30 s). J2 gravity: 8.71 Nm nominal worst, 9.66 Nm
with the correction (cap 10).

## Simulated runs (fakebus + real guard config, spec07 chain replayed, slow 2)

- Flag + a separate-process 5 Hz writer (targets c/h 3/1, then -2/3, then 6/-1, then the writer dies): completed, no
  guard fault; 140 commands accepted, 0 refused, 30 clamped; max rate seen 4.0 mm/s, 0 violations; the command sent =
  plan + offset in every row (CSV rounding 5e-5 rad), offset = c Bc + h Bh within 5e-8 rad; states outside_window ->
  fresh -> hold (1.5 s after the last write) -> decay (3 s) -> 0 before the window closed; largest offset 21 mrad (J3).
- Flag, no writer: nothing applied in any cycle (the loop sent the path's own dicts), and the trace segment's
  reference equals the run without the flag at every common time point (921 of 921; the simulated chain's row times
  jitter by 5-10 ms of simulated time in both runs).
- Loop timing, 200 Hz deadline loop as on the arm, real seg_004 + basis, writer at 5 Hz, 8000 cycles: period mean
  5.000 / 5.000 ms, p99 5.058 / 5.066 ms, max 5.11 / 5.11 ms without / with the hook, 0 late cycles; hook cost mean
  0.10 ms, max 0.42 ms; one file read max 0.19 ms.

## Tests

`env -u PYTHONPATH ~/miniconda3/envs/rebot/bin/python -m unittest test_trace_correction` (38 OK with 2026-11-18.2: + the corner sets for [-5,5]x[0,0], [-5,5]x[0,5], [0,0]x[0,0], [0,0]x[0,5], [0,5]x[0,0], a violation caught at each distinct corner, the structurally zero J1 gravity; 35 OK with .1), with
test_first_move_j1, test_demo_move, test_guarded_runs, test_chain_mode and test_ff_laws (53 OK + 1 skipped, 45 OK, 26 OK, 7 OK, 31 OK; the same with .1 and .2).
`test_ff_laws.test_version` now asserts the version string contains 2026-11-17.1 (it is kept in the history).
Without the flag the MIT command stream, the run CSV and the aux CSV are byte-identical to the 2026-11-17.1 runner
(plain, gravity model + both laws, aborted run with park, guard fault hold + park).
