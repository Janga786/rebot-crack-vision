# Runner snapshot, 2026-11-17

`~/rebot_setup` is not under git; this is the runner with the opt-in feed-forward laws of
docs/motion/CONTROL_RESEARCH_2026-11-17.md (demo_move.py 2026-11-17.1). Nothing here has run on the arm.

- `--friction-model FILE` (crackvision.friction_model/1, `ff_laws.py`; needs `--gravity-model`): for the joints in the
  file the Coulomb term `F x tanh(v_ref / 0.02)` is replaced by a Dahl friction term switched by the reference
  displacement (it keeps its value at rest and at trace speed), level `eta x (f0 + mu x |gravity ff|)`. Advanced once
  per command cycle in every mode with the reference about to be sent; 0 and not advanced at enable. Refused together
  with `--friction` on the same joint.
- `--observer FILE` (crackvision.ff_observer/1; needs `--gravity-model`): slow (<= 0.5 Hz), clamped correction
  `kp x (ref - pos)`: run in path / chain_hold / final_hold (frozen after `freeze_after_s` at rest), hold in settle /
  to_zero / wait_go, decay in park and the guard hold.
- Both: friction + observer terms give way at the cap like the Coulomb term (total <= cap - 0.05 Nm; gravity + bias
  over the cap still aborts / is refused). The pre-flight, the gravity margin and the `--chain` checks evaluate the
  largest |tau_ff| the laws can produce (formula from the loaded parameters, fresh objects; never the loop's state),
  which stays inside arm_guard's `tau_ff_max` (10 / 2.5 Nm). With the flags, `gravity_margin_nm` is the margin of that
  worst-case total. Summary: `friction_model`, `observer` (file, sha256, values, max |term|, value at the end).
- Every run: `<base>.aux.csv` (<= 1 row/s: t_s, mode, per joint t_mos, t_rotor, obs_ff, dahl_u) and per-joint
  start / max / end temperatures in the summary. A write error there only stops the side file.
- Without the new flags the MIT command stream and the run CSV are byte-identical to the 2026-11-11.2 runner
  (tested: plain trajectory, `--gravity-model`, an aborted run with park, a guard fault hold + park).
- `test_demo_move.py`: one pre-existing failure fixed in the test only (the table-collision choreography used J2 -0.6,
  which since the 2026-11-15 floor of 0.045 m clears it at 0.047 m; now -0.7).
- Tests: `env -u PYTHONPATH ~/miniconda3/envs/rebot/bin/python -m unittest test_ff_laws` (31 OK), with
  test_first_move_j1 (53 OK, 1 skipped), test_demo_move (45 OK), test_guarded_runs (26 OK) and test_chain_mode (7 OK).
  Simulated rehearsals with `--gravity-model` + both laws: spec07 seg_004 via `run-trajectory.sh --rehearse` and the
  whole spec07 chain session (first + seg_001..004): completed, no guard fault. The pre-change copy is
  `~/rebot_setup/backup_pre_ff_laws_2026-11-17/`.
