# Runner snapshot, 2026-11-11

`~/rebot_setup` is not under git; this is the runner as of the first smooth runs (demo_move.py 2026-11-11.2).

- `--chain DIR`: one enabled session; the runner holds each segment's end and plays `DIR/seg_NNN.json` as they appear,
  each checked first (path, limits, speed caps, gripper floor, the return to the fold incl. its arm_guard pre-flight;
  a check over 30 s = refused). `DIR/finish` or `--chain-wait` s without a segment -> back to the fold, motors off.
- The state file also carries `torque_nm`, `ff_nm`, `chain_index/played/refused`.
- `TABLE_Z_MIN` 0.12 -> 0.07 (with arm_guard.toml gripper_link z_min, approved by the operator).
- Tests: `env -u PYTHONPATH ~/miniconda3/envs/rebot/bin/python -m unittest test_chain_mode test_guarded_runs test_demo_move`
  (78 OK). The pre-chain copy is `~/rebot_setup/backup_pre_chain_2026-11-11/`.
