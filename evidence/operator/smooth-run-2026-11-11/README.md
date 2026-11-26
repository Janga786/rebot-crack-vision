# Smooth runs on the real arm, 2026-11-11 (3D-printed crack plate)

One go at the fold each; `scripts/crack_pipeline.sh smooth CASE 2` (docs/motion/SMOOTH_RUN.md). Runner summaries are
the `traj_specNN_first_*.json` files; per case: `smooth_run.json` (events, sweep views, merged crack, trace plan),
stop/scan overlays, `trace_preview.png`, the terminal log.

| case | flow | result |
|---|---|---|
| spec01 | early-stop search, scan 15 cm | home before the scan: the move in would bring gripper_link to 0.039 m (< 0.04 floor) |
| spec02 | early-stop search, scan raised to 16 cm | scan OK (151 mm, p 0.95); path3d refused the capture record (0.132 s frame/state skew) -> fixed |
| spec03 | 3-stop sweep, merge, scan 20 cm | **traced** 121 mm at 8.0 cm hover, home; J2 max 75 mrad |
| spec04 | same, live viewer on | **traced** 119 mm at 8.0 cm hover, home; J2 max 74 mrad; first real groove reading (2.9 mm) |

All four: outcome `completed`, no guard fault. These ran on the CAD end-effector: the later fit
(config/robot/end_effector.fitted_2026-11-11.yaml, camera ~18 deg steeper, real fingertip 4.8 cm from the model's
point) shows the real crack at x ~ 0.25 (not 0.33) and the real fingertip lower than planned (spec02 scan: ~1.8 cm over
the plate) -> guard floor 0.07, the fit in force, the refitted gravity model on by default.
