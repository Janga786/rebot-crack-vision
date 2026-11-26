# First crack run on the powered arm, case `print02`, 2026-11-11

> **Public copy.** `MANIFEST.json` and `SHA256SUMS` describe the full archive. The runner CSV logs and the camera frames under `data/` (about 24 MB) are kept in the private working repository and are available on request.

Archived 2026-11-11T20:12:21Z by `scripts/crack_pipeline.sh archive print02` (copies; the originals are untouched). Every file
and its sha256 is in `MANIFEST.json` and `SHA256SUMS`.

| | |
|---|---|
| Case | `print02` |
| Session | 2026-11-11T20:04:06Z to 2026-11-11T20:12:15Z, slow 2, DEMO_EXTRA `--gains j2=100/4,j3=80/4`, outcome **completed** |
| Preflight | `preflight_20261111T200019Z.json`: GO, WARN D405 capture |
| Runner | demo_move.py 2026-10-29.4; sha256 run-trajectory.sh `699a2d69f7985f5a`, demo_move.py `5352950a792d4681` |
| Guard approval | Janga786 (2026-10-29T21:01:59+00:00) |
| Arm steps | search: completed, scan: completed, trace: completed |
| Search | found at stop 1, centre [0.3289, -0.0158, 0.0048] |
| Scan / crack gate | 1 of 2 component(s) accepted, best #1 |
| Trace plan | 118 mm, hover 16.2 cm, tilt 0 deg, traced component #1 |

## What the operator saw (fill in)

- Print used (number, paper, where it lay: x, y on the table, taped?):
- Lighting (glare? shadows from the arm?):
- Camera mount side confirmed by eye (up-facing gripper face at the fold)? yes / no:
- Search: did it find the print? which stop?
- Scan: did the overlay show the crack in red? anything accepted that is not the crack?
- Preview: did green sit on red?
- **Trace offset from the crack** (measure: along x, along y, roughly in cm; a few cm is expected until GEOM-05/07):
- Hover height above the print (about 14 cm expected):
- **Wobble** (which joint, how much, when: approach / trace / return):
- **Anything refused or stopped** (REFUSED, GUARD FAULT, ABORT, stop/off typed, 24 V cut):
- kd 4 override used? (DEMO_EXTRA above):
- Anything else:

## Files

- `data/camera/print02/crack_trace_capture.json` (955 B)
- `data/camera/print02/input/print02.png` (569472 B)
- `data/camera/print02/print02_argmax.png` (1401 B)
- `data/camera/print02/print02_components.json` (4588 B)
- `data/camera/print02/print02_components.png` (1739 B)
- `data/camera/print02/print02_crack_prob.png` (279981 B)
- `data/camera/print02/print02_depth.png` (182620 B)
- `data/captures/print02_capture.json` (1902 B)
- `data/comparisons/print02_comparison.png` (612519 B)
- `data/crack_trace/print02_search/search_result.json` (6136 B)
- `data/crack_trace/print02_search/stop_00_color.png` (505006 B)
- `data/crack_trace/print02_search/stop_00_components.json` (3227 B)
- `data/crack_trace/print02_search/stop_00_depth.png` (170662 B)
- `data/crack_trace/print02_search/stop_00_overlay.png` (503847 B)
- `data/crack_trace/print02_search/stop_01_color.png` (555806 B)
- `data/crack_trace/print02_search/stop_01_components.json` (4421 B)
- `data/crack_trace/print02_search/stop_01_depth.png` (192003 B)
- `data/crack_trace/print02_search/stop_01_overlay.png` (554550 B)
- `data/crack_trace/print02_search/stop_02_color.png` (593081 B)
- `data/crack_trace/print02_search/stop_02_components.json` (3224 B)
- `data/crack_trace/print02_search/stop_02_depth.png` (210797 B)
- `data/crack_trace/print02_search/stop_02_overlay.png` (593399 B)
- `data/crack_trace/print02_search/stop_03_color.png` (584501 B)
- `data/crack_trace/print02_search/stop_03_components.json` (4365 B)
- `data/crack_trace/print02_search/stop_03_depth.png` (203485 B)
- `data/crack_trace/print02_search/stop_03_overlay.png` (584605 B)
- `data/crack_trace/print02_search/stop_04_color.png` (586032 B)
- `data/crack_trace/print02_search/stop_04_components.json` (5575 B)
- `data/crack_trace/print02_search/stop_04_depth.png` (185156 B)
- `data/crack_trace/print02_search/stop_04_overlay.png` (584668 B)
- `data/crack_trace/print02_search/stop_05_color.png` (493080 B)
- `data/crack_trace/print02_search/stop_05_components.json` (3225 B)
- `data/crack_trace/print02_search/stop_05_depth.png` (174181 B)
- `data/crack_trace/print02_search/stop_05_overlay.png` (491854 B)
- `data/crack_trace/print02_search.log` (1639 B)
- `data/crack_trace/print02_capture.log` (1387 B)
- `data/crack_trace/print02_trace.json` (29745 B)
- `data/crack_trace/print02_trace_plan.json` (7737 B)
- `data/crack_trace/print02_trace_preview.png` (573362 B)
- `data/crack_trace/print02_session.json` (2288 B)
- `data/nnunet_input/print02_0000.png` (569472 B)
- `data/operator_runs/print02_run_state.json` (2485 B)
- `data/overlays/print02_mask.png` (930 B)
- `data/overlays/print02_overlay.png` (568708 B)
- `data/paths3d/print02_paths3d.json` (401325 B)
- `data/paths/print02_paths.json` (27844 B)
- `data/paths/print02_paths_overlay.png` (568540 B)
- `data/predictions/print02.png` (921 B)
- `data/skeletons/print02_skeleton.png` (745 B)
- `data/skeletons/print02_skeleton_overlay.png` (569458 B)
- `data/skeletons/print02_skeleton_stats.json` (309 B)
- `plans_at_archive_time/search.json` (94482 B)
- `plans_at_archive_time/scan.json` (1542 B)
- `preflight/preflight_20261111T200019Z.json` (6602 B)
- `bench/print02/bench.json` (2450 B)
- `bench/print02/color.png` (637757 B)
- `bench/print02/components.json` (3284 B)
- `bench/print02/depth.png` (283877 B)
- `bench/print02/overlay.png` (651173 B)
- `runner_runs/traj_search_20261111T200638Z.json` (6763 B)
- `runner_runs/traj_search_20261111T200638Z.csv` (5672345 B)
- `runner_runs/traj_scan_20261111T200931Z.json` (5164 B)
- `runner_runs/traj_scan_20261111T200931Z.csv` (3344574 B)
- `runner_runs/traj_print02_trace_20261111T201121Z.json` (6500 B)
- `runner_runs/traj_print02_trace_20261111T201121Z.csv` (2766809 B)
- `guard/events.jsonl` (1274 B)
- `guard/arm_guard.approved.json` (649 B)
