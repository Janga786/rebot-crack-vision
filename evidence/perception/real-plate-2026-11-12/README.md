# Depth on the REAL printed plate, from the 2026-11-11 frames (scored 2026-11-12)

12 real D405 frames of specimens/crack_01 saved by the 11-11 runs (4 scan views at 13.5-24.3 cm, 8 sweep stops at
~23.5 cm; one frame each, no burst) wrapped as capture runs (`make_runs.py`) and scored against the STL with
`tools/depth_benchmark.py --real` (`depth_benchmark_real1111_real.{md,json}`). Nothing was run on the arm or camera.

**Registration first** (`registration_old_vs_new.txt`, `reg_check.py`): the whole-image fiducial search registered
3 of 12 frames and one of them wrongly; the outline-first method (crackvision.specimen_eval, 2026-11-12) registers
12 of 12 with the four holes confirmed: reprojection 0.78-1.23 px, plate-plane residual 0.17-0.49 mm.

**Scoring fix**: points more than 5 mm above the plate's top or deeper than the deepest groove + 3 mm are dropped
before the height map (the table past an edge, an occluder); before, a handful of such cells made the surface RMSE
4-18 mm and groove-depth ratios 60x.

| | single frame |
|---|---|
| plate-top RMSE, scans 13.5-18.6 cm | 0.22-0.32 mm |
| plate-top RMSE, sweep stops ~23.5 cm | 0.49-0.87 mm |
| **groove depth read / true (median along the main crack)** | **0.05-0.11** (12 views fused: 0.16) |
| same, grooves wider than 3 mm | 0.04-0.13 |
| crack floor recovered to >= 70 % | ~0 % of its length |

**What it means**: at the distances the pipeline works at, the D405's own depth fills the groove almost completely
(it reads about a tenth of its depth, whatever the width): the groove filter's depth evidence on the real plate is
weak, and "how deep is the crack" cannot come from the camera's depth image at 18-25 cm. Next measurements (the lab
session's job 2, docs/LAB_SESSION_2026-11-12.md): the left/right infrared bracket through our own matcher
(`tools/stereo_groove_study.py --real`), the plate turned 90 deg (groove across the stereo baseline), 1280x720, and
the multi-view fusion of the depth session.

## Registration robustness (after two review rounds, 2026-11-12)

The 12 real frames under synthetic perturbations (the review's harness), the final code against the code before the
overnight changes (1210c7b): a half-image shadow at 50 % (48 variants) 33 -> 47 registered (the rest refused or
warned, never wrong); a 60 % lighting ramp (48) 45 -> 48; a fingertip-like occluder over the plate (60) 40 -> 40
(a covered hole is refused); depth cut along one edge (8) 8 wrong poses (2-11 mm, labelled precise) -> 8 refused.
Every pose that registers is within 0.3 mm of the unperturbed one. What it took: holes judged by darkness relative
to their surroundings, every outline side within 5 % on its own, 3 of 4 corners agreeing with the holes' pose,
and the plate's top found by depth (what stands on its own plane a plate's height above the table) as well as by
brightness, so a shadow edge across the plate no longer splits it.

## Trace frames: the gripper in front of the plate (2026-11-12)

At the trace hover the crack sits just above the fingertip in the image, so the real gripper covers part of the
plate (the simulator draws no gripper: its 28/28 trace frames were optimistic). `trace_view_gripper.py` turns each
real frame (exact view synthesis: a pure camera rotation with the lens model, so the true pose is known) to put a
crack point at the fingertip's image position, at 5 points along the crack, and pastes the real gripper (colour +
depth from stop_spec03_2). 12 frames x 5 points:

| | registered | worst corner vs true pose |
|---|---|---|
| no gripper | 55 / 60 | 0.44 mm |
| gripper, before | 36 / 60 | 1.17 mm, unwarned (the gripper's black edge taken for a hole) |
| gripper, + 3-hole pose | 45 / 60 | 0.81 mm |
| gripper, + outline joined across it | 47 / 60 | 0.81 mm |
| after the review (below) | 45 / 60 (31 four-hole, 14 three-hole, labelled) | 0.92 mm |

Now: the gripper (what stands >= 25 mm in front of the plate's plane, plus its no-depth black body right next to
it) is masked out of the hole search and of the "plain surface" darkness floor, and one hole that the outline's
pose puts under the gripper may be left out (pose from the other three, `Registration.hidden_fiducials`; the
outline's corners still have to agree). The plate's pieces on either side of the gripper (same plane) are then joined into one outline, its sides fitted
away from the gripper's edge. Of the 13 still refused, 3 have the plate off the image edge. The earlier
jaw-shaped occluder sweep: 40 -> 50 of 60; shadows / light ramps / edge cuts unchanged, all within 0.5 mm.

Review of the gripper code (2026-11-12, an independent agent with its own harnesses, scratchpad iter29): three ways
to an unwarned pose 1-2.4 mm off, all fixed and re-run:
- a hole at the gripper's edge had half its dark response masked and its pick pulled ~2 mm: a hole whose search disk
  reaches the gripper is now treated as hidden (never picked);
- a hole-like speck next to a hole was averaged into it or taken for it (an older weakness, worse with 3 holes): the
  pick is now the centroid of the hole's own area around the peak, and a rival blob >= 0.85 as dark, hole-sized, a
  diameter away makes the hole ambiguous (not found). Test on a real fixture: previous code 1.17 mm, now < 1;
- the 3-hole pose itself reaches ~1.2 mm at the plate's corners with good picks (8 of 480 edge-sweep runs just over
  1 mm): it now carries a warning; `tools/trace_accuracy.py` scores it but flags it (`three_holes`,
  `registered_from_3_holes`).
Timing: ~1.75x the previous registration (median 2.25 vs 1.29 s per frame), was 3-5x before the fix (OpenCV
morphology, points once per frame, once per plane). Open: a speck closer than a hole diameter merges into the hole's
blob (the 4-hole path, older). The 180-degree orientation test now leaves out the gripper too (5a16ee8).
