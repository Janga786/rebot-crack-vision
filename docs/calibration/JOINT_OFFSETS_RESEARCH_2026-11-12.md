# Joint zero offsets together with the hand-eye calibration: researched, NOT built (2026-11-12)

Question: can the hand-eye session also estimate the arm's joint zero offsets (HANDEYE_KIT.md §7: unknown offsets of a
few mrad shift the lifted scene by up to 4.8 mm while the validation only sees 1.8 mm), and settle where the
2026-11-11 fit's ~18° camera error sits? A research workflow (solver map, literature, an observability study on our
22 poses, a design, an adversarial critique) answered it overnight; all numbers synthetic, nothing run on the arm.
Scripts: the session scratchpad `iter3/` (not kept); the conclusions below are what matters.

## What is identifiable

- With the board's pose free (it is), **J1 and J6 offsets are never identifiable** from camera-on-arm data: a J1
  offset is exactly a board yaw, a J6 offset exactly a camera-mount rotation about gripper +X (null vectors
  (d1, B_rz) = (-0.71, +0.71) and (d6, X_rz, X_ry) = (0.71, 0.59, -0.38)).
- **J2-J5 are identifiable on our 22 poses** (condition number 73-140): standard deviations 0.8 / 1.25 / 1.05 /
  0.81 mrad with 0.1 px image noise + 1 mrad joint-reading noise, but only with a noise-weighted (errors-in-
  variables / GLS) solve. A plain reprojection least-squares gets 1.3-5.8 mrad: few-mrad offsets are not
  recoverable that way. d3/d4 correlate at -0.86 (J2, J3, J4 are parallel).

## Why it was not built

The adversarial check broke the design's safety net (verified in simulation):
- joint-reading noise of 2-3 mrad instead of the assumed 1 mrad: offsets falsely "significant" in 20-67 % of trials,
  while the total chi-square stays near 1 (1,100 pixel rows dilute ~100 joint rows);
- **a 1-2 mm error in the URDF's link geometry turns into confident 4-11 mrad "offsets"** (100 % of trials, chi-square
  ~1.05); a 1 mm perpendicular J3->J4 offset is 0.985-correlated with d3/d4 and cannot be told apart;
- an unmeasured 99.5 % board print or a 0.5 % focal-length error biases d2/d3 by 1-3 mrad.
A few mrad on J3/J4 is exactly what 1 mm of CAD error looks like, so the output would not be a joint zero, and
applying it on the command side would mis-correct everywhere. A version that could be trusted needs competing
geometry models (link lengths + board scale), gating on the joint-noise rows, and the validation poses as the
confirmatory test (the critique's "required changes", kept with the session notes): a multi-day piece of work for a
diagnostic, not a fix.

## What the research did settle

- **The 18° is not a J4 zero offset.** Re-running the 2026-11-11 fit with a J4 offset free on the real search/scan
  views gives d4 = 0.040 ± 0.049 rad (the "J4 = 0.311 rad" hypothesis is ~5.5 σ away): those views were not at
  J5 = J6 = 0 (J6 spanned -0.10..+0.13 rad), which already separates a J4 offset from a mount pitch.
  **Sign convention**: that fit's offset is true - reading; the runner, `handeye_sim` and `handeye_capture` use
  reading - true (q_true = q_read - offset), so in their convention it is -0.04 ± 0.05 rad.
- **Camera mount vs gripper/flange pitch cannot be told apart by any camera-on-arm data** (both sit after J6: an
  exact gauge with the hand-eye transform). It matters only for what the URDF places in gripper_link without the
  camera (collision boxes, the tool's pointing axis, the gravity model's centre of mass). A non-camera check
  answers it: an inclinometer / spirit level on the gripper's flat face at a known pose (e.g. the fold, or J2-J6 = 0
  if reachable), compared with the URDF.
- For the crack trace (J5 ≈ J6 ≈ 0), a J4 offset is exactly absorbed by the hand-eye transform and the fingertip
  fitted through the camera: the see-then-touch error the offsets would fix (73 mm -> 0.9 mm in the 0.311 rad
  simulation) does not apply to the current operations.

## What to do instead

- Run the hand-eye session as planned (docs/LAB_SESSION_2026-11-12.md). Its validation spread and the approach-
  direction screen bound the arm's kinematic errors at those poses.
- Judge the whole chain where it matters, at the crack, with `tools/trace_accuracy.py` (camera-only fingertip vs
  the registered plate): no FK, no calibration in the number.
- If an absolute (not just consistent) accuracy is needed later: a touch test (GEOM-07 tool-tip calibration) or an
  external measurement, not more camera data.
