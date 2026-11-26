# End-to-end accuracy of the real 2026-11-11 traces (audit 2026-11-12)

Read-only analysis, nothing run on hardware. `audit.py` reproduces every number (run from the repo root with
`./env.sh python evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/audit.py`; it reads
data/camera, data/captures, data/crack_trace and ~/rebot_setup/runs, which are not in git); `check.py` is the
independent re-derivation (agreement within 0.1 mm, no frame/sign/unit mistakes).

The true crack = the plate registered from its fiducials in the scan frame (crackvision.specimen_eval, outline-first),
put in base through FK of the measured joints and the FITTED camera; the fingertip = the fitted tool point at the
MEASURED joints (runner CSV).

## Per case

### spec03 (smooth run, CSV traj_spec03_first_20261111T211638Z, trace = seg_004.json = CSV path block t 55.09-79.94 s, 12.43 s x slow 2, end-point match 0.05 mrad)

- **true_crack_base_fitted**: Plate registered in the scan frame: outline+fiducials, reprojection 0.91 px rms (max 1.26), plate-plane rms 0.26 mm, PnP vs depth normal 0.67 deg, camera 186 mm above the plate. Mapped through FK(measured scan joints, J1 offset 0.00591 removed) and the FITTED camera: plate top z = 13.2 mm at the crack (corners 12.8-13.6), tilt 0.23 deg, plate x axis yaw -91.9 deg. Main centreline runs from (260.3, 58.6, 13.0) to (232.0, -58.6, 13.4) mm, midpoint (255.7, -3.2) mm, length 155.9 mm along the 0.5 mm resampling (158.8 mm nominal). The same plate seen from sweep stops 0/1/2 (fitted camera, in-sample): centreline 2.9/3.3/4.2 mm mean (max 4.5) from the scan's, top z 14.7-14.8 mm, tilt <= 0.78 deg. With the CAD camera the same registration puts the plate at midpoint (325.5, -19.2, -15.0) mm, tilted 17.7 deg, and the four views disagree by 15-38 mm.
- **planned_vs_true_lateral_mm**: 62 planned surface points (CAD camera; rebuilt from data/paths3d/spec03_paths3d.json, flattened and smoothed as plan_trace does, 119.5 mm long) against the true main centreline, xy distance: min 63.9 / median 69.6 / p95 70.6 / max 70.8 mm. This is a systematic shift of (+64.2, -19.4) mm in base, i.e. too far out along +x. The planned surface sits 29.3 mm (median; range -30.5 to -26.9) BELOW the true plate top, and the plan normal was tilted 17.9 deg from vertical (true plate 0.2 deg).
- **replanned_fitted_vs_true_mm**: The same surface points re-lifted with the FITTED camera at the measured scan joints (a rigid 17.8 deg / ~72 mm correction) against the true centreline: xy min 0.0 / median 0.8 / p95 1.8 / max 2.4 mm, mean offset (+0.2, 0.0) mm; height above the true top -0.1 to +0.3 mm (median +0.1); covers arc 6.4-153.7 of 155.9 mm. Both sides of this comparison pass through the same camera transform, so it measures perception (detection + band_plane lift vs fiducial registration), not the calibration error that remains.
- **tracking_mm**: Trace piece = CSV t 62.6-77.3 s, 1468 samples at 100 Hz. Fitted tip FK(ref) vs FK(measured): lateral xy min 3.0 / median 6.4 / p95 10.9 / max 12.5 mm. Vertical (measured - ref): -18.7 to -10.0 mm, median -13.6 (the tip ran low). Mean error vector (-6.6, +0.4, -13.9) mm, which is J2 sag: median ref-pos is J2 +64.3 mrad, J3 +2.7, J4 -4.1. With lag removed, the xy distance to the commanded tip path is median 6.3 / max 10.5 mm, so the error is static sag, not lag. Sensitivity at this pose (mm per mrad): J2 (0.11, 0, 0.23), J3 (-0.37, 0, -0.24), J1 (0, 0.25, 0).
- **clearance_mm**: Fitted fingertip at the measured joints, height above the true (scan-registered) plate top along its normal: min 11.9 / median 16.7 / p95 20.3 / max 20.5 mm. The minimum over the whole segment including approach and retract is also 11.9. The tip was over the plate for 100% of the trace. For comparison: fitted tip at the commanded joints 30.7 median; CAD tool point at the commanded joints 46.6 median; the plan believed 80 mm. gripper_link measured z min 36.8 mm in base. If the stop-view plate top (14.8 mm) is the right one, subtract 1.6 mm.

### spec04 (smooth run, CSV traj_spec04_first_20261111T212525Z, trace = seg_004.json = CSV path block t 63.79-88.50 s, 12.36 s x slow 2, end-point match 0.04 mrad)

- **true_crack_base_fitted**: Registration: outline+fiducials, 1.01 px rms (max 1.36), plate-plane rms 0.26 mm. Via FK(measured scan joints) and the FITTED camera: plate top z 13.1 mm (corners 12.8-13.6), tilt 0.24 deg, yaw -91.8 deg. Main centreline from (260.3, 58.7, 12.9) to (232.3, -58.5, 13.4) mm, midpoint (255.9, -3.1) mm. The plate had not moved since spec03 (within 0.3 mm). Stops 0/1/2 (in-sample): centreline 3.0/3.5/4.3 mm mean (max 4.6) from the scan's, top z 14.7-14.9, tilt <= 0.79 deg. With the CAD camera: midpoint (325.6, -19.1, -15.0) mm, tilt 17.7 deg, views disagree by 15-38 mm.
- **planned_vs_true_lateral_mm**: 61 planned surface points (118.4 mm, rebuilt from data/paths3d/spec04_paths3d.json): xy distance to the true centreline min 63.7 / median 69.5 / p95 70.7 / max 70.8 mm, systematic offset (+64.2, -18.7) mm. Planned surface 29.5 mm (median; -31.0 to -27.0) below the true top. Plan normal tilted 18.6 deg.
- **replanned_fitted_vs_true_mm**: Re-lifted with the fitted camera: xy min 0.0 / median 0.7 / p95 1.7 / max 2.4 mm, mean offset (+0.1, -0.1) mm; height +0.1 median (-0.2 to +0.2); covers arc 8.4-153.3 of 155.9 mm. As for spec03, this measures perception, not calibration.
- **tracking_mm**: Trace piece = CSV t 71.3-85.9 s, 1436 samples. Fitted tip lateral xy min 2.6 / median 7.2 / p95 9.9 / max 11.1 mm. Vertical (measured - ref) -17.9 to -10.8 mm, median -13.0. Mean vector (-6.9, +0.2, -13.8) mm. Median ref-pos J2 +62.0 mrad, J3 -0.2, J4 -2.2. Lag removed, xy to the commanded path: median 6.3 / max 9.1 mm.
- **clearance_mm**: Fitted fingertip at the measured joints above the true plate top: min 11.7 / median 16.2 / p95 17.9 / max 20.2 mm, whole-segment min 11.7, over the plate 100% of the trace. Fitted tip at ref 29.8 median; CAD tool at ref 46.1 median; plan believed 80. gripper_link measured z min 37.3 mm. Subtract ~1.7 mm if the stop-view top (14.8) is right.

### print02 (step-by-step trace, CSV traj_print02_trace_20261111T201121Z path seg 1 = t 18.55-38.95 s, 10.20 s x slow 2; plan from data/crack_trace/print02_trace_plan.json, which still holds surface_points_m; scan joints from the separate scan run, as recorded in the capture)

- **true_crack_base_fitted**: Registration: outline+fiducials, 0.88 px rms (max 1.20), plate-plane rms 0.47 mm, camera 243 mm above the plate. Via FK and the FITTED camera: plate top z 14.6 mm (corners 14.0-15.2), tilt 0.60 deg, yaw -91.7 deg. Main centreline from (249.5, 58.3, 14.5) to (221.7, -59.0, 14.9) mm, midpoint (245.2, -3.5) mm; the plate was ~11 mm closer in x than in spec03/04. Only one view was checked (the search-stop frames of print02 were not used). With the CAD camera: midpoint (331.8, -20.7, -11.9) mm, tilt 17.2 deg.
- **planned_vs_true_lateral_mm**: 60 planned surface points (116.1 mm): xy distance to the true centreline min 79.4 / median 86.0 / p95 87.0 / max 87.3 mm, systematic offset (+80.6, -21.2) mm. Planned surface 27.0 mm (median) below the true top. Plan normal tilted 21.0 deg. The plan's surface points cover only true arc 18.6-99.3 mm.
- **replanned_fitted_vs_true_mm**: Re-lifted with the fitted camera: xy min 0.0 / median 0.9 / p95 2.0 / max 2.6 mm, mean offset (0.0, -0.1) mm; height 0.0 median (-0.5 to +0.4); covers arc 8.6-152.2 of 155.9 mm. This measures perception only.
- **tracking_mm**: Trace piece = t 21.5-36.0 s, 1439 samples. Fitted tip lateral xy min 0.4 / median 2.1 / p95 4.1 / max 5.2 mm. Vertical -15.7 to -7.5 mm, median -9.7. Mean vector (-2.1, +0.3, -10.1) mm. Median ref-pos J2 +49.6 mrad. Lag removed, xy to the commanded path: median 2.0 / max 4.8 mm. Smaller than spec03/04 because the arm was higher (hover 162 mm).
- **clearance_mm**: Fitted fingertip at the measured joints above the true plate top: min 89.2 / median 93.9 / max 98.4 mm (plan believed 162). Fitted tip at ref 104.9 median; CAD tool at ref 123.1 median. gripper_link z min 118.3 mm. No contact risk.

## Error budget

Per trace sample the error is split along a chain, and the terms add exactly to the total: true centreline -> perception -> camera calibration -> hover along the plan normal -> tool calibration -> tracking -> measured fitted fingertip. Each term is resolved into signed cross-track / along-track (horizontal, in the true centreline's local frame) and height (along the true plate normal). Means over the trace piece, mm:

spec03, cross-track / height:
- perception +0.4 / +0.1
- CAMERA CALIBRATION +54.7 / -29.2 (|xy| median 71.6)
- hover along the 18-deg-tilted plan normal -18.9 / +76.1 (|xy| 24.6)
- TOOL CALIBRATION (CAD tool point vs real fingertip) -34.1 / -16.1 (|xy| 45.8)
- TRACKING (J2 sag) -4.9 / -13.9
- total -2.8 / +17.0
- End to end: fingertip xy to the true centreline median 3.2, p95 7.4, max 8.5 mm; true arc 25-146 of 156 mm covered.

spec04, cross-track / height: perception +0.2 / +0.1; camera +54.8 / -29.3; hover -19.5 / +75.7; tool -34.8 / -16.6; tracking -5.2 / -13.8; total -4.6 / +16.1. End to end: median 4.2, p95 7.6, max 8.8 mm; arc 32-146.

print02, cross-track / height: camera +69.8 / -26.9; hover (162 mm along a 21-deg-tilted normal) -45.7 / +150.3; tool -35.0 / -18.8; tracking -1.6 / -10.1; total -12.4 / +94.5. End to end: median 13.9, max 17.2 mm.

Dominant terms. Laterally, the CAD camera error (~70 mm) dominates. It was mostly cancelled by two other CAD errors in the opposite direction: the CAD tool point sits ~46 mm from the real fingertip, and the hover was applied along the 18-deg-tilted normal (~25 mm). The traces landed 3-4 mm from the crack by cancellation, not by accuracy. This is consistent with one ~18-deg pitch of the whole camera + gripper assembly that both CAD blocks share. Vertically, clearance fell from the 80 mm the plan believed to ~17 mm: camera -29, tilted hover -4, tool -16, J2 sag -14. Of what is left after cancellation, tracking (J2 sag, ~62-64 mrad, -14 mm vertical and ~6.5 mm lateral) is the largest real term, then the fingertip definition (sigma 8 mm, plus the up-to-10 mm unseen far side of the finger). Perception is about 1 mm.

What the next run (fitted / hand-eye camera + gravity model) should achieve. With the fitted ee the camera, tilted-hover and tool terms should collapse to the calibration residual: 3-5 mm in-sample multi-view spread and 1.6 mm top-height inconsistency. The end-to-end result is weakly coupled to the camera: +/-2 deg or +/-10 mm camera perturbations, with the fingertip re-mapped from its camera observation, change e2e lateral by <= 2.2 mm and clearance min by <= 2 mm, while the crack itself moves 7-10 mm in base. With gravity on, J2/J3 should sit in the friction band: J2 +/-16.5 mrad gives (1.8, 0, 3.8) mm, J3 +/-9.4 mrad gives (-3.5, 0, -2.2) mm, J1 +/-9 mrad gives 2.3 mm in y.

Targets for the next run:
- End-to-end lateral <= 3 mm median, <= 6 mm max, over >= 90% of the 156 mm crack (now 75-80%).
- Fingertip height within +/-5 mm of the planned hover; README §6 plans 87 mm.
- Tracking vertical median |meas - ref| <= 4 mm and lateral <= 3 mm.
- J2 trace error <= ~20 mrad instead of 62-64.

## Caveats

1. Circularity. The fitted camera (end_effector.fitted_2026-11-11.yaml) was fitted on exactly these views: spec03/04 sweep stops 0, 1 + the 20 cm scans, print02 search + scan. It was constrained so that the plate is level, the crack centre is the same in every view, and the table is at z=0 with the plate top at +14.6 mm. Plate tilt (0.2-0.8 deg), top z (13.1-14.9 mm) and the 3-4.6 mm multi-view spread are therefore in-sample residuals, not a validation. The fiducial registration is a different measurement from the fit's crack-centroid and depth-plane inputs, but it still uses the same frames. Plate xy/yaw were only loosely constrained by the fit. Inconsistency found: the scan view puts the top at 13.1-13.2 mm, the stop views at 14.7-14.9 mm.

2. 'replanned_fitted_vs_true' is NOT the remaining calibration error. The re-lifted detection and the registered centreline both pass through the same T_base_optical, so their 0.7-0.9 mm median (2.4-2.6 max) gap is perception: model mask + band_plane lift vs fiducial registration, in camera coordinates. The remaining calibration error cannot be measured from one view. Its only proxies here are the in-sample multi-view spread and the perturbation test.

3. The end-to-end lateral and clearance figures rest on the fitted fingertip. It is a camera observation of the camera-side edge of the closed finger at (0.0082, 0.0358, 0.1382) m optical, sigma 8 mm; its mapping through the fitted camera reproduces the yaml tool xyz to 0.06 mm. The unseen far side of the finger can be up to ~10 mm further along the view. If that side is lower, the real minimum clearance (11.7-11.9 mm) could be near 0-2 mm. No contact was recorded, which comes from the README (no faults), not from this script. The end-to-end figures also rest on URDF FK for the relative motion between the scan pose and the trace pose. The fitted ee is stated valid for J5, J6 near 0; J5 reached 0.17 rad in spec03/04.

4. Assumptions:
- Joint angles are runner CSV pos/ref minus j1_offset 0.00591 rad on J1; verified, since capture positions_rad == CSV pos - offset to 5e-6.
- The specimen is crack_01 for all three cases. Registration succeeded with crack-orientation scoring for each.
- Plate frame z=0 is the top surface. Heights are measured along the registered plate normal.
- The true centreline is the main polyline only; the trace selected the main path of component 0.
- Optical frames are nominal D405 (camera_frames). Registration and paths3d both use the repo distortion model.

5. Reconstruction. smooth_run.json strips surface_points_m. For spec03/04 they were rebuilt from data/paths3d/<case>_paths3d.json, whose mtime matches the run (14:17 / 14:26 MST), using plan_trace's own steps: crack_segments(min 0.01, main, component), flat plane fit, smooth 5. Segment length matched to 1e-4 m. FK_CAD of the commanded seg_004 joints lies within 0.92/1.00 mm of the rebuilt tool path (hover 80 mm along the plan normal). The trace piece is defined as the CSV samples where FK_CAD(ref) is within 1.5 mm of that hover line; approach, retract and transits are excluded, but the whole-segment minimum clearance is also reported. Tracking is same-timestamp FK(ref) vs FK(pos), plus a lag-free path distance, sampled at 100 Hz.

6. Scope. spec01/02 did not trace and were not computed. The print02 search-stop frames were not used for multi-view consistency. Exposure, temperature and finger contact were not logged.

## Recommendations

1. Do not read the 3-4 mm end-to-end result of spec03/04 as accuracy. It came from three CAD errors of 25-70 mm cancelling, and with the 162 mm hover of print02 the cancellation failed (14 mm). Plan only with the fitted (or hand-eye) end-effector, so that the camera, tool point and hover normal all come from the same corrected assembly. The hover normal then becomes the true plate normal (~vertical) and the hover term is purely vertical.

2. Get an independent, non-circular end-to-end measurement on the next run. The wrist camera sees the fingertip and the plate in the same frame, so record colour+depth during the trace, or hold 0.5 s at the trace start, middle and end. Register the plate in those frames and measure the fingertip against the true centreline purely in camera coordinates. That needs no FK and no camera fit, and it validates the whole chain. Add the frames and the per-frame exposure to smooth_run.json, and keep surface_points_m in the record. Currently it is stripped and had to be rebuilt from paths3d.

3. Fingertip. Run the GEOM-07 pivot/probe calibration, or fit a defined probe tip, so the tool point is the physical lowest point and not the camera-side edge (sigma 8 mm, up to 10 mm unseen). Until then, keep >= 20 mm extra hover margin.

4. Tracking. Run with the gravity model on (now the default) and check that the J2 trace error drops from 62-64 mrad to the +/-16.5 mrad friction band. That should cut the vertical sag from ~14 to <= 4 mm and the lateral from ~6.5 to <= 3 mm. Approach the trace start from above, so J2 rests at the lower side of the band and the tip errs upward. Keep checking clearance on the MEASURED pose, not only the commanded one. The guard checks commands; spec03/04 had gripper_link at 36.8/37.3 mm measured under the 40 mm floor of the time.

5. Calibration. Do the hand-eye solve with poses outside these views, and validate it on held-out views: centreline spread and top-z agreement under 2 mm. Resolve the 1.6 mm scan-vs-stop top-height inconsistency, a scan-distance-dependent depth bias or a J2/J3 friction offset at the scan pose. Re-run this audit (iter7/audit.py) on that run with the new ee path to get the after-picture.

6. Coverage. Only 25-146 mm of the 156 mm main crack was traced, and the plan's surface path started 6-19 mm in. Check the path3d/plan end trimming if the full length must be traced.

Files:
- evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/audit.py: reproduces every number (run it from ~/Projects/rebot_crack_vision with ./env.sh python, ~25 s)
- evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/audit_out.txt: printed output
- evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/audit_out.json: all numbers as JSON

Nothing in ~/Projects/rebot_crack_vision or ~/rebot_setup was modified, and no hardware was run.

## Independent check

The analyst's key numbers check out. My script reproduced them independently, through its own register → FK → CSV chain, within 0.1 mm or less. I found no frame, sign or unit mistakes. Circularity limits only what the "true" positions in the base frame and the CAD-error terms mean. It does not limit the end-to-end result.

**Script:** `evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/check.py` (38 lines; run with `./env.sh python` from `~/Projects/rebot_crack_vision`). No repo files were modified and no hardware was run.

**Conventions checked**
- **J1 offset:** CSV `pos − 0.005913` on J1 matches the capture `positions_rad` to 0.005 mrad, for both cases.
- **Trace segment match:** the start and end points of `seg_004` match the CSV `ref` to 0.03–0.05 mrad. The end point falls inside the last `path` block before return: t 55.09–79.94 for spec03 and 63.79–88.50 for spec04. The windows used (62.6–77.3 and 71.3–85.9) are pure `path` mode.
- **Frames:** plate in base = `T_base_opt(q_scan, camera_frames(ee)[1])` applied to `reg.R`, `reg.t`. The plate normal points up, so heights come out positive.
- **Sign:** J2 ref−pos of +64 mrad with ∂z/∂q2 ≈ +0.23 mm/mrad predicts about −14.7 mm. The measured value is −13.7 mm, which agrees.

**Re-derived numbers (analyst value in brackets)**

1. **True crack, fitted camera**
   - Plate top z 13.2 / 13.1 mm, tilt 0.23 / 0.24 deg [same].
   - Midpoint: my centroid is (252.1, −1.2) mm. Using the arc-length midpoint instead adds the plate offset (+1.9, +3.7) mm, which at a yaw of −92 deg moves it by about (+3.7, −1.9) mm in base. That gives about (255.8, −3.1) mm [255.7, −3.2]. The difference is only how the midpoint is defined.
   - CAD camera: tilt 17.66 / 17.72 deg [17.7]. Same-point shift CAD−fit is (+70.0, −16.1, −29.4) mm, median |xy| 71.6 / 71.5 mm [71.6, −29.2]. This is consistent with the 69.6 mm median planned lateral error and the −29.3 mm height.

2. **Tracking**

   | | J2 ref−pos median | dz median (range) | xy median / max | mean error vector |
   |---|---|---|---|---|
   | spec03 | 64.3 mrad [64.3] | −13.7 mm (−18.7 to −10.0) [−13.6] | 6.4 / 12.5 mm [same] | (−6.6, +0.4, −13.9) mm [same] |
   | spec04 | 62.0 mrad [62.0] | −13.0 mm (−17.9 to −10.8) [same] | 7.2 / 11.0 mm [11.1] | (−6.9, +0.2, −13.8) mm [same] |

3. **Clearance and end-to-end**

   | | fitted tip, measured: min / median / max | whole-segment min | fitted tip at ref, median | CAD tool at ref, median | e2e xy to centreline: median / p95 / max |
   |---|---|---|---|---|---|
   | spec03 | 11.9 / 16.7 / 20.4 mm [20.5] | 11.9 mm | 30.7 mm | 46.6 mm | 3.2 / 7.4 / 8.5 mm [same] |
   | spec04 | 11.7 / 16.2 / 20.2 mm | 11.7 mm | 29.8 mm | 46.1 mm | 4.2 / 7.6 / 8.8 mm [same] |

   - CAD tool minus fitted tip, at the same commanded joints: (+45.3, −2.7, +16.0) mm for spec03 and (+45.1, −2.6, +16.5) mm for spec04. This matches the tool term (|xy| 45.8, height −16.1).

**Circularity and interpretation**
- **The "true" crack position in base is not independent ground truth.** It goes through the fitted camera, which was fitted on these same spec03/04 scans. The fit also forced the plate to be level and the table to sit at z=0. So the near-zero tilt, the 13.1–14.9 mm top z, and the absolute base xy are partly by construction. The "camera calibration ~70 mm" and "hover ~25 mm" terms are measured against the fitted camera, not against an independent truth. The analyst's caveat 1 says this correctly.
- **The end-to-end 3–4 mm and the ~12 mm minimum clearance are mostly not circular.** The fitted fingertip is a point seen in the camera, and it is mapped through the same fitted camera as the plate. Most of the camera error therefore cancels. What is left depends on URDF FK for the move from the scan pose to the trace pose, and on the fingertip definition. That definition is the camera-side edge of the finger (sigma 8 mm), and the unseen far side may be lower, so true clearance could be close to 0–2 mm. This agrees with the analyst's caveat 3 and perturbation claim. I did not re-run the ±2 deg / ±10 mm perturbation test.
- **The cancellation conclusion holds.** Laterally, the CAD camera term (+70, −16) and the CAD tool term (about −45 in x) largely cancel, together with the tilted-hover term. I did not recompute the hover term or the print02 numbers myself. Its share is implied, because the e2e total is small and the camera and tool terms do not cancel by themselves.
- **One wording issue.** "Planned vs true 69.6 mm" compares the CAD-lifted plan with a crack position defined by the fitted camera. The ~70 mm is therefore "CAD camera vs fitted camera", not "CAD vs ground truth". A hand-eye solve on held-out views is the only way to check it absolutely.
