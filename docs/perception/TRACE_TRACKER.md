# Trace tracker: the fingertip against the crack, camera + encoders (shadow mode, 2026-11-17)

Question: during a trace, can the wrist camera measure where the fingertip is relative to the crack well enough, and
often enough, that a camera-in-the-loop correction would make the trace better? This note describes an estimator that
does this offline on recorded trace frames, and replays what a correction would have done.

Code: `src/crackvision/trace_tracker.py` (pure numpy). Evaluation: `tools/trace_tracker_eval.py`. Tests:
`tests/test_trace_tracker.py`. Numbers and figures: `evidence/perception/trace-tracker-2026-11-17/`. The live tracker
built on this (2026-11-18: during the trace, shadow or applied through the runner) is described in **Live tracker
(2026-11-18)** below.

## What it is and what it is not

- It is **shadow mode**: it runs offline on frames already recorded by `smooth_run` (`trace_frames/`). Nothing is fed
  back to the arm. No runner, guard, trajectory or config file was changed. The live pipeline is untouched.
- It measures two numbers per frame: the tip's **signed cross-track offset** from the crack and its **height** above
  the surface. It does not measure the position along the crack (a straight crack does not show it).
- The camera measurement uses the crack only: no fiducials, no hand-eye calibration, no forward kinematics. It works
  on any surface where the crack and the surface beside it are visible.
- The encoders give the part of the tool error that comes from joint tracking, at every instant.
- A small Kalman filter fuses the two: the encoder part is known, the rest (the "bias") is estimated.
- The "closed loop" results are a **replay**: what the error would have been had the reference been shifted by the
  estimate. It assumes the shift itself changes nothing else (see Limits).

## Model and sign conventions

Frames: the camera optical frame for the measurement, `base_link` for the encoder part, the plate frame for the truth.

    n     unit surface normal, pointing to the tool (camera frame: toward the camera; plate frame: +z)
    t     unit crack tangent at the nearest crack point, oriented along the direction of travel
    left  = n x t
    foot  = tip - ((tip - p0) . n) n          (p0 a point of the local surface plane)
    h     = (tip - p0) . n                    height above the surface
    c     = +-|foot - nearest|, with the sign of (foot - nearest) . left
                                              SIGNED cross-track offset (a signed distance): + = tip LEFT of
                                              the crack (looking along the travel, normal up)
    s     arc length along the crack to the nearest point

Past either end of the visible crack, `nearest` is the end point and `c = (foot - end) . left`, the offset from the
end tangent's extension; the distance past the end is the extrapolation gap `g`. The unsigned value is exactly what
`tools/trace_accuracy.py` reports (checked: within 0.06 mm on all 84 registered frames). The direction of travel is
the planned trace's tangent at the reference tool point, rotated into the frame of the computation (it only decides
the sign).

**Crack-only measurement** (`measure_crack_only`). The crack model's accepted mask -> skeleton -> pixel polylines ->
`crack_path3d.lift_band` (each centreline pixel's ray meets a RANSAC plane fitted to the depth in a band beside the
crack). The tip is the fixed point `tool.observed_in_camera_optical_m = (0.0082, 0.0358, 0.1382)` m. For each lifted
piece, the band plane at the piece point nearest the foot gives `p0, n`; the nearest piece wins. Per-frame variance:

| Term | Cross-track | Height |
|---|---|---|
| floor | 0.3 mm | 0.3 mm |
| centreline pixel noise | 1 px x (range / fx) | - |
| plane offset (band-plane rms / sqrt(n_eff), floor 0.05 mm) | moves the crack point along its oblique ray: x \|r.left\| / \|r.n\| | x 1 |
| plane tilt (sigma_n = rms / (window/2) / sqrt(n_eff), floor 5 mrad) | x h (a tilted normal moves the foot sideways) | x lever (foot to plane point) |
| extrapolation past a visible end | g x tangent-direction error + 0.5 kappa g^2 | - |
| branch ambiguity | a second candidate within 4 mm of the best distance: (c2 - c1)^2 x weight | - |

A range-scale error of the D405 (0.5 % of range, assumed) shifts the plane the same way in every frame. It is reported
apart (`sigma_*_systematic`, about 0.6 mm cross-track and 0.9 mm height here) and is not put in the filter's
measurement variance: a filter must not average a common error as if it were noise. No measurement when the crack is
more than 15 mm sideways from the foot or the foot is more than 20 mm past a visible end.

**Encoder part** (`encoder_part`). `d = FK(q_measured) * tip - FK(q_reference) * tip` with the pipeline's chain
(`ArmIK.fk_frame` + the end-effector file's camera frame, as `smooth_run` uses them), `c_joint = d . left`,
`h_joint = d . n` with `left, n` from the planned trace.

**Filter** (`BiasKF`, `run_filter`). Per axis (cross-track, height), independently:

    offset_total(k) = j(k) + b(k)                 j = encoder part (known), b = bias (unknown)
    b(k) = b(k-1) + w,   var(w) = q_per_mm * ds(k) + q_per_s * dt(k)       ds = planned arc travelled (mm)
    z(k) = m(k) - j(k) = b(k) + v,   var(v) = R(k) = var(m(k)) + 0.3^2      (m = camera measurement)
    y = z - b_prior,  S = P_prior + R,  NIS = y^2 / S
    NIS > 6.63 (chi-square, 1 dof, 99 %): rejected; after 3 rejections in a row the 4th re-initialises the axis
    otherwise K = P/S, b += K y, P = (1 - K) P

The bias random-walks with **arc travelled**, not time: calibration and planning errors are a function of where the
tool is on the crack. Defaults `q_per_mm = 0.3 mm^2/mm` (cross-track) and `0.03` (height), from the data (below).
Prior `b = 0 +- 10 mm`.

**Shadow replay** (`shadow_replay`), one axis, `L` = latency in frames:

| Mode | Target correction u(k) | Error after |
|---|---|---|
| bias | -b^(k-L) | true(k) + u(k) (the joint part is still there) |
| bias, encoder part removed | -b^(k-L) | true(k) - j(k) + u(k) (if the control work removed the joint part) |
| total | -(j(k-L) + b^(k-L)) | true(k) + u(k) |
| one-shot | -b^ frozen after 3 frames | true(k) + u(k) (a recalibration at the start, no loop) |

Corridor variant: |u(k) - u(k-1)| <= 2 mm per frame and |u(k)| <= 5 mm. Frames before the first estimate get no
correction.

## Data

| Case | Date | Frames | On the trace | With truth | Planned hover |
|---|---|---|---|---|---|
| spec06 | 2026-11-15 | 46 | 27 (0014-0040) | 26 | 70.2 mm |
| spec07 | 2026-11-15 | 45 | 27 (0013-0039) | 23 | 45.0 mm |

- One frame about every 0.8 s (1.25 frames/s: median spacing 0.80 s in both runs, measured 2026-11-18 from the
  recorded capture times; an earlier version of this note said 2.5 frames/s); on the trace about 4.6 mm of crack
  between frames.
- Truth: `specimen_eval.register_plate` per frame with `tools/trace_accuracy.py`'s acceptance (clean or 3-hole
  poses), the fixed fingertip point in the plate frame, then the signed geometry above against the specimen's true
  main centreline (STL).
- **On the trace** (new rule): the reference tool point `FK(q_ref) * tip` is within 2 mm of the planned hover path
  (`smooth_run.json` trace segment: surface points + hover x normal) and not at its ends. This uses only the
  trajectory. `trace_accuracy.py`'s rule (mode `path` and measured height within 15 mm of the median) keeps spec06
  frames 0000-0003, which are the transit from the scan pose 27-33 mm off the crack (its spec06 "at hover" p95 of
  32.5 mm comes from them) and frames 0013 (descent), 0041-0042 (retract); in spec07 it keeps 0011-0012 (descent)
  and 0040-0041 (retract). The new rule drops exactly these and adds none.
- Model: the run's own `project.specimen.yaml` (crack_filter gate, refine scales 1/2/3, band-plane lift), one frame
  at a time, no burst vote. When the full-frame gate gives no measurement, the same gate is re-run on the
  probabilities inside a 35 mm disc around the foot point predicted from the previous good frame's plane ("ROI
  fallback").

## Results

### 1. Measurement accuracy (crack-only measurement vs truth, frames on the trace)

Model + ROI fallback:

| Case | On trace | With truth | Measured (full frame + ROI) | Cross-track bias / rms / max (mm) | sigma claimed (median) | rms / sigma | Height bias / rms / max (mm) | sigma claimed |
|---|---|---|---|---|---|---|---|---|
| spec06 | 27 | 26 | 27 (24 + 3) | -0.09 / 0.70 / 1.26 | 0.62 | 1.10 | -0.02 / 0.10 / 0.19 | 0.30 |
| spec07 | 27 | 23 | 27 (22 + 5) | -0.18 / 0.60 / 1.19 | 0.54 | 1.11 | 0.06 / 0.12 / 0.26 | 0.30 |
| pooled (49 pairs) | | | | -0.13 / 0.66 / 1.26 | | | 0.02 / 0.11 / 0.26 | |

Variants (`variant_no_roi/`, `variant_truth_mask/`):

| Variant | Measured spec06 / spec07 | Cross-track bias / rms / max, pooled (pairs) | Height bias / rms / max, pooled |
|---|---|---|---|
| model, full-frame gate only (no ROI fallback) | 24 / 22 of 27 | -0.19 / 0.68 / 1.19 (41) | 0.03 / 0.11 / 0.26 |
| truth mask (specimen mask drawn through the registration; geometry only, no model) | 26 / 23 (every registered frame) | +0.35 / 0.63 / 1.40 (49) | 0.04 / 0.12 / 0.27 |

- The cross-track variance is about right (rms / sigma 1.1). The height variance is conservative (the 0.3 mm floor).
- The height agreement is not an independent check: truth and measurement both take the plate surface from the same
  depth image. A range-scale error of the D405 would move both.
- The full-frame gate failed on 8 of 54 frames on the trace, all near the end of the trace: the crack's left end
  runs into the plate edge, merges there with a false detection beyond the edge, and the merged component fails the
  gate (surface rms 7-29 mm, "depth step"); in spec07 a different, distant component was accepted instead and the
  15 mm check refused it. The ROI fallback measured all 8 (errors within the table above). This is a perception
  limit of the full-frame gate on this specimen, not of the geometry.
- The extrapolation term was never used on real frames: the foot point was always in view near the crack (gap 0).

### 2. Decomposition of the true offset (encoder part vs the rest)

Cross-track (mm):

| Case | Frames | True mean / sd / rms | Encoder part mean / sd / rms | Rest (bias) mean / sd / rms | corr(true, encoder) | Variance explained by encoder part |
|---|---|---|---|---|---|---|
| spec06 | 26 | 3.86 / 1.40 / 4.10 | 0.48 / 1.32 / 1.41 | 3.37 / 1.44 / 3.67 | 0.44 | -0.06 |
| spec07 | 23 | 4.07 / 1.55 / 4.36 | 1.65 / 2.25 / 2.80 | 2.42 / 1.99 / 3.14 | 0.50 | -0.65 |
| pooled | 49 | rms 4.22 | rms 2.17 | rms 3.43 | 0.47 | -0.46 |

Height (relative to the planned hover, mm):

| Case | Frames | True mean / sd / rms | Encoder part mean / sd / rms | Rest (bias) mean / sd / rms | corr(true, encoder) | Variance explained by encoder part |
|---|---|---|---|---|---|---|
| spec06 | 26 | -7.21 / 4.18 / 8.33 | -2.44 / 5.02 / 5.58 | -4.77 / 1.18 / 4.91 | 0.98 | 0.92 |
| spec07 | 23 | -4.76 / 4.41 / 6.49 | -0.56 / 5.40 / 5.43 | -4.20 / 1.39 / 4.43 | 0.98 | 0.90 |
| pooled | 49 | rms 7.52 | rms 5.51 | rms 4.69 | 0.98 | 0.91 |

- **Height**: joint tracking explains 90-92 % of the variation along the trace (corr 0.98). What is left is an almost
  constant -4.2 to -4.8 mm (sd 1.2-1.4 mm): the tool runs lower than planned by that much on top of the tracking.
- **Cross-track**: the tool sits on average 3.9-4.1 mm to the LEFT of the crack in both runs. Joint tracking
  accounts for only a small, partly correlated share (variance explained is negative: subtracting it adds variance).
  Most of the cross-track offset is not seen by the encoders.
- Both runs show the same cross-track pattern (`*_timeseries.png`): at the start hold the encoder part and the truth
  agree (about +3 to +5 mm); when the trace starts, the encoder part falls to about 0 within 15 mm of travel while the
  camera sees the tool go to +7.5 to +8 mm; at about 25 mm along it drops to +2, then stays at +2 to +5. Smoothing
  of the crack shape by the planner explains only about +-1 mm of this (checked: an 8-12 mm moving average of the
  true centreline). Two candidate causes, neither verified: motion the motor encoders do not see (backlash or
  compliance after the hold), or the scan-time crack path being wrong near the plate edge (where the full-frame gate
  has trouble, see 1).

### 3. Filter

Process noise from the truth: structure function `D(lag) = mean (b(k+lag) - b(k))^2` of the true bias against the arc
travelled.

| Case | Axis | D (mm^2) at 4.6 / 9.6 / 15 / 21 / 27 / 31 mm | q fit, lags 1-3 (mm^2/mm) | q fit, all lags |
|---|---|---|---|---|
| spec06 | cross-track | 1.69 / 3.81 / 4.62 / 5.02 / 3.92 / 4.04 | 0.28 | 0.064 |
| spec07 | cross-track | 1.98 / 5.56 / 8.13 / 9.35 / 8.28 / 8.00 | 0.60 | 0.20 |
| spec06 | height | 0.06 / 0.14 / 0.25 / 0.42 / 0.64 / 0.86 | 0.018 | 0.030 |
| spec07 | height | 0.08 / 0.16 / 0.33 / 0.53 / 0.86 / 1.09 | 0.025 | 0.039 |

The height bias is a clean random walk (D grows linearly). The cross-track bias changes fast over 1-3 frames and then
saturates at 4-9 mm^2: it is a bounded process with a correlation length of about 15 mm, not a random walk. A
random walk with q = 0.3 mm^2/mm (cross-track; the short-lag slope) and 0.03 (height) is used.

Filter with these settings:

| Case | Axis | NIS mean (used) | Gated / offered | Bias error rms, posterior (after 3 frames) | One-step prediction error rms | Median sigma posterior |
|---|---|---|---|---|---|---|
| spec06 | cross-track | 0.85 | 1 / 27 | 1.05 | 1.68 | 0.62 |
| spec06 | height | 0.27 | 0 / 27 | 0.13 | 0.29 | 0.33 |
| spec07 | cross-track | 0.69 | 1 / 27 | 1.04 | 1.79 | 0.56 |
| spec07 | height | 0.22 | 0 / 27 | 0.12 | 0.28 | 0.33 |

- The one gated frame in each run is the cross-track drop at about 25-33 mm along the trace: the truth agrees with
  the measurement there, so the gate rejected a real change once (the next frame was accepted).
- Height NIS of about 0.25 says the height measurement variance is conservative (its 0.3 mm floor vs 0.1 mm actual).
- Sweep of q (same value on both axes; posterior / one-step prediction error rms in mm, NIS, gated cross-track frames):

| q (mm^2/mm) | spec06 cross-track | spec07 cross-track | spec06 height | spec07 height |
|---|---|---|---|---|
| 0.003 | 1.76 / 1.84 / 1.54 / 8 | 2.16 / 2.38 / 1.60 / 6 | 0.41 / 0.55 / 1.17 | 0.40 / 0.54 / 1.24 |
| 0.01 | 1.38 / 1.56 / 2.00 / 3 | 2.13 / 2.36 / 1.23 / 6 | 0.22 / 0.37 / 0.50 | 0.21 / 0.36 / 0.48 |
| 0.03 | 1.36 / 1.53 / 1.25 / 4 | 2.07 / 2.36 / 0.97 / 5 | 0.13 / 0.29 / 0.27 | 0.12 / 0.28 / 0.22 |
| 0.1 | 1.30 / 1.69 / 1.29 / 2 | 1.23 / 1.69 / 1.14 / 2 | 0.10 / 0.25 / 0.17 | 0.09 / 0.25 / 0.10 |
| 0.3 | 1.05 / 1.68 / 0.85 / 1 | 1.04 / 1.79 / 0.69 / 1 | 0.09 / 0.24 / 0.12 | 0.10 / 0.24 / 0.06 |
| 1.0 | 0.69 / 1.57 / 0.39 / 0 | 0.59 / 1.60 / 0.31 / 0 | 0.10 / 0.24 / 0.09 | 0.10 / 0.24 / 0.03 |
| 3.0 | 0.69 / 1.56 / 0.16 / 0 | 0.59 / 1.58 / 0.11 / 0 | 0.10 / 0.25 / 0.08 | 0.10 / 0.24 / 0.03 |

What matters for a correction is the **one-step prediction error** (the estimate one frame before it is used). For
cross-track it is 1.6-1.8 mm for any q from 0.1 up (and 1.5-2.4 mm below): the bias changes by about 1.3-1.4 mm rms
between two frames (4.6 mm of crack), and no filter setting can predict that from the past. Low q (< 0.1) makes the
filter gate real changes (3-8 frames per run; 2 at q = 0.1, 1 at 0.3). For height the prediction error is 0.24-0.29 mm.

### 4. Shadow closed loop

|error| in mm, median / p95 / max over the frames on the trace with truth (49 frames pooled; per case in the JSON).

| Variant | Cross-track | Height |
|---|---|---|
| Open loop (what happened) | 4.08 / 6.50 / 7.95 | 7.96 / 10.02 / 12.25 |
| Open loop, encoder part removed (if the control work removed joint tracking) | 3.26 / 5.07 / 7.40 | 4.48 / 6.44 / 6.63 |
| One-shot: bias frozen after 3 frames | 3.20 / 6.29 / 8.57 | 2.47 / 9.13 / 9.40 |
| One-shot, encoder part removed | 2.76 / 4.95 / 7.21 | 2.01 / 3.77 / 5.99 |
| L = 1, bias | 1.63 / 4.94 / 7.83 | 4.17 / 9.13 / 9.35 |
| L = 1, bias, corridor | 1.62 / 4.94 / 7.83 | 4.54 / 7.63 / 8.36 |
| L = 1, bias, encoder part removed | 0.98 / 3.53 / 3.76 | 0.27 / 0.60 / 5.99 |
| L = 1, bias, encoder part removed, corridor | 0.84 / 3.38 / 3.76 | 0.36 / 4.44 / 5.99 |
| L = 1, total | 1.01 / 4.17 / 4.86 | 0.25 / 3.64 / 5.02 |
| L = 1, total, corridor | 1.28 / 3.59 / 4.38 | 3.67 / 6.10 / 7.25 |
| L = 2, bias | 1.89 / 5.20 / 8.57 | 3.97 / 8.54 / 9.40 |
| L = 2, bias, encoder part removed | 1.02 / 4.46 / 5.91 | 0.43 / 5.94 / 6.51 |
| L = 2, total | 1.76 / 4.04 / 5.62 | 0.46 / 6.66 / 8.69 |
| L = 2, total, corridor | 1.76 / 3.87 / 4.38 | 3.82 / 7.20 / 9.03 |

Without the ROI fallback (`variant_no_roi/`; a missing measurement holds the last estimate) the pooled L = 1 rows
are: bias 1.86 / 4.94 / 7.83 and total 1.07 / 4.17 / 4.86 (cross-track); bias, encoder part removed 0.29 / 0.74 /
5.99 and total 0.37 / 3.64 / 5.02 (height).

- Height, "L = 1, bias, encoder part removed": the max of 5.99 mm is the first frame of each run (no estimate yet);
  from the third frame on the max is 0.56 mm.
- The corridor (+-5 mm, 2 mm per frame) costs little on cross-track (the corrections reach 6.0-7.6 mm only around
  the +8 mm excursion near the start) but hurts height: the needed height correction is 6-12 mm, beyond it.
- Correcting the bias alone while the joint part stays (rows "bias") helps cross-track (median 4.0 -> 1.7 mm) but
  not height (8.0 -> 4.2 mm median, p95 9.1): there the joint part is the error.
- The one-shot correction (a recalibration from the first 3 frames) does not work for cross-track (4.08 -> 3.20
  median): the cross-track bias at the start is not the bias later (section 2). For height with the encoder part
  removed it gives 2.0 / 3.8 mm against 0.27 / 0.60 for the L = 1 loop: the residual height bias also moves by 1-2 mm
  between the start hold and the trace.

`shadow_closed_loop.png` shows the per-case bars.

### 5. Synthetic check (exact truth)

27-frame sequences along the main crack (arc 25-140 mm), rendered by `synth_d405` with the real gripper pasted in,
camera orientation from a registered real spec07 frame (0019), the fixed fingertip placed at the injected offset above
the true centreline (hover 45 mm). "Encoder part" = a known injected array. Measurement with the true mask (the
specimen's crack mouth minus the gripper; geometry only) and with the model.

| Scenario | Axis | Injected bias mean [range] | Encoder part rms | Recovered (2nd half mean), truth mask / model | Bias error rms after 3 frames, truth mask / model | Measurement error mean / rms, model | Open loop median / p95 | L = 1 bias, encoder part removed: median / p95 (model) |
|---|---|---|---|---|---|---|---|---|
| A constant | cross-track | 3.0 | 0 | 2.82 / 2.48 | 0.32 / 0.62 | -0.42 / 0.65 | 3.00 / 3.00 | 0.46 / 1.22 |
| A constant | height | -5.0 | 0 | -5.02 / -5.01 | 0.04 / 0.03 | -0.02 / 0.05 | 5.00 / 5.00 | 0.03 / 0.08 |
| B slow drift | cross-track | 1.0 [-2, 4] | 0 | 2.22 / 1.94 | 0.42 / 0.65 | -0.42 / 0.62 | 1.54 / 3.70 | 0.74 / 1.48 |
| B slow drift | height | 1.84 [0, 3] | 0 | 2.01 / 2.02 | 0.18 / 0.19 | 0.00 / 0.05 | 1.99 / 2.98 | 0.40 / 0.63 |
| C hand-eye rotation (1.5, -1.0, 0.5 deg) | cross-track | -5.17 [-6.58, -1.61] | 0 | -5.11 / -5.42 | 1.44 / 1.41 | -0.04 / 0.86 | 5.87 / 6.53 | 0.95 / 4.22 |
| C hand-eye rotation | height | 0.30 [-0.05, 0.82] | 0 | 0.02 / 0.03 | 0.05 / 0.05 | -0.03 / 0.07 | 0.21 / 0.81 | 0.07 / 0.15 |
| D fast joint error (known) | cross-track | 2.0 | 2.25 | 1.81 / 1.72 | 0.37 / 0.58 | -0.23 / 1.08 | 2.18 / 5.10 | 0.49 / 1.05 |
| D fast joint error (known) | height | -4.0 | 3.72 | -4.02 / -4.03 | 0.03 / 0.04 | -0.02 / 0.05 | 3.42 / 9.28 | 0.03 / 0.07 |
| E constant + 3 bad frames (+10 / -8 mm) | cross-track | 3.0 | 0 | 2.81 / 2.47 | 0.33 / 0.63 | -0.42 / 0.66 | 3.00 / 3.00 | 0.46 / 1.26 |
| E constant + 3 bad frames | height | -5.0 | 0 | -5.03 / -5.02 | 0.04 / 0.04 | -0.03 / 0.05 | 5.00 / 5.00 | 0.04 / 0.08 |

- All injected offsets are recovered. Height to 0.03-0.2 mm rms; cross-track to 0.3-0.65 mm rms (scenario C apart),
  with a measurement bias of about -0.1 (true mask) to -0.4 mm (model) toward the right on these rendered frames
  (on the real frames: -0.09 / -0.18 mm).
- E: all 3 bad frames were rejected on both axes, with both masks; the estimate did not move.
- C: a fixed rotation error gives a cross-track bias that changes with the crack's local direction (the left vector
  turns with every bend), so it is not constant: the filter follows it one frame late (max error about 4 mm at bends).
- D: with a known 2.3 / 3.7 mm rms fast error, correcting the bias alone leaves that error (median 1.9 / 3.2 mm);
  with it removed the residual is 0.5 / 0.03 mm median. The filter separates the two as designed.

`synthetic_recovery.png` shows each scenario.

## What the numbers mean for a camera-in-the-loop trace

- **The measurement is good enough.** Cross-track 0.6-0.7 mm rms against the plate truth, bias -0.1 to -0.2 mm, on
  every frame on the trace (with the ROI fallback). That is about 6 times smaller than the median offset the traces
  had (4.1 mm). Height agrees with the plate truth to 0.1 mm rms, but that comparison shares the depth image (a
  common range-scale error is invisible).
- **Height is a control problem first.** 91 % of the height variation is joint tracking, which the encoders already
  report at 200 Hz. What is left is -4 to -5 mm that moves by 1-2 mm. With tracking fixed, a slow camera loop on the
  bias (L = 1) would bring the height to 0.27 mm median, 0.60 p95 (0.56 max from the third frame); a one-shot
  measurement only to 2.0 / 3.8 mm. A camera loop alone, without the tracking fix (L = 1, total), gets 0.25 mm median
  but 3.6 mm p95, because the tracking swing changes within one frame at the start of the trace.
- **Cross-track is where the camera adds something the encoders cannot.** About 4 mm of steady left offset and a
  repeatable +8 mm excursion near the start are invisible to the encoders. A loop at L = 1 brings the median from
  4.1 to 1.0-1.6 mm, but the p95 only from 6.5 to 3.6-4.9 mm and the max from 7.9 to 3.8-7.8 mm.
- **What the frame rate (1.25 frames/s) costs.** Between two frames the tool moves 4.6 mm along the crack and the
  cross-track bias changes by about 1.3-1.4 mm rms. That change is the floor: the one-step prediction error is 1.5-1.8 mm for
  any reasonable filter setting, and L = 2 is worse than L = 1 in almost every row (cross-track median 1.63 -> 1.89
  bias-only, 1.01 -> 1.76 total; height p95 0.60 -> 5.94 with the encoder part removed). Faster frames (or a
  slower trace) would lower this floor; the measurement itself is not the limit.
- **Corridor.** Cross-track corrections stay within +-5 mm except near the start (up to 6.0-7.6 mm); +-5 mm with
  2 mm per frame costs little on cross-track (pooled L = 1 total: median 1.01 -> 1.28, p95 4.17 -> 3.59). Height
  needs up to 12 mm unless the joint part is fixed first; with the joint part fixed, the height bias is 4-6 mm,
  still at the edge of a +-5 mm corridor.
- **Judgement.** For height, fix tracking first (control work already identified); the camera then only has to
  confirm the residual. For cross-track, a camera loop is the only way to remove the 4 mm offset seen here, and the
  replay says it would cut the median error by 60-75 % at L = 1 (4.1 -> 1.0-1.6 mm) but the p95 only by 25-45 %.
  It is worth building as a slow outer loop (bias only, corridor-limited, gated), not as a fast loop chasing the
  total. The main obstacle is not the measurement: it is
  the frame rate and latency relative to how fast the offset changes along the crack, plus perception robustness
  (the full-frame gate lost the crack on 8 of 54 frames at the plate edge).

## Limits

- Two real traces, 27 frames each on the crack (49 with truth). One specimen (crack_01), one plate position, the
  same day. The repeatable cross-track pattern may be specific to this plate placement.
- **The fixed fingertip point** (`observed_in_camera_optical_m`, stated uncertainty ~8 mm; the finger's far side can
  be ~10 mm lower) is used by both the truth and the measurement. An error in it moves both the same way and is
  invisible to this evaluation. Everything here is "the point the camera calls the fingertip", not the physical
  contact point.
- The height measurement and the height truth share the depth image; their agreement (0.1 mm) does not test the
  D405's range accuracy. The range-scale term (0.5 %, about 0.9 mm) is assumed, not measured.
- The replay assumes superposition: shifting the reference does not change the tracking error or the bias. Real
  corrections change the joint motion (and so the friction-driven tracking error).
- The encoder part uses the joint state nearest the frame (24-50 ms earlier; about 0.3 mm at trace speed, not
  corrected) and the nominal URDF chain; it does not see backlash or link flex.
- The ROI fallback depends on the previous good frame; the first frame of a run cannot use it.
- The filter treats the two axes as independent and the bias as a random walk; the cross-track data show a bounded
  process (saturating structure function), which a random walk only approximates.
- The synthetic frames reuse one real camera orientation; the depth model has no range-scale error.
- Model inference time per frame was not measured in the final run (probabilities were cached).

## From shadow mode to a real correction (what would be needed, not designed here)

Built on 2026-11-18 on the repo side and, in parallel, on the runner side: see **Live tracker (2026-11-18)** below.

- A runner input for a small, bounded reference offset (cross-track and height) applied on top of the trajectory,
  with its own rate limit, independent of the trajectory file.
- Guard rules for it: a corridor (+-5 mm cross-track; height only upward, or only within the existing hover floor),
  a per-cycle step limit, a freshness timeout (no new estimate -> hold, then decay to zero), and a refusal when the
  filter's sigma is large or recent frames were gated.
- The hover floor rule (`hover_floor_3sigma`) must never be lowered by a camera estimate without a separate review.
- A real-time path for the camera: trace frames to the tracker with timestamps matched to the 200 Hz joint state
  (interpolated, not nearest), and a measured end-to-end latency.
- A faster or cheaper measurement (crop to the ROI, single scale) to raise the frame rate above 1.25 frames/s.
- A crack-gate that does not lose the crack at plate edges (or the ROI tracking used here) in the live chain.
- Logging of every estimate, gate decision and applied offset for replay, and a first run in shadow mode on the arm
  (estimates logged, nothing applied) before any closed-loop run.
- An independent check of the fingertip point (the shared, invisible error above).

## Live tracker (2026-11-18)

The same estimator, fed frame by frame while the runner plays the trace, and (opt-in) a bounded correction sent back to
the runner. Code: `src/crackvision/trace_tracker_live.py`; wiring: `smooth_run --trace-tracker off|shadow|apply`;
replay harness: `tools/trace_tracker_replay.py`; basis check: `tools/trace_correction_basis_check.py`; tests:
`tests/test_trace_tracker_live.py`. The runner half (`~/rebot_setup/demo_move.py --trace-correction
config/robot/trace_correction.yaml`, `~/rebot_setup/trace_correction.py`) was built at the same time by another agent;
this part describes the repo half and the interface as both sides implement it. **Nothing here has run on the arm.**

### What it does, per frame

1. **Arm state at the frame's capture instant**, interpolated linearly between the two published states around it
   (`StateHistory.at`; a thread reads the runner's state file every 20 ms; the runner publishes every 50 ms). Refused
   when the two states are more than 0.25 s apart; after the newest state only if it is at most 0.1 s old. The worker
   waits up to 0.2 s for a state after the frame. The capture instant is the frame's host arrival time (as for the
   recorded `state_skew_ms`); a rendered frame carries the exact state it was rendered from.
2. **Nominal reference**: the planned joints at that instant. With the runner's `--trace-correction` the state carries
   `trace_correction.ref_plan_rad` (the uncorrected reference) and that is used; without a correction applied it is
   `ref_rad`; as a fallback (a correction applied, no planned reference published) it is looked up along the planned
   trace from the commanded tool point (`NominalTrace`, < 0.1 mm in the tests).
3. **On the trace** (reference tool point within 2 mm of the planned hover path, not at its ends), **encoder part**
   `FK(q_measured) - FK(q_nominal)` on (left, normal), **travel direction** in the camera frame: exactly the offline
   evaluation's definitions, with the nominal reference in place of the published one.
4. **Measurement** by stages (`CrackMeasurer`): `roi_first` (default) runs the crack model on a crop around the ROI
   (the 35 mm disc around the foot point predicted from the previous good frame's plane; a fixed 288 x 288 px window
   around it, >= 48 px of context, the same shape every frame), pastes the probabilities into an empty frame, zeroes them outside the disc and runs the same crack_filter
   gate, refine and band-plane lift; when that gives no measurement (or there is no previous plane: the first frame)
   the full frame runs. `full_first` is the offline order (full frame, ROI only as fallback). The ROI and lift code is
   the one implementation; `tools/trace_tracker_eval.py` imports it (its output on spec06/spec07 is unchanged: the
   frame tables and every case statistic are identical to the 2026-11-17 evidence).
5. **Filter** (`trace_tracker.BiasKF`, q 0.3 / 0.03 mm^2/mm, chi-square gate 6.63, re-initialise after 3 rejections)
   on the frames on the trace, the bias being `measurement - encoder part`.
6. **Gates and target** (apply mode only; logged in shadow mode as "what would have been written").
7. **One JSON line per frame** in `<out>/trace_tracker_live.jsonl`: frame, timestamps (capture, arrival, start, state,
   each model call, measurement end, filter end, write, output; latency = output - capture), the interpolated state
   (method, the two state times, weight, joints, applied correction), the nominal reference and how it was found,
   on-trace / arc / encoder part, the measurement with its variance terms and stage, every stage tried (gate result,
   model calls), the filter (prior, posterior, sigma, innovation, NIS, status per axis, measurements used since the last
   re-initialisation), the gate decision (pass, reasons, target, saturation, age) and what was written. A frame that
   fails anywhere gives no estimate and a `why`; nothing is raised into the smooth run. The smooth run's record gets a
   `trace_tracker` summary (counts, stages, latency, last filter state, failures, skipped frames).

**Where it runs: a worker thread in smooth_run, fed by the trace-frame loop** (`TrackerThread`). The loop hands the
frame over (a non-blocking put into a one-frame mailbox; a newer frame replaces a waiting one, which is logged as
skipped) before it writes the PNGs; it never waits for the tracker. Measured: a frame takes the tracker 0.33-0.36 s
(median, ROI stage) and 1.0-1.1 s when the full frame has to run, against a frame every 0.80 s. Inline, the loop's
period would grow to ~1.15 s (and ~1.8 s on full-frame frames), i.e. fewer recorded frames: rejected. A separate
process would need a second copy of the model on the GPU and the frames passed across, for no gain as long as the
thread does not slow the loop; measured below, it costs the loop ~12 ms per frame (1.5 % of its period). The
tracker shares smooth_run's model (one copy on the GPU) under its model lock.

### Modes

| `--trace-tracker` | Trace segment | During the trace | Runner |
|---|---|---|---|
| `off` (default) | unchanged (`tests/test_trace_tracker_live.py` writes spec07's recorded trace segment through the new code: byte-identical apart from the creation time); the record has no `trace_tracker` key; nothing else runs | - | any |
| `shadow` | unchanged | the tracker runs and logs; nothing is written to the chain dir | any (works with today's runner) |
| `apply` | + `trace_correction` basis | gated targets to `<chain>/trace_correction.json` | applies them only with its own `--trace-correction CONFIG`; without it the basis and the file are ignored (simulated: completes exactly as without) |

`--trace-tracker-axes c` (default) corrects cross-track only: the segment's basis then asks for the height corridor
`[0, 0]`, so the runner cannot move the fingertip up or down whatever a command says. `ch` adds height, upward only:
the target is `max(0, -b_h)` (the runner also clamps h >= 0). The hover-floor rule (`hover_floor_3sigma`) is applied
by the planner before any of this and nothing here lowers the fingertip: a camera estimate can only raise it.
`--trace-tracker-max-age-s` (default 1.2 s) is the age gate; the simulation needs 3 s (below). Values above 1.5 s are
refused unless a `--sim-*` option is used (2026-11-18), and so are 0, negative and non-numbers.

**When the trace does not play to its end** (the runner refused the segment, the arm left the chain, the state stopped):
the tracker is stopped WITHOUT waiting (no more writes, the worker and the state poller are daemon threads), so the arm
is sent home at once; it used to wait up to 10 + 1 s for a worker that might still be warming up, holding the arm at the
scan pose. A trace that played to its end still lets the worker finish its last frame (as before).

### The interface as built

**Basis (in the trace segment, apply mode only)**, key `trace_correction`, exactly the keys the runner's strict parser
accepts (`~/rebot_setup/trace_correction.parse_basis`; the test feeds it the block): `schema`
(`crackvision.trace_correction_basis/1`), `units` (`{"c": "mm", "h": "mm", "basis": "rad_per_mm"}`), `joint_names`
(`j1`..`j6`), `t_s` (the segment's point times, same rounding), `basis_c`, `basis_h` (per point, 6 values, rad per mm),
`window_s` (two point times), `limits` (`{"c_mm": [lo, hi], "h_mm": [0, hi]}`), `provenance` (method, ramp, point,
directions, the per-joint offset bound it implies).
- Directions: +c = 1 mm LEFT of the travel (`left = n x t`, t the planned path's tangent, n the plate normal), +h =
  1 mm up along n, for the fingertip point the tracker measures and the planner plans (the camera-frame tip through the
  end-effector file's camera frame; it coincides with the planner's tool tip to 0.001 mm).
- Window: the trace piece (the longest run of points whose tool point lies within 0.5 mm of the planned hover path:
  from the end of the descent to the start of the retract). The basis is exactly 0 at the window's two end points and
  outside; inside it is weighted by a raised cosine over 1.0 s of trajectory time at each end (2 s played at slow 2).
- Limits: the runner config's corridor (c +-5, h 0..5 mm, joint bound 40 mrad), cross-track shrunk if
  `c_max |basis_c|` would pass 90 % of the joint bound, height `[0, 0]` for axes `c` or what the bound leaves for `ch`.
  spec07: c +-5, h `[0, 0]` -> worst joint 22.6 mrad (J3); with `ch`: h `[0, 4.9]` -> 35.9 mrad.

**Command file** `<chain dir>/trace_correction.json`, written atomically (tmp + `os.replace`) after an accepted
estimate: `schema` (`crackvision.trace_correction_cmd/1`), `seq` (1, 2, ... per run), `segment` (the trace segment's
file name), `c_mm`, `h_mm` (TARGETS, absolute), `t_meas_unix_ns` (the frame's capture), `t_write_unix_ns`,
`sigma_c_mm`, `sigma_h_mm`. Target = -(estimated bias), clamped to the gate corridor (c +-5 mm, h 0..6 mm; the runner
then clamps to its own, tighter, corridor). Bias only: the encoder part is not chased.

**Runner side, as built (summary of the runner agent's list)**: `--trace-correction CONFIG` (needs `--chain`); a
segment with a basis is checked over the whole (c, h) box before it plays (offset bound, limits, speeds, floor, guard
rules at the corners, gravity margin: see "The 30 s segment check with the flag" below); the file is polled at <= 20 Hz; c, h follow the target at 4 mm/s; no fresh command for 1.5 s -> hold, 3 s ->
back to 0; target 0 outside the window and on stop / park / guard hold / abort; the state file gets
`trace_correction` {`state`, `c_mm`, `h_mm` applied, targets, `seq`, `age_s`, `offset_rad`, `ref_plan_rad`};
`ref_rad` stays the command sent (corrected).

**Bookkeeping.** The camera sees `m = (FK(q_meas) - FK(q_nominal)) . dir + bias`: the encoder part is taken against
the planned reference, so it contains what the runner applied plus the tracking error, and the filter keeps
estimating the same bias as in shadow mode (unit test: with -3 mm applied and the arm following it, the camera reads
~0 and the bias stays +3.0 mm).

**Gates before a target is written** (`GateParams`): the cross-track measurement of this frame was used by the
filter (not gated, not missing, not a re-initialisation), at least 2 measurements used since the start or the last
re-initialisation, at least 3 consecutive used measurements since the last rejected one (added after the simulated
burst of wrong frames, below), posterior sigma_c <= 1.0 mm (and sigma_h <= 0.6 mm for height; a failing height axis
keeps its last target), capture -> write <= 1.2 s. Chosen from spec06/spec07 (replayed with a runner model: 4 mm/s, hold 1.5 s,
decay 3 s, one-frame lag): the posterior sigma_c of used measurements is 0.56-0.62 mm (median), 0.75-1.03 mm (max);
min-used 1/2/3 and sigma limits 0.8/1.0/1.5 mm change the median |error| by nothing and the p95 by at most 0.1 mm
on these runs, so the gates are set for robustness, not tuned: 2 used measurements (the first one cannot be
chi-square-checked: the prior is 10 mm), sigma 1.0 mm (~1.6x the median), 1.2 s (the ROI stage answers in ~0.4 s,
a full-frame frame in ~1.1 s; at 7 mm/s an older estimate describes the crack 8 mm or more behind the tool).

### Replay: live = offline

`tools/trace_tracker_replay.py` feeds a recorded run through the `LiveTracker` object frame by frame (recorded
timestamps, arrival order, shadow mode) and compares every per-frame quantity with the offline evaluation (its frame
table, the filter re-run exactly as the eval tool does). spec06 / spec07, frames on the trace:

| Replay configuration | What differs from offline | Measurement c / h max diff (mm) | Bias estimate c / h max diff (mm) | Stages / statuses / on-trace flags |
|---|---|---|---|---|
| recorded state, full_first, full-frame ROI, cached probabilities | nothing (the offline configuration) | 0.0005 / 0.0005 | 0.0010 / 0.0007 | identical |
| same, model run on the GPU (float32, not the float16 cache) | probability rounding | 0.051 / 0.011 | 0.005 / 0.007 | identical |
| state interpolated at the capture instant (200 Hz runner CSV), full_first | joint state | 0 | 0.27 / 0.25 (median 0.02-0.04) | spec07 frame 0013 (the first trace point, arc 0.005 mm) falls on the path's end with the interpolated state |
| interpolated, roi_first with the model on a 288 px crop (the live default) | joint state + crop probabilities | 0.49 / 0.09 (median 0.11 / 0.02) | 0.66 / 0.22 (median 0.11 / 0.04); spec06 frame 0022: 3.4 (below) | ROI stage on 40/41 and 39/40 measured frames; spec06 0022 used instead of gated |

- The first row is the proof that the live object computes the offline evaluation: the differences are the offline
  frame table's rounding (3 decimals; 2 for the arc).
- Interpolated vs nearest state: the recorded state is 0.5-53 ms from the frame (median 25-29 ms); at trace speed
  that moves the encoder part by up to 0.34 mm. The interpolated one is the better estimate (the CSV is the runner's
  200 Hz log, put on the wall clock by matching the recorded states: residual median 0.4 ms, max 2-10 ms).
- The crop changes the probabilities a little (other tile positions, less context). Against the plate truth the live
  default measures at least as well: cross-track rms 0.66 / 0.60 mm (offline 0.70 / 0.60), bias -0.04 / -0.23 mm;
  height rms 0.10 / 0.12 mm. It measured every frame the offline run measured (41 / 40).
- spec06 frame 0022 (the real cross-track drop ~25 mm into the trace) has NIS 6.633 offline and 6.629 live against
  the 6.63 gate: gated in one, used in the other, so the two bias estimates differ by 3.4 mm for that frame and agree
  again (0.3 mm) one frame later. A knife-edge gate decision, not a defect; any change in the inputs can flip it.

### Timings (RTX 3090, idle; the crack model with refine scales 1, 2, 3 as in the runs' config)

| What | Time |
|---|---|
| model, full frame 848x480: scale 1 / refine (scales 1, 2, 3, the scale-1 map reused) | 56 ms / +680 ms (= 0.74 s) |
| model, the ROI crop (a fixed 288 x 288 window; the 35 mm disc is 134-181 px across at these ranges): scale 1 + refine | ~0.18 s (median of the replays' model time) |
| gate + lift on the CPU (crack_filter.analyse 70 ms, lift_band 120 ms of which the groove depth, unused here, 55 ms) | ~0.19 s |
| first use of a new input shape (cuDNN benchmark mode autotunes it) | ~1 s, once per shape: hence the fixed crop and a warm-up of both shapes in the worker while the runner checks the segment (3.4-4.3 s) |
| tracker per frame, live default (replay on the GPU: median / p95 / max) | 0.34-0.36 s / 0.98 s / 1.0 s (p95 = the frames that need the full frame) |
| tracker per frame, full_first (the offline order, model on the GPU) | 1.02-1.05 s median |
| latency capture -> estimate (and target) | replay (no camera transfer): 0.28-0.36 s median; live on the D405: not measured, expected ~0.4 s (+ arrival ~0.03-0.05 s + state wait <= 0.05 s); simulation: 1.4-1.5 s median, of which ~1-1.3 s is rendering the frame |

**Frame rate.** The trace-frame loop records a frame every 0.80 s (the 0.4 s sleep, a 1-frame burst after a flush and
two PNG writes): 1.25 frames/s, which the tracker follows with ~0.45 s to spare (ROI stage). The tracker alone could
run at ~2.8 frames/s (0.35 s per frame). Raising its rate without changing what is recorded: give the worker extra
frames that are not recorded, e.g. read one more camera frame in the middle of the 0.4 s sleep and submit it (key
`NNNN.5`, not written); the recorded frames, their timing and the files stay exactly as today. Not built: it needs a
second camera read inside the loop, which should first be measured on the D405 (exposure / USB).

**Does the thread disturb the frame recording?** Measured with the loop's own work on the recorded spec06 / spec07
frames (PNG colour + depth + JSON writes as smooth_run does them, then the 0.4 s sleep; no camera), with and without
the tracker running on the same frames (model on the GPU, warmed up):

| | Loop work per frame, median / p95 / max (ms) | Frames recorded | Tracker: processed / skipped | Tracker per frame, median / p95 / max (ms) |
|---|---|---|---|---|
| spec07, tracker off | 226.6 / 257.3 / 260.9 | 45 | - | - |
| spec07, tracker on | 240.0 / 269.1 / 292.6 | 45 | 43 / 2 | 360 / 983 / 1003 |
| spec06, tracker off | 228.6 / 260.4 / 263.5 | 46 | - | - |
| spec06, tracker on | 239.3 / 276.6 / 285.7 | 46 | 44 / 2 | 343 / 969 / 1008 |

- The thread costs the loop ~11-13 ms per frame (5 %; the GIL during the tracker's CPU part), i.e. ~1.5 % of the
  0.8 s period. Every frame was recorded. The skipped frames (0003 and 0006 in both) were transit frames before the
  trace, measured with the full frame (~1 s) while the bench's loop ran at 0.63 s per frame (it has no camera read);
  at the real 0.8 s fewer will be skipped, and a skipped frame only means that frame gets no estimate.
- In the simulated runs (where the main thread also renders every frame on the CPU) the frame period was 1.66-1.75 s
  with the tracker and 1.59-1.61 s without (17 trace frames either way); the simulated runner's loop gap stayed at
  12-14 ms with and without it (abort at 50 ms).
- Not measured on the arm: the D405 read in the loop (librealsense releases the GIL while waiting; inferred, not
  checked) and the real runner's loop with the orchestrator busy.

### The basis: orientation held, from the Jacobian

`tools/trace_correction_basis_check.py` on spec07's recorded trace (tilt 0) and on the same crack replanned at
`--trace-tilt 30`, both methods (`pose`: `dq = J^-1 [d; 0]`, the gripper keeps its orientation; `position`: minimum-norm
on the position rows, the orientation drifts):

| Trace | Method | Joint offset per mm, c / h (mrad, median-max) | Worst joint, per mm c / h (mrad) | Gripper rotation per mm c / h (mrad) | Condition number of J (median / max) | FK check: max error in the window, \|c\| <= 5, 0 <= h <= 5 (mm) | Outside the window |
|---|---|---|---|---|---|---|---|
| tilt 0 | pose | 5.6-5.9 / 5.0-5.1 | J3 4.5 / J4 4.1 | 0 / 0 | 11.8 / 12.1 | 0.093 | 0 (exactly) |
| tilt 0 | position | 2.9 / 3.7-3.8 | J4 2.3 / J2 3.1 | 2.8 / 1.9 | 11.8 / 12.1 | 0.089 | 0 |
| tilt 30 | pose | 5.8-6.3 / 6.4-6.5 | J2 4.8 / J4 5.2 | 0 / 0 | 13.1 / 14.1 | 0.131 | 0 |
| tilt 30 | position | 4.9-5.3 / 4.6-4.9 | J4 3.7 / J2 4.2 | 2.7 / 2.3 | 13.1 / 14.1 | 0.139 | 0 |

**Chosen: pose (orientation held).** The joint offsets are about twice as large but small (cross-track only, c +-5 mm:
22.6 mrad worst joint at tilt 0, inside the runner's 40 mrad bound), the Jacobian is well conditioned along both traces
(12-14, no singular pose, the damping never matters), and the correction is then a pure translation of the whole
gripper: every body point, the camera housing included, moves by the same <= 5 mm the runner's corner check assumes,
the tool tilt the planner chose stays, and the camera's view of the crack is shifted, not turned. Position-only would
turn the gripper by up to 22 mrad (1.3 deg) at the corner, swinging the camera housing ~3 mm further and turning
the view. The FK check: the fingertip moves by w(t) (c left + h n) to within 0.09 mm (tilt 0) / 0.13 mm (tilt 30) for
every |c| <= 5, h in {0, 2.5, 5} at every point of the window (second order in the offset), and by exactly 0 outside.

### The 30 s segment check with the flag

The runner refuses a segment whose check takes over 30 s (the arm then holds and the smooth run sends it home: safe,
but the trace is lost). With `--trace-correction` the trace segment's check grows by the envelope pre-flight. Measured
with this basis (`tools/control_research/chain_check.py --flags "... --trace-correction ..."`, offline, median of 3;
the simulated runner from the chain directory's file times, seg_NNN.json -> seg_NNN.accepted/refused.json):

| Segment | Without the flag | Flag, basis c only (h [0, 0]) | Flag, basis c + h (h [0, 4.9]) |
|---|---|---|---|
| spec07 recorded trace, slow 2, offline | 14.5-15.5 s | 16.8 s (envelope 2.0 s) | 16.9 s (envelope 2.3 s) |
| smooth-sim (rendered plate, its own 133 mm trace), slow 1, simulated runner | 13.3-13.5 s | 20.3-21.5 s (envelope 7.1 s) | - |
| smooth-sim, slow 2 (39.6 s played), simulated runner (runner 2026-11-18.1) | 27.3 s | **> 30 s: refused, 2 of 2** | - |
| spec07 real, slow 2, on the arm (2026-11-15) | 20.0 s | not run | not run |

- In the simulated runner the envelope costs 3-4x what it costs offline (the check shares the CPU with the 200 Hz
  fake loop and yields the GIL in its loops); on the arm the nominal check was 1.0-1.3x the offline one. The runner
  agent's estimate for spec07 on the arm with the flag is ~23 s; that is inferred, not measured.
- **So the closed loop at the real slow factor could not be simulated end to end**: at slow 2 the simulated runner
  refuses the trace (the refusal path worked: the arm went home, the run ended with the refusal as its reason). The
  closed-loop table below is at slow 1.
- The rows with the flag were measured with runner 2026-11-18.1, which evaluated four corners with cross-track only
  ([-5, 0], [-5, 0], [5, 0], [5, 0]; two duplicates). Since runner 2026-11-18.2 it evaluates the distinct corners only
  (2 with cross-track only; `accepted.json` "trace_correction.sampled.corners" lists them), so the envelope part of
  these numbers is about halved for `axes c`; not re-measured here.
- Before an applied run on the arm: time the trace segment offline with the flag (`chain_check.py`) and keep a trace
  whose check stays well inside 30 s on the arm (spec07: 20 s without the flag).

### Closed loop in simulation (2026-11-18)

`scripts/crack_pipeline.sh smooth-sim` with the rendered plate at the spec07 spot (`SIM_SPECIMEN="0.29 0.0 90"`, crack
left-right), `SMOOTH_ARGS="--hover-m 0.04 --hover-sigma-k 2 ..."`, slow 1, the simulated runner with today's
feed-forward and, for "apply", `--trace-correction config/robot/trace_correction.yaml` (c +-5 mm, h 0..5, 4 mm/s,
hold 1.5 s, decay 3 s, 40 mrad). A **known calibration error**: `--sim-specimen-shift 4 0 0` (simulation only) renders
the plate 4 mm further from the arm (+x) from the trace on, after the scan and the plan were made from the unshifted
one; the truth per frame is exact (the rendered plate pose and the state each frame was rendered from, both in the
tracker's log; `tools/trace_tracker_replay.py --live-only --sim-truth`). Frames on the trace: 9-10 per run (a frame
every ~1.7 s: rendering takes ~1-1.3 s). "Residual" = true offset minus the joint tracking error (FK(measured) -
FK(commanded)): what a bias-only loop can remove; the simulated motors' J2 lag puts another 3-8 mm of tracking error
into cross-track here (the crack runs across the arm's reach), which the correction leaves alone by design.

| Run | Injected | Targets written | Applied by the runner | Residual, open (frames before the first applied correction) | Residual, closed phase: median / p95 / max (mm) | Bias estimate vs truth: median / p95 (mm) | Runner |
|---|---|---|---|---|---|---|---|
| shadow, no shift (two runs) | 0 | 0 (shadow) | - | 0.91 / 1.27 / 1.32 and 1.05 / 1.46 / 1.48 (the sim's own plan error, mean -0.9) | - | 0.41-0.44 / 1.07-1.44 | completed |
| shadow | 4 mm | 0 (shadow) | - | 2.95 / 3.53 / 3.63 (mean +2.68) | - | 0.38 / 1.55 | completed |
| apply (final code) | 4 mm | 8 | down to -3.55 mm | 2.93 median (frames 5-7) | **0.78 / 1.22 / 1.29** (from frame 8, ~38 mm into the trace) | 0.58 / 1.48 | completed, 8 commands accepted, 0 refused |
| apply (first build: varying crop, no after-rejection gate) | 4 mm | 8 | -3.46 .. -4.04 mm | 3.05 median | 0.54 / 2.14 / 2.53 | 0.67 / 1.13 | completed, 8 accepted, 0 refused |
| apply, runner without `--trace-correction` | 4 mm | 6 | nothing (basis and file ignored) | 2.92 / 3.34 / 3.40 (= shadow) | - | 0.39 / 1.67 | completed (segment with the basis accepted as any other) |
| apply, tracker stops after frame 9 | 4 mm | 2 | -2.90, held 1.5 s, back to 0 from 3.0 s | - | (only 3 frames on the trace measured) | 0.61 / 1.27 | runner states fresh -> hold (age 1.50 s) -> decay (age 3.00 s) -> 0, inside the window |
| apply, 9 mm (beyond the corridor) | 9 mm | 7 | saturates at -5.000 mm | 7.86 median | 3.31 / 4.47 / 4.83 (= the 9 mm minus the 5 mm corridor, as it must) | 0.47 / 3.34 | completed, no fault; joint offsets <= 22.9 mrad |
| apply, 3 wrong frames (-8 mm, frames 9-11), gates as first built | 4 mm | 7 | -3.98 .. **+2.27 mm** | 2.88 median | 1.60 / 3.57 / 4.22 | 0.74 / 4.82 | completed |
| same, with the after-rejection gate (final) | 4 mm | 5 | -4.30 .. 0 mm | 2.93 median | 1.64 / 2.53 / 2.58 | 0.84 / 5.64 (the 3 wrong frames) | completed; held, then decayed during the burst |

- **Signs and the basis, end to end**: the applied correction the runner reports in its state (`c_mm`) and the one
  recovered from its commanded joints (FK(ref_rad) - FK(ref_plan_rad), on `left`) agree to 0.005 mm on the window's
  plateau; the commanded -3.5 to -4.0 mm moved the true offset by the same amount in the right direction.
- **Settling**: the first target is written at the second used frame (min 2), the runner reaches it at 4 mm/s; the
  residual fell from ~2.9 mm to 0.78 mm median (max 1.29) from frame 8 on (~38 mm into the trace at the simulation's
  15 mm per frame). On the arm (4.6 mm per frame, ~0.4 s latency instead of ~1.5 s) the same two frames are ~10 mm
  of trace (inferred, not run). No oscillation: the residual moves about zero within +-1.3 mm as the plate's own bias
  changes along the crack (two sign changes beyond 0.5 mm in 7 frames), with no growing swing.
- One frame in the 4 mm run (0011, at the crack's side branch ~85 mm along) measured the branch instead of the main
  crack (-3.7 vs +4.4 mm): its branch-ambiguity variance (7.3 mm sigma) let the filter move only 0.7 mm and the sigma
  gate kept it from being written. The same spot gave 2-3 mm measurement errors in the shadow runs.
- Height is not judged here (simulated J2 sag: the fingertip rides 19-25 mm high); `axes c` sent h `[0, 0]` and the
  runner applied h = 0 throughout.
- The simulated runner's loop: max gap 12-14 ms in every run (with and without the tracker, with and without the
  correction); its J2 tracking error 91-95 mrad in every run (the simulation's rest-pose gravity load, unchanged by
  the correction, which moved J2 by at most 18 mrad).
- **The burst of wrong frames** (`--sim-glitch-frames 9 11 -8`: three consecutive frames rendered with the plate 8 mm
  off, the truth keeping the real plate). As first built, the first wrong frame was rejected (NIS 11), but the
  rejection lets the prior grow by q x travel (here 4.5 mm^2 per frame: the simulation moves 15 mm between frames, the
  arm 4.6 mm), so the second passed the chi-square gate (NIS 3.9) and moved the bias estimate by 5.7 mm; the third
  was then consistent with it and a WRONG target (+2.27 mm instead of about -3.4) was written and applied up to
  +1.6 mm until the next good frame. Hence the gate **min_used_after_reject = 3** (3 consecutive used measurements
  after any rejected one before a target is written). On spec06/spec07 (runner model as above) it changes the median
  |error| from 1.41 to 1.64 mm (spec06) and from 1.65 to 1.57 mm (spec07), p95 and max unchanged. Rerun: frames 10-11
  were used by the filter but not written, the runner held its last target and, with no command for 3 s (3 frames
  of the slow simulation), returned to 0; writing resumed at frame 13 with the right sign. A burst of consistent
  wrong frames is indistinguishable from a real jump for the filter; the gate turns it into a pause of the
  correction, and the corridor and the 4 mm/s rate bound what a longer one could do.


### Limits

- **Not run on the arm.** Everything above is replay of recorded runs, simulation, or unit tests.
- The runner's segment check with the flag: in the simulation at slow 2 the trace is refused (> 30 s); on the arm the
  margin is unknown (above).
- The simulated runner and camera: rendered frames take ~1-1.3 s, so the simulated loop is ~3x slower than the real
  one and needs `--trace-tracker-max-age-s 3`; the simulated motors lag far more than the arm (J2 sag), and in this
  plate placement (crack left-right) that lag is mostly cross-track: the encoder part was 3-8 mm in the simulation
  against 0.5-1.7 mm (mean) on the arm. The simulation checks the mechanics (bookkeeping, signs, gates, runner
  interaction, faults), not the gain.
- The capture instant of a D405 frame is its host arrival time (the offline evaluation's convention); see "Frame time"
  below: logged, measurable on the first shadow run, a fixed offset can be set; not corrected by default.
- Bias only: the correction does not remove the joint tracking error (that is the control work's job), and a fast
  cross-track change (the +8 mm excursion at the start of spec06/07) is followed one frame and the 4 mm/s rate limit
  late.
- Everything in "Limits" above (two real traces, one specimen, the fixed fingertip point, the shared depth image for
  height) holds for the live tracker too.

### Frame time (2026-11-18 audit)

A live D405 frame is stamped with its HOST ARRIVAL time (`d405_live.py`: after the USB transfer and the depth-to-colour
alignment; `smooth_run.capture_during_trace` turns it into wall time and hands it to the tracker as the capture
instant). The exposure was earlier: about one frame period (33 ms at 30 fps) plus transfer and alignment, i.e. an
estimated 30-70 ms, never measured on this arm. The tracker takes the arm state at the stamp, so with the arm moving at
trace speed (7-10 mm/s played) the encoder part is taken 0.2-0.7 mm further along the trace than the frame shows, and a
fraction of that across. The simulation cannot show it: a rendered frame carries the exact render time
(`render_state_wall_ns`). Nothing in how frames are captured or recorded was changed. What exists:

- **Logged** (additive): every live frame's `frame_extra.device_clock` in `trace_tracker_live.jsonl` holds the camera's
  own timestamps and their clock domain (`color_s`, `color_domain`, `depth_s`, `depth_domain`, `color_frame_number`)
  next to `host_wall_ns` (the arrival stamp); when the domain is host time (`global_time` / `system_time`)
  `host_minus_color_ms` is the measured lag. Reading them is wrapped: a frame without readable timestamps is logged
  without them and is otherwise untouched. **The first shadow run on the arm measures the lag**:
  `grep -o '"host_minus_color_ms": [0-9.]*' data/crack_trace/<case>_smooth/trace_tracker_live.jsonl`. With the
  `hardware_clock` domain there is no host-time lag in the log (only frame-to-frame spacing).
- **A fixed offset** (default 0 = the stamp as is, exactly as before): `smooth_run --trace-tracker-latency-ms MS`
  (0-200) makes the tracker take each frame as exposed MS before its stamp: the arm state, the age gate and the
  measurement time of a written target use stamp - MS; the log then has `t.capture_offset_ms` and `t.capture_used_ns`.
- **A sweep on a recorded run**: `tools/trace_tracker_replay.py --latency-ms 0 30 50 70 ...` replays the frames once
  per value (states interpolated from the runner CSV; with `--state-source recorded` the offset changes only the age)
  and prints per value the spread of the measurement minus the encoder part on the trace (what the filter sees as
  bias). A wrong latency puts the encoder part at the wrong instant and shows up as extra spread while the arm moves.
  It is a weak signal: on spec07 (0 / 30 / 50 / 70 / 100 ms) the spread was 1.64 / 1.66 / 1.68 / 1.75 / 1.75 mm and
  the final bias 3.57 / 3.53 / 3.53 / 3.54 / 3.52 mm, i.e. the measurement noise hides a 30-70 ms lag at 7 mm/s. Read
  the lag from `host_minus_color_ms`; use the sweep to see what a given offset would change. Real runs only.
- Limit: the offset is one number per run; jitter in the transfer (USB load) is not modelled.

### The plate plane of a nearly straight crack (2026-11-18 audit)

`crack_trace.plan_trace(flat=True)` fits the plate's plane through the crack's own points and used the depth-surface
normals only for its sign; `PlannedTrace.from_smooth_run` repeated the fit. For a nearly straight crack the points have
almost no spread across their line, so depth scatter tilts that fit about the crack's axis: in 12 synthetic 100 mm
cracks (0.5-2 mm wiggle, 0.2 mm sideways / 0.3 mm depth scatter) the normal of the 10 that planned tilted 0.5-23 deg
and the planned fingertip went up to 20 mm sideways and 4 mm low; 2 were refused. Now, when BOTH gates hold, the plane's normal is
the mean depth-surface normal of the segment's waypoints (its offset still from the crack points), one warning line is
logged (`nearly straight crack ...`), and only then the segment record carries `plane_normal` (the normal used, full
precision) and `plane_fallback` (the two ratios, the fit's normal, the angle); `PlannedTrace` reads `plane_normal`
when present, so the tracker and the planner use the same plane. Without the fallback the record is byte for byte as
before.

| Gate (singular values s1 >= s2 >= s3 of the centred points) | Threshold | Recorded data | Synthetic cracks |
|---|---|---|---|
| s2/s1: spread across / along (thin crack) | < 0.075 | every REAL segment >= 0.0894 (print02 main) | <= 0.064 |
| s3/s2: out-of-plane scatter / spread across; the fit can tilt by ~atan(s3/s2), i.e. h * s3/s2 sideways at hover h (0.9 mm at 45 mm) | > 0.02 | rendered smoothsim / demo segments thinner than 0.075: <= 0.0022 | >= 0.186 |

Both thresholds lie near the geometric middle of the gap between the recorded and the synthetic values. No recorded
segment (12 real, 48 rendered, every component and branch of the 45 `data/paths3d` documents) passes both: re-planning
every one of them with git HEAD's planner and the new one (smooth-run call with and without the scan pose, plan CLI,
`--all-paths`; 472 calls) gives bit-identical `t`, `q` and plan, and the new planner never took the fallback; `tests/test_crack_trace.py` keeps that true for the stored files.
Real segments (s2/s1, s3/s2, angle between the crack-only fit and the mean depth normal): print02 main 0.089 / 0.032 /
5.2 deg; spec03 main 0.090 / 0.033 / 0.2 deg; spec04 main 0.092 / 0.020 / 1.0 deg (component 1: 0.145 / 0.412 / 2.9
deg); spec06 main 0.093 / 0.036 / 0.7 deg; spec07 main 0.092 / 0.024 / 0.9 deg; branches 0.094-0.40 / 0.008-0.062 /
0.4-3.8 deg. On the 28 synthetic cracks (the 12 above + 16 with 0-3 mm wiggle) the new plan keeps the planned fingertip
within 0.03 mm (median) / 0.46 mm (max) of the true crack sideways and within 0.1 mm of the hover height (before: up
to 19.5 mm sideways, 4.1 mm low), and plans the 10 of them the old fit refused.

### Order for the arm

1. **Shadow first** (`--trace-tracker shadow`, today's runner, nothing applied). It costs nothing and risks nothing
   (it only reads; see `docs/LAB_SESSION_2026-11-18.md`).
2. **Compare** what it logged with an offline re-run of the same frames:
   `./env.sh python tools/trace_tracker_replay.py --case <case> --live-log data/crack_trace/<case>_smooth/trace_tracker_live.jsonl --out /tmp/replay_<case>`
   Expect: the same frames measured, except frames the live tracker skipped (the replay processes every frame; a few
   skips are normal: the bench above skipped 2 transit frames per run, frames before the trace that needed the full
   frame; the live log lists them as `skipped: the tracker was still busy`, and a skipped frame on the trace only means
   that frame got no live estimate), stages may differ only on those frames, measurement differences ~0 (the same
   probabilities: the replay uses the same ROI-crop path and the model is deterministic), bias differences of a few
   tenths of a mm (the live tracker interpolated 50 ms states, the replay the 200 Hz CSV), latency median ~0.4 s. Then
   the offline evaluation (`trace_tracker_eval.py --cases <case> --no-synthetic --out /tmp/trace_<case>`) for the
   truth.
3. **Only then apply, cross-track only** (`--trace-tracker apply`, axes `c`, with the runner's `--trace-correction
   config/robot/trace_correction.yaml` in `DEMO_EXTRA`, which replaces the default, so repeat `--gains j2=100/4,j3=80/4
   --gravity-model config/robot/gravity_model.yaml`), after timing the trace segment's check offline with the flag
   (above), on a crack and plate placement that a shadow run has already measured; watch
   the runner's `trace correction:` lines and its `<run>.tc.csv`. Height (`--trace-tracker-axes ch`) only after the
   control work has reduced the tracking error and a cross-track run has worked, and never as a way around the
   hover-floor rule.

### Commands

    # replay = offline (no GPU: the cached probabilities of the 2026-11-17 run)
    ./env.sh python tools/trace_tracker_replay.py --case spec07 --state-source recorded --stages full_first \
        --roi-source full --cache <cache dir> --out /tmp/replay_spec07
    # the live configuration on a recorded run (GPU; interpolated states from the runner CSV)
    ./env.sh python tools/trace_tracker_replay.py --case spec07 --out /tmp/replay_spec07_live
    # after a real shadow run: live log vs re-run (prints the runner CSV it uses: the newest traj_<case>_first_*.csv in
    # runs/ or runs_sim/ of $REBOT_RUNNER (~/rebot_setup); never its .aux.csv / .tc.csv side file; --runner-csv FILE or
    # --runner-dir DIR to choose; a <run>.tc.csv next to it is read for the planned reference of an apply run)
    ./env.sh python tools/trace_tracker_replay.py --case tr18_ff0 \
        --live-log data/crack_trace/tr18_ff0_smooth/trace_tracker_live.jsonl --out /tmp/replay_tr18_ff0
    # the camera latency on a real run (sweep; see "Frame time")
    ./env.sh python tools/trace_tracker_replay.py --case tr18_ff0 --latency-ms 0 30 50 70 --no-offline --out /tmp/lat_tr18_ff0
    # a simulated run's closed-loop table (exact truth from the rendered plate)
    ./env.sh python tools/trace_tracker_replay.py --case <smoothsim case> --live-only --sim-truth --no-offline \
        --live-log data/crack_trace/<smoothsim case>_smooth/trace_tracker_live.jsonl --out /tmp/sim_check
    # the basis on spec07 (tilt 0 and 30)
    ./env.sh python tools/trace_correction_basis_check.py
    # the runner's check of a trace segment that carries a basis, offline, with the flag (runner's interpreter)
    R=$PWD/config/robot; ~/miniconda3/envs/rebot/bin/python tools/control_research/chain_check.py \
        --first <case>_smooth/seg_003.json <case>_smooth/seg_004.json --slow 2 --repeat 3 \
        --flags "--gains j2=100/4,j3=80/4 --gravity-model $R/gravity_model.yaml --trace-correction $R/trace_correction.yaml"
    ./env.sh python -m pytest tests/test_trace_tracker_live.py -q -p no:cacheprovider

## Evaluating a new run

A new trace recording (`data/crack_trace/<case>_smooth/` with `trace_frames/`, e.g. `spec08`) is evaluated on its own and
then compared with the 2026-11-15 runs (spec06, spec07). Neither command touches the 2026-11-17 results: `--cases`
requires its own `--out`.

    ./env.sh python tools/trace_tracker_eval.py --cases spec08 --no-synthetic --out /tmp/trace_spec08
    ./env.sh python tools/trace_tracker_compare.py \
        --a baseline=evidence/perception/trace-tracker-2026-11-17/trace_tracker_eval.json:spec06,spec07 \
        --b new=/tmp/trace_spec08/trace_tracker_eval.json:spec08 --out /tmp/trace_compare

The eval step runs the crack model on the GPU (check `nvidia-smi` first); add `--cache <dir>` to reuse model
probabilities. A case with no frame on the trace (a refused or aborted trace) is skipped with a `WARNING ... skipped`
line and listed under `skipped_cases` in the JSON; the other cases are still evaluated and written (exit 1 only when
every case was skipped). Without `--no-synthetic` the synthetic part takes its camera pose from a registered on-trace
frame of an evaluated case and is skipped with a warning when there is none. The compare step needs no GPU: it reads the eval JSON and the `<case>_frames.json` next to it, pools the
cases of a group frame by frame and prints one table per axis (cross-track, height): frames on the trace and with truth;
true offset mean, sd, rms, median |.|, p95 |.|; encoder part rms; rest (bias) mean and sd; share of variance explained
by the encoder part; measurement rms vs truth. Units and signs as above (mm, positive cross-track = fingertip left of the
crack). Height is relative to each case's planned hover. The numbers are descriptive: with one or two runs per group,
read them together with the frame counts, no significance is implied. `--a/--b` may be repeated or extended with
`--c/--d`; output goes to `trace_tracker_compare.md` and `.json` in `--out`.

## Reproduce

    ./env.sh python tools/trace_tracker_eval.py --synthetic-model --cache /tmp/trace_tracker_cache
    ./env.sh python tools/trace_tracker_eval.py --no-synthetic --no-roi --out <dir>        # full-frame gate only
    ./env.sh python tools/trace_tracker_eval.py --no-synthetic --truth-mask --out <dir>    # geometry only, no model
    ./env.sh python -m pytest tests/test_trace_tracker.py -q -p no:cacheprovider
