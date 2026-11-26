# Trace tracker, shadow mode (2026-11-17)

Offline evaluation of `src/crackvision/trace_tracker.py` on the recorded trace frames of the two real 2026-11-15
traces (spec06, spec07) and on rendered trace-like sequences. Nothing was sent to the arm; no camera or motor bus was
opened. `data/crack_trace/` was only read. Write-up: `docs/perception/TRACE_TRACKER.md`.

## What was run

```
# main result (model on the GPU, ROI fallback on, synthetic check with the truth mask and with the model)
./env.sh python tools/trace_tracker_eval.py --synthetic-model --cache <scratch dir>

# variants (no synthetic)
./env.sh python tools/trace_tracker_eval.py --no-synthetic --no-roi --cache <scratch dir> --out evidence/perception/trace-tracker-2026-11-17/variant_no_roi
./env.sh python tools/trace_tracker_eval.py --no-synthetic --truth-mask --out evidence/perception/trace-tracker-2026-11-17/variant_truth_mask
```

- Cases: every `data/crack_trace/spec*_smooth` with `trace_frames/` = spec06 (46 frames) and spec07 (45 frames). The
  `smoothsim_*` runs are rendered, not real, and were not used.
- Config per case: the run's own `<case>_smooth/project.specimen.yaml` (crack_filter gate, refine scales 1/2/3,
  band-plane lift). End-effector: the file in force, `config/robot/end_effector.handeye_20261115.yaml`;
  fingertip in the camera `[0.0082, 0.0358, 0.1382]` m.
- Model: `LivePredictor` on the RTX 3090 (GPU was idle when checked), single frames (no burst vote). The
  probabilities were cached outside the repo (not in this folder).
- "On the trace" = the reference tool point within 2 mm of the planned hover path and not at its ends (27 frames in
  each case: spec06 0014-0040, spec07 0013-0039).

## Files

| File | What |
|---|---|
| `trace_tracker_eval.json` | everything: per case measurement accuracy, decomposition, process-noise fit, filter + q sweep, shadow replays; pooled; synthetic recovery |
| `spec06_frames.json`, `spec07_frames.json` | per frame: on-trace flag, truth (signed), measurement + variance terms, encoder part, which stage measured |
| `spec06_timeseries.png`, `spec07_timeseries.png` | truth / measurement ±1σ / filter estimate ±1σ / encoder part along the trace |
| `shadow_closed_loop.png` | median and p95 \|error\|, open loop vs shadow replays |
| `synthetic_recovery.png` | injected vs recovered bias, five scenarios |
| `variant_no_roi/` | the same without the ROI fallback (full-frame crack gate only) |
| `variant_truth_mask/` | the specimen mask drawn through the registration instead of the model: tests the geometry only |
