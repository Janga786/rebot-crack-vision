# What the 2026-11-11 real runs say about the arm and the camera (log analysis, 2026-11-12)

Read-only analysis of the runner CSVs (`~/rebot_setup/runs/traj_*_20261111T*.csv`, 200 Hz) and the orchestrator
records of print02 (search / scan / trace) and spec01-04 (smooth runs). Nothing was run on the arm or the camera.
Scripts: `scripts/m1.py` … `m11.py` (run with `./env.sh python`); raw outputs in `out/`; per-segment tracking table
`out/seg_table.md`. **[V]** = computed from the logs/images, **[I]** = inference.

**All seven 11-11 runs used the stock feed-forward** (`gravity_model: null` in every run json), slow 2, gains
override j2=100/4, j3=80/4. The refit `config/robot/gravity_model.yaml` was fitted on these same runs, so scoring it
on them is in-sample; the previous model (fb48a5b) was scored too.

## 1. Tracking [V]

- Max |ref - pos| on J2: search 91.0, scan 64.8, print02 trace 60.5, spec01 47.5, spec02 61.0, spec03 75.0,
  spec04 74.4 mrad (abort at 100). J3 ≤ 22 mrad except 40.5 on the search approach; J4 ≤ 20 except 35.7 there.
- **The error at rest depends on the direction of approach (static friction):** at the smooth-run stops J2 rests
  30-35 mrad off when it came down to the stop and 59.5-59.9 mrad off when it came up (stop 1); the model predicts
  42-47 there, the middle of that band.
- Fit over 36 rest poses, err - prediction = bias + band · sign(approach): J2 bias +1.1 mrad (0.11 N m), half band
  16.5 mrad (1.65 N m) (previous model: bias -2.7); J3 bias +4.4, half band 9.4 (previous +9.2); J4 bias +1.5, no
  band (previous +4.9). **The refit gravity is good where the arm went; what is left is friction**, which no gravity
  model removes.
- Worst places: J2 at full reach approached upward, 83.6 measured against 55.9 predicted (q2 -1.6); J3 at search
  stop 0, -36.9 against -10.5; the fold (resting on its stop, outside the model's validity).

## 2. Settling [V]

- In all 36 rests every joint was within 3 mrad of its final value and slower than 0.05 rad/s between 0.67 s
  before and 0.195 s after the reference stopped (median 0.40 s before): at slow 2 the joints stick before the
  reference arrives. After the stop only J4 creeps, by up to 3.8 mrad ([I] its 0.5 N m Coulomb feed-forward).
- No oscillation with kd 4: 0-1 encoder step (0.38 mrad) peak-to-peak at rest, torque ripple 0.04-0.48 N m with no
  spectral peak. ([I] vibration on the link side of the gearboxes is invisible to the encoders.)

## 3. Control loop [V]

- Runs without a chain: median 5.000 ms, p99 5.1-5.4 ms, max 13-17 ms.
- Chain runs: the long gaps fall in the holds, while the runner checks the next segment in its background thread:
  spec03 15 % of hold cycles above 10 ms, max 27.8 ms; spec04 (viewer on) max 40.6 ms at t 62.8 s while the trace
  segment was checked (stall abort 50 ms). Holds with nothing to check: max 5-9 ms, even with the orchestrator
  running the model. [I, strong] the runner's own check thread holds the GIL; runner 2026-11-11.2 hands it over
  (not yet run on the arm).
- The scan captures happened 1.0-1.4 s into the hold, before the check started, so they never met the jitter.

## 4. Camera [V]

- USB 3.2, connected first time, no dropouts in any record; firmware 5.15.1.55; 848x480 at 30 fps; depth unit 0.1 mm.
- Frame/state skew: print02 +0.2 ms, spec02 -132 ms, spec03 +42.7 ms, spec04 -13.1 ms. The arm was still in all
  four, so the spec02 refusal was a false alarm.
- Exposure is not saved for stop/scan frames. The plate's median brightness swings 92-233 between stops; print02
  stop 5 has 40.6 % of plate pixels saturated. The operator's legs and the floor are in view at sweep stops.
- Depth on the plate: valid 0.957-0.996 over the plate, 1.000 inside it. Plate-top flatness in one frame: 0.43-0.58
  mm at 23-25 cm, 0.27-0.29 mm at 19.5 cm, 0.19 mm at 14.5 cm, about 8 mm/m² · z², ~1.5x the pipeline's noise model
  (5.46); the error is smooth bumps, not pixel noise (the pixel-scale part is 0.04-0.09 mm).
- "Looking down" views were really 19-23° oblique; ~2° of that and an 8-13 mm drop of the camera came from J2 sag.
- **The groove in the camera's own depth:** at 20 cm the depth under the crack reads median 0.9 mm, p90 2.2-2.3 mm,
  max 4.7 mm below the plate top. The groove is 2.1-11.7 mm deep: **the matcher fills in all but roughly 20-40 %**.
- The fingertip (9-11 cm away) fills the bottom centre of every frame, about x 390-515, y 394-480; the fitted
  fingertip point is at about pixel (446, 361).

## 5. Risks [V unless marked]

- J2: 91.0 mrad moving (search) against the 100 mrad abort; 83.6 mrad at rest after an upward approach.
- **Fingertip clearance on the spec03/04 traces:** with the fitted end-effector and the measured joints, the
  fingertip came within about 10 mm of the plate top (24.8-25.0 mm above the table), where the CAD-based plan meant
  58 mm; sag explains ~18 mm of that. The measured gripper_link got down to 33.8-37.3 mm, under the 40 mm floor then
  in force: the guard checks commands, not measured positions. (Depends on the fit, 8 mm uncertainty.)
- Feed-forward: J3 logged 9.04 of its 10 N m cap. With the model on these paths J2 would need 6.3-8.7 N m and J3/J4
  would be trimmed at 9.95/2.45 N m; nothing would be refused.
- Peak torques J2 11.5, J3 11.7, J4 2.5 N m, inside the aborts. J4 holds ~2 N m for long stretches; heating unknown
  ([I], temperature is not logged).
- J1 offset 0.00591 rad, the same in every run since 10-30; J1 rest error up to ±9 mrad (±3 mm at 0.3 m).

## 6. What was done with it (2026-11-12, same night)

- **Clearance** (§5): the next smooth run plans with the fitted fingertip (so the 5 cm offset that made the 11-11
  margin thin is in the plan), the guard floor is 0.07, and the gravity model is on by default. Checked on the
  simulated run at x 0.25: lowest tool tip 61.8 mm above the surface (at the scan pose, the fingertip 13.8 cm along
  the camera's view), the trace at the planned 87 mm; with J2 30 + J3 15 mrad of sag 51 / 76 mm.
- **Reach**: with the gravity model on, the runner's 0.05 rad sag-box check puts J2 over its 10 N m cap once a
  crack point is ~0.30 m from the J1 axis. `smooth_run` now runs the same check before sending the trace
  (`gravity_model.worst_ff_gravity`) and says "move the plate closer" instead of being refused at the hold.
- **Hand-eye** (dwell): 8 s at x2 is ample for the joints; the capture already waits for 0.5 s of stillness and
  uses the measured joints.
- **Depth test** (`crackvision.depth_session`): approaches every height from above (h30 -> h25 -> h20), records the
  measured joints and the real tilt per view, waits for rest before every capture, writes the next segment only
  after the view's captures.
- Not done (for the operator / later): exposure per frame in the smooth-run record; the 0.1 s skew rule (a
  stillness check would be better); temperature logging.
