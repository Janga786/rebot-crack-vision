# Lab runbook, 2026-11-05

Branch `perception-overnight-2026-11-05`. Every command from `~/Projects/rebot_crack_vision`, through `./env.sh`.
Background and numbers: [OVERNIGHT_2026-11-05.md](OVERNIGHT_2026-11-05.md). Times are estimates, not measurements,
unless marked *(measured)*.

**Standing rules.** Every arm step is yours: Enter at the fold, `stop` + Enter to park, the 24 V switch is the
e-stop and drops a raised arm. Nothing below changes a guard limit, a torque cap or a preflight check. If a run is
REFUSED, read the refusal; do not work around it.

| # | Step | Time | Arm? |
|---|---|---|---|
| 0 | Sanity at the desk | 5 min | no |
| 1 | Start the specimen print | 10 min, then 11 h 22 min unattended | no |
| 2 | Cable clamp, USB 3 check | 10 min | no |
| 3 | Print and check the ChArUco board | 10 min | no |
| 4 | Hand-eye: capture, solve, validate | 40 min | **yes** |
| 5 | Live filter check on the paper print | 10 min | no |
| 6 | Specimen on the bench (when the print is done) | 40 min | no |
| 7 | Specimen under the arm at fixed poses | 20 min | **yes** |
| 8 | Trace dry run over the specimen | 15 min | **yes** |

## 0. Sanity at the desk (5 min)

```bash
cd ~/Projects/rebot_crack_vision && git status -sb | head -3        # on perception-overnight-2026-11-05, clean
bash scripts/synthetic_benchmark.sh --quick                         # about 1 min; last line: "no regression against ..."
```
- **Pass:** `no regression`. **If not:** something changed since last night; `git diff` and stop before using the numbers.

## 1. Start the specimen print (10 min, then 11 h 22 min)

- File: `specimens/crack_01_MK3S.gcode` (Prusa MK3S, 0.12 mm layers, PLA; slicer estimate 11 h 21 min 43 s).
- **Load the DARK filament first.** The G-code has one `M600` (filament change) before the layer at Z 14.12 mm,
  about two thirds through: swap to the LIGHT concrete-grey matte PLA there. Matte only.
- If the same printer has to make the cable clamp, print the clamp first.
- **Pass:** first layer down cleanly; note the start time and be back for the M600 pause (about 8 h in).
- **If the swap is missed:** the printer waits at the pause; swap when you are back. If it printed on in one colour,
  the plate is still usable for depth, but the fiducials and crack lose their dark colour: reprint for the full test.

## 2. Cable clamp, then USB 3 (10 min)

```bash
./env.sh python scripts/capture_live.py --session usbcheck --seconds 40 --no-model
```
Install the clamp first. While it runs, move the wrist by hand through its range (arm off) and tug the cable gently.
- **Pass:** the start-up line says `USB 3.2 (OK)`; the end summary says `0 dropout(s)` and about 200 saved frames.
- **USB 2.x banner:** the plug is not fully in, or the cable/port is USB 2: reseat, try the blue port, replace the cable.
  Do not go on with USB 2 (depth at 848x480 @ 30 is not reliable on it).
- **Dropouts:** the tool reconnects and keeps the data, but fix the strain relief before step 4: a dropout during a
  hand-eye batch means repeating those poses.

## 3. ChArUco board (10 min)

1. Print `docs/calibration/charuco_board_letter.pdf` on US Letter at **100 % / actual size**.
2. Calipers on the 50 mm check square, both directions. **Pass:** 49.75-50.25 mm and the two directions within
   0.15 mm. Write the reading down. **If not:** reprint with scaling off.
3. Tape it flat on stiff cardboard, all four edges.
```bash
bash scripts/handeye.sh board          # 2 s; "squares 30.0000 x 30.0000 mm ... check square 50.00 x 50.00 mm, 0 pixels differ"
```

## 4. Hand-eye calibration (40 min, ARM)

Board on the table: its centre 30 cm in front of the J1 axis on the centre line (x 0.30, y 0), printed top edge
toward the robot. It must not move until `validate` has finished. First turn the wrist by hand (arm off) through
±55° of roll and check the cable has slack. Details and the failure table: `docs/calibration/HANDEYE_KIT.md`.

```bash
bash scripts/crack_pipeline.sh preflight          # go/no-go at the desk, nothing moves (about 5 min)
bash scripts/handeye.sh plan                      # poses re-verified, 5 files rehearsed x1 and x2 (3 min 38 s, measured)
bash scripts/handeye.sh camera-check              # arm off: camera connected, USB 3
bash scripts/handeye.sh capture he01              # ARM: 4 batches, Enter at the fold for each, half speed
bash scripts/handeye.sh status he01               # "18 of 18"
bash scripts/handeye.sh solve he01 --check-square-mm 50.0     # <- your caliper reading
bash scripts/handeye.sh validate he01             # ARM: 4 held-out poses, then the verdict
```
- **Pass:** `capture` ends `18 of 18 poses captured`, each with most of the 25 corners; `validate` prints
  `PASS: max corner spread ... <= 3 mm` and a CAD line several times larger. Expect 1-3 mm (synthetic runs gave
  1.3-1.8 mm with realistic joint noise).
- **Then put it in force:** in `config/project.yaml` set
  `calibration: end_effector: config/robot/end_effector.handeye_<date>.yaml` (the file `solve` named). To go back to
  CAD, set it back to `config/robot/end_effector.yaml`.
- **Camera drops mid-batch:** the arm finishes that batch; the missed poses are not recorded. Run the same `capture`
  command again: it only does what is missing.
- **`validate` FAILS (> 3 mm):** do not select the file. Check the board did not move and lies flat, the check-square
  number, and the per-view residuals `solve` printed (one bad view: `capture he01 --redo pNN`, then `solve` again).
- **A batch is REFUSED or J2 tracking aborts:** stop; note the pose id from the log. The poses were chosen for low J2
  load (worst 3.26 N m of the 10 N m cap, predicted sag 28 mrad), so a refusal means something differs from the model.

## 5. Live filter check on the paper print (10 min, arm off)

Old crack print #1 on the table with its caption, plus a sheet of ordinary printed text beside it. The groove filter
stays **off** here (paper has no groove); the text veto is on by default.

```bash
./env.sh python scripts/capture_live.py --session paper1 --seconds 120     # open http://127.0.0.1:8091/
bash scripts/crack_pipeline.sh bench paper1                                # the gate's table in plain words + overlay
```
Hold the camera 20-30 cm above the sheet, crack in the middle, then the caption in the middle, then the text sheet.
- **Pass:** the crack is red (accepted); the caption and every line of text are yellow (rejected), and `bench` says
  `a row of small print ...` for them. On the saved 2026-10-30 frames this is what happens at all four stops.
- **Text accepted somewhere:** leave `capture_live` running a few seconds on that view (the frames are saved), note the
  distance. The numbers to look at afterwards are `text_profile.dips_per_h` (text measured 0.60-1.24, cracks <= 0.19,
  threshold 0.40 in `config/project.yaml` `text_veto:`).
- **Crack rejected as text:** same: save the view. Do not lower thresholds at the bench; send me the frames.

## 6. Specimen on the bench (40 min, arm off, after the print has cooled)

Camera on a tripod or held still above the plate, all four corner holes in view. One short run per configuration;
name the session after it:

```bash
./env.sh python scripts/capture_live.py --session spec_d15_t00_r000 --seconds 8 --save-fps 3 --no-model
# ... one per configuration, then score them all:
for r in data/captures/spec_*/run_*; do
  ./env.sh python tools/specimen_benchmark.py --frames "$r" --real --tag bench \
      --set crack_filter.groove_filter=true --set path3d.lift_method=band_plane
done
```
Suggested matrix (17 runs): distance 10 / 15 / 20 / 30 cm square-on; tilt 15° and 30° at 15 and 20 cm; plate turned
90° and 180° at 20 cm; a second light (low, from the side) at 15 and 20 cm; at 20 cm one each with a sheet of printed
text beside the plate, a strip of tape on it, a cable across it, a hard shadow edge across it, and all of them.
At 10 cm the plate only fits with its long side along the image's long side.

- **Pass (per frame, printed with every result):** registration reprojection <= 1.0 px; main centerline mean <= 1.0 mm
  and p95 <= 2.0 mm; main length recall >= 90 %; no non-crack component surviving. Results and overlays:
  `data/specimen_eval/<session>_run_NNN__bench/` (`summary.csv`, `*_eval.png`: truth red, detection green).
- **`registration failed`:** the frame is not scored (it never guesses). All four holes in view and lit? Holes in
  shadow or under a cable fail; move the light or the object.
- **Recall under 90 % at 20-30 cm:** expected from the synthetic runs (the model misses the thin ends at that scale);
  the 10-15 cm numbers are the ones to compare.
- **Groove filter rejects the crack (`no_groove`) or accepts flat print as `verified`:** this is the measurement the
  filter is waiting for. Keep the frames; the thresholds are from the noise model, not from this print.

**Added 2026-11-09 (15 min more, arm off):** the close-range depth captures in
[DEPTH_ACCURACY_2026-11-09.md §6](DEPTH_ACCURACY_2026-11-09.md): five short still runs at 12 cm, one at 1280x720,
one with the plate turned 90°, then `tools/depth_benchmark.py --real`. They decide whether the groove depth and the
depth-only detection hold on the real print, and whether 1280x720 is worth using.

## 7. Specimen under the arm at fixed poses (20 min, ARM)

Plate flat on the table where the board was (centre x 0.30, y 0). The hand-eye batch files double as fixed viewing
poses (18 poses, 26-35 cm, tilted up to 43°, already rehearsed in step 4). Two terminals:

```bash
# terminal A: dropout-safe capture, reads the arm's pose from the runner's state file
./env.sh python scripts/capture_live.py --session spec_arm --no-model
# terminal B: one batch at a time (Enter at the fold)
DEMO_EXTRA="--state-file $HOME/rebot_setup/runs/arm_state.json --gains j2=100/4,j3=80/4" \
    ~/rebot_setup/run-trajectory.sh "$PWD/data/handeye/plan/batch_01.json" 2
# ... batch_02.json, batch_03.json, batch_04.json; then Ctrl-C in terminal A, and score the frames taken at rest:
./env.sh python tools/specimen_benchmark.py --frames data/captures/spec_arm/run_001 --real --still-only --every 3 \
    --tag arm --set crack_filter.groove_filter=true --set path3d.lift_method=band_plane
```
- **Pass:** as step 6; `capture_live` ends with `0 dropout(s)` and most frames carrying the arm pose.
- **Camera drops:** `capture_live` reconnects by itself and keeps numbering; let the batch finish, run it again.
- **Few frames "at rest":** the arm had not stopped at the stops; run at slow 3 instead of 2.

## 8. Trace dry run over the specimen (15 min, ARM)

Move the plate to the placement with the lowest J2 load: **centre at x 0.22, y 0, turned 315°**. Its four top corners
in base coordinates are in `config/motion/specimen_trace.yaml` (`corners_base_m`): the corner next to fiducial 0 at
(0.132, +0.018), the +x corner at (0.238, -0.088), the far corner at (0.308, -0.018), the +y corner at
(0.202, +0.088). The tool tip follows the true `main` centerline 120 mm above the plate (the gripper floor, not the
30 mm standoff, is what binds on the table), tilted 10°, 11 s.

```bash
./env.sh python tools/make_specimen_trace.py --rehearse-only        # 4 rehearsals in simulation; all "completed"
~/rebot_setup/run-trajectory.sh --check "$PWD/data/specimen_trace/specimen_crack_01_trace.json" 2     # read-only bus check + guard pre-flight
DEMO_EXTRA="--gains j2=100/4,j3=80/4" ~/rebot_setup/run-trajectory.sh "$PWD/data/specimen_trace/specimen_crack_01_trace.json" 2
```
(If `data/specimen_trace/specimen_crack_01_trace.json` is missing, `./env.sh python tools/make_specimen_trace.py`
rebuilds it; the placement search takes several minutes.)
- **Pass:** `--check` passes; the run ends `outcome: completed` with no guard fault; the tip's path over the plate has
  the crack's shape. Predicted J2 gravity torque 4.74 N m (47 % of the cap) with the fitted model.
- **REFUSED at pre-flight:** do not run; copy the refusal line. The gravity model is still flagged extrapolated in this
  part of the workspace (the gravity survey has not been run).
- **Path offset from the crack:** this run takes the plate's position from the tape measure, not from the camera, so
  an offset here is placement error, not calibration.

## At the end

Everything captured is under `data/captures/`, `data/handeye/he01/`, `data/specimen_eval/` (git-ignored). The
hand-eye result file in `config/robot/` and the one-line change in `config/project.yaml` are the only tracked files
that change today.
