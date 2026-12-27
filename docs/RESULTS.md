# Results, findings and timeline

This is the long version of the [README](../README.md): every result with its conditions and its record, what each
problem on the arm turned out to be, the limits in full, and the timeline.

## Results

Every number is from a powered run I attended at the arm, or from a script run on that run's saved data. The
conditions matter, so they are in the table.

| What | Measured | Conditions | Record |
|---|---|---|---|
| Search, scan and trace in one go | **27 of 29 runs in one test session** traced their whole planned path; the other 2 were refused by the runner's own pre-trace check. 2 more runs were skipped because the check would have refused them too | 2026-11-21, 3D-printed plate, one plate position; every run detects and plans again from scratch | [session](../evidence/operator/lab-session-2026-11-20/README.md) |
| Full runs after I re-estimated the camera's pose from data | **7 of 9** traced their whole planned path, 128 to 131 mm of a crack of nearly 160 mm. The log of such a run ends in "trace done" (camera-measured cross-track, per-run median 1.0 to 7.2 mm; in spec06 the first five camera frames read 20 to 33 mm, before the tool reached the start of the crack, and at most 7.8 mm after that); 1 found no crack, 1 was refused before the trace was sent (plate too far out for the J2 torque cap) | 2026-11-15 and 11-18, 3D-printed plate, fingertip 38 to 61 mm above it. On 11-11, 2 of the 4 runs done in one go traced. The first plans that day, made with the CAD camera pose, lay 6.4 to 8.7 cm from the crack centreline; those traces still ended near the crack because other CAD errors cancelled | [script](../tools/count_full_runs_2026-11-15_18.py), [11-15](../evidence/operator/lab-session-2026-11-15/README.md), [11-18](../evidence/operator/lab-session-2026-11-18/README.md), [11-11 audit](../evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/README.md) |
| Fingertip distance from the true crack centreline | **6.2 mm** median (mean of 15 runs, sd 0.8); best single runs 1.0 and 1.5 mm | Measured by the camera against the plate's ground truth, independent of the arm's kinematics; planned hover 45 mm. The worst single reading that day was 12.5 mm. The older friction feed-forward read 3.7 mm over 3 runs the same day, and I don't know yet why the newer one reads worse | [11-21](../evidence/operator/lab-session-2026-11-20/README.md), [11-18](../evidence/operator/lab-session-2026-11-18/README.md) |
| Tracking error on the crack | **4.82 → 2.04 mm** rms after I replaced the friction feed-forward | 3 runs against 9 runs on the same day; joint tracking only, not calibration | [session](../evidence/operator/lab-session-2026-11-20/README.md), [study](motion/CONTROL_RESEARCH_2026-11-17.md) |
| Crack centreline from the segmentation model | **0.45 mm** mean error, 0.98 mm at the 95th percentile, recall 0.86 | 12 real camera frames of one plate at 13 to 24 cm, 2 of them in this repo; public weights with no training; settings chosen on the same frames; my 0.90 recall target was **not met** | [report](../evidence/perception/real-plate-2026-11-12/crack_detection_real.md) |
| Elbow gravity load | **6.6 N·m** estimated, against 2.7 N·m from the vendor's model | Midpoint of two torques on joint 3 at one pose, 8.87 and 4.33 N·m | [write-up §6](motion/CONTROLLER_TUNING.md#6-identification-of-the-real-loads) |
| Holding error on loaded joints | **0.04–0.05 → ≤ 0.005 rad** | Single-joint holds after tuning; 41 logged attempts, 34 of them powered moves | [write-up](motion/CONTROLLER_TUNING.md) |
| Control loop, no crack tracing | **200 Hz** to 7 motors over CAN; period median 5.0 ms, p99 5.1, p99.9 12.9, max 16.6 | Host loop on [a PC with a standard Ubuntu kernel](MACHINE_STATE.md), motors in MIT (impedance) mode; 200,630 cycles: the 13 seven-motor runs of 17 to 30 October whose logs are here | [script](../tools/loop_stats.py) |
| Control loop, crack runs | Moving: p99 5.1 to 5.2 ms, worst 15 to 20. Long holds: mean 10.1 to 11.3 ms, p99 21 to 22, worst 24 to 32 | 2026-11-15, 3 runs; a hold counts from 1.5 s in. Over whole runs on 11-18, p99 was 16.9 to 18.2 ms ([4 runs](../evidence/operator/lab-session-2026-11-18/analysis/after_all.txt)). Longest gap in November 40.8 ms by the program's own count, 40.6 in the log analysis (11-11, live viewer on); the program aborts at 50 ms | [study §2.8](motion/CONTROL_RESEARCH_2026-11-17.md#28-loop-timing-fine-while-moving-slow-while-holding), [11-11 logs](../evidence/operator/smooth-run-2026-11-11/log_analysis_2026-11-12/README.md) |
| Camera-to-arm calibration | **Failed** my 3 mm check: 16.4 mm rms on held-out poses (the CAD value gives 32.6 mm) | 18 poses plus 4 held out; kept because it beats CAD; the cause is narrowed to joint 1 | [session](../evidence/operator/lab-session-2026-11-15/README.md) |
| Powered runs in November | **99** over four sessions (7, 9, 9 and 74), every one logged; 1 abort | Not counted: October's runs | session records below |

<table>
<tr>
<td width="50%"><img src="media/arm_with_d405.jpg" alt="The reBot B601-DM arm in the lab with the D405 camera on its wrist"></td>
<td width="50%"><img src="media/arm_trajectory_live.gif" alt="The physical arm running a commanded trajectory"></td>
</tr>
<tr>
<td>The arm: a Seeed reBot B601-DM (six joints and a gripper) with the D405 on the stock wrist mount.</td>
<td>The physical arm under commanded motion, October 2026 (<a href="media/trajectory_live.mp4">full video</a>, <a href="media/kinematics_live.mp4">kinematics demo</a>).</td>
</tr>
</table>

One command runs a full run (`scripts/crack_pipeline.sh smooth`): the arm sweeps three views, merges what the model saw,
scans the best candidate, plans a path along it, traces, and goes home. During the trace a tracker measures the
fingertip's offset from the crack in the camera frames; for now it only measures. Each trajectory is played against a
simulated motor bus first. The runs here used this planner, not the MoveIt one in `ros2_ws/`. Between the model's mask
and the path, a crack gate drops candidates by confidence, shape, nearby text and the step in depth.

## From camera image to motor command

```mermaid
flowchart TB
  A["Planner process<br/>image to crack to<br/>joint trajectory"]
  B["Runner process<br/>checks the move while the arm holds"]
  C["200 Hz loop"]
  D["arm_guard<br/>checks each command"]
  E["motorbridge library, CAN,<br/>seven motors"]
  A -- "one JSON file per move" --> B
  B --> C
  C --> D
  D --> E
  E -. "positions, speeds, torques" .-> C
```

The planner never talks to the motors. The runner plays each move or refuses it.

## My role

- **Team.** Two-person senior-design team (Robotic Arm Bridge Repair), advised by Dr. Yiyan Li. My teammate is
  building a second arm from scratch. I am the only person working on this reBot arm, and the work in this
  repository is mine.
- **What I did.** I designed the system and its safety gating, chose the methods, brought up and operated the arm,
  and made the tuning and safety decisions. I was at the arm with the power switch for every powered run.
- **Evidence.** A result counts only when a script produces it from logged data. The scripts and summaries are in
  [`evidence/`](../evidence). Most of November's raw logs are private ([Raw data](#raw-data)). I am responsible for every
  number here.
- **Third-party work.** The arm, its motors and the camera are commercial products. The crack-segmentation weights
  are the public OpenCrack nnU-Net, used as released with no training of my own
  ([notices](LICENSE-NOTICES.md)).

## What I found

Each item is a problem the hardware showed me, what I did about it, and what I measured afterwards.

**1. The vendor's model was wrong about gravity.** The elbow kept falling short of its target. From two motor
torques at one pose I estimated 6.6 N·m of gravity load on joint 3, where the vendor URDF predicts 2.7. I identified
gravity and friction on the arm, added both as feed-forward and retuned the gains, and the holding error on loaded
joints fell from 0.04–0.05 rad to 0.005 rad or less ([write-up](motion/CONTROLLER_TUNING.md)). That correction holds
only near the fold. From 15 November the crack runs used a gravity model fitted to logged runs.

<p align="center">
  <img src="../evidence/operator/controller-tuning-2026-10/figures/f02_j3_compensation_progression.png" width="70%"
       alt="Elbow lift on the real arm: tracking error with no feed-forward, URDF gravity, scaled gravity, and friction feed-forward">
</p>

**2. The safety layers refuse, and the refusals are logged.** Since 2026-10-22 every motor command my Python
code sends to the arm passes [`arm_guard`](motion/ARM_GUARD.md), a last-line filter in front of the motor library. A
command that breaks a rule is not sent. The guard sends that motor a hold instead and latches, and every later command, to any
motor, becomes a hold. Its rules are tested by fuzzing with a hostile planner. The planner and runner in front of it refuse too, before any motion: camera views that would have put the gripper
within 15 mm of the floor limit, a plate placed where joint 2 would need 10.06 N·m against its 10 N·m cap, and two
traces whose pre-trace check did not finish within its 30 s limit. A refused run is logged and skipped, never
worked around ([safety case](integration/SAFETY_CASE.md)).

**3. The first crack search picked the wrong thing.** On 2026-10-30 the search's final pick was the printed caption
under a crack photo, which had passed every check. I added a test that rejects rows of small print, a groove test
from depth, and a 3D-printed specimen with exact ground truth so that detection could be scored
([report](OVERNIGHT_2026-11-05.md)). On 12 real frames of that specimen the centreline error is 0.45 mm, but
recall is 0.86 against my 0.90 target because the thinnest 0.6 mm crack ends are missed at 13 to 24 cm.

**4. My first accurate traces were luck.** Two of the three traces of 2026-11-11 landed 3–4 mm from the
crack, the third 14 mm. An audit of the logs the next day showed three errors of 25 to 70 mm in the CAD camera and tool
model cancelling each other. In the two close ones the fingertip ran 12 to 20 mm above the plate where the plan
believed 80 mm ([audit](../evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/README.md)). I stopped trusting the
arm's own kinematics for accuracy and built a camera-only measurement of the fingertip against the registered
plate. The fingertip distances above use it. The tracking, holding and torque rows come from the motors' own
encoders and torque readings, and the loop rows from the host's clock.

**5. The calibration failed its own test, and I kept the failure in the record.** The hand-eye calibration of
2026-11-15 gave 16.4 mm rms on held-out poses against a 3 mm requirement. The board detection is good to about
2 mm, so the error is on the arm side: it follows the joint angles (R² 0.94) and flips sign with joint 1, and a
joint-1 angle scale of 0.88–0.93 alone halves it. Measuring joint 1 against its encoder is the next step
([session](../evidence/operator/lab-session-2026-11-15/README.md)).

**6. Predict from the logs, then test on the arm.** A study of the 200 Hz logs showed that the tracking error
during a trace is mostly friction divided by joint stiffness, traced to three faults in the friction feed-forward
([study](motion/CONTROL_RESEARCH_2026-11-17.md)). A joint simulation fitted to the logs predicted 1.8 mm rms
with a corrected friction model. The arm then measured 1.67 mm against 5.66 mm before (one pair of runs on
2026-11-18), and 2.04 against 4.82 mm when repeated on 2026-11-21. The same simulation predicted that a
disturbance observer would do better still (1.15 mm). It did not that day (1.95 mm). On 2026-11-21 it did
better on the two test curves, 1.70 against 2.35 mm and 1.75 against 2.51. On the crack trace the tracking and the
distance from the crack were about the same with and without it, so it stays off.

**7. The depth camera can detect the groove but not measure it.** In a single frame at 13 to 24 cm the D405 reads
only 5 to 11 % of the true groove depth (median along the main crack), because stereo matching fills in a narrow
groove. That is enough to tell a real crack from a printed line, and not enough to report crack depth
([report](../evidence/perception/real-plate-2026-11-12/README.md)).

## Limits and open problems

- **No concrete yet.** Every trace is on one 3D-printed plate (150 × 100 mm, groove 0.6–4.9 mm wide and 2–12 mm
  deep, generated from a seed so the ground truth is exact: [`specimens/`](../specimens)). The public model also
  over-fires on masonry joints and similar texture.

  <img src="media/specimen_crack_01.png" width="80%" alt="The test specimen: top view of the 150 by 100 mm plate with its crack and four fiducial holes, and a cross-section of the groove">

- **No contact.** Since 15 November the path is planned 45 mm above the surface, 70 mm in one run. Nothing is repaired or
  touched.
- **The trace is open loop.** A tracker that measures the fingertip's offset from the crack during the trace runs
  on the arm in shadow mode only: it measures and writes nothing to the controller. Closing that loop has been run
  in simulation only ([tracker](perception/TRACE_TRACKER.md)).
- **Trace accuracy is 6 mm when repeated.** Single runs reached 1.0 and 1.5 mm, but 15 repeats gave a 6.2 mm
  median. The difference is not explained yet; the plane fitted for the plan, the re-placed plate and the
  calibration are the candidates.
- **The loop is slow while the arm holds.** In November's crack runs, cycles averaged 10 to 11 ms after the first 1.5 s
  of a hold. The blocking read behind October's slow cycles does not explain it. The likely cause is what runs during a
  hold: the check of the next move, which shares the loop's Python process, and possibly the camera and the crack model.
  The logs do not show which. For October's, the change to test on the arm is a shorter wait and at most one read per
  cycle.
- **October's slow cycles are not proven to be the blocking read.** When a motor's feedback has not changed for 50 ms, the
  loop asks that motor for a register and waits up to 10 ms. By my estimate, 1 read in 25 gets no answer, and I don't
  know why. 342 of the 346 slow cycles fall where a read was due ([script](../tools/loop_read_check.py)), but each read
  has not been timed.
- **The guard has a gap between threads.** It releases its lock just before a command goes out, so a command could still
  leave while another thread trips it ([more](../packages/arm_guard/README.md#what-it-does-not-do)). The 200 Hz program
  sends from one thread.
- **The 200 Hz program is one 2,602-line file,** kept with the session records and not in `src/`
  ([why, and which version ran when](EVIDENCE.md)).
- **A motor failure drops a raised arm.** If a motor reports a fault or stops answering, the program switches all seven
  motors off. It was meant to hold for half a second first, but with the guard on that hold is refused and
  [skipped](../evidence/operator/lab-session-2026-11-20/runner_snapshot/demo_move.py#L2358-L2369). Not fixed yet.
- **The arm is not commissioned.** Joint limits are still the vendor's values. The only e-stop is the 24 V switch,
  which drops a raised arm. The motors' own CAN watchdog is off, so a dead host leaves each motor on its last
  command ([TODO](../TODO.md)).
- **One unexplained abort.** A gravity-survey run on 2026-11-21 stopped on the runner's own tracking limit and
  parked safely. A taut camera cable is suspected and not verified.

## Timeline

| Date | Milestone |
|---|---|
| 2026-09-16 | Project start: segmentation pipeline on files, with public weights |
| 2026-10-10 | Arm bring-up: 7 motors on the CAN bus |
| 2026-10-14 to 10-17 | Gravity and friction identified on hardware; tuning, 41 logged attempts |
| 2026-10-21 to 10-22 | `arm_guard` built, and in front of the motors from 22 October; first guarded trajectory; camera connected |
| 2026-10-30 | First crack search on the arm: picked a caption, then the camera dropped off USB |
| 2026-11-05 to 11-10 | Perception rebuilt offline: text veto, printable specimen, synthetic benchmark, hand-eye kit |
| 2026-11-11 | First complete search, scan and trace on the 3D-printed plate |
| 2026-11-12 | Audit: the first traces were accurate by cancelling errors |
| 2026-11-15 | Hand-eye calibration (failed its check, kept); first camera-measured trace accuracy |
| 2026-11-18 | Friction-model feed-forward tested on the arm; live tracker in shadow mode |
| 2026-11-21 | 74-run session: repeatability, feed-forward comparison, speed |

## Raw data

The raw 200 Hz logs and camera frames of the November sessions (about 2 GB) are kept in my private working
repository to keep this one small, except the raw logs of the four smooth runs of 11 November. Each session folder
here has the summaries, the analysis and the scripts, and says what was left out. I am glad to share the raw data on request.
