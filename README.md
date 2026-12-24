# reBot crack-inspection arm

**A six-joint robot arm that finds a crack with its wrist camera, locates it in 3D and traces it, built and
measured on real hardware.** This is my senior-design project at Fort Lewis College (September 2026 to present).

Jangara Bliss · B.S. Computer Engineering, expected May 2027 · advisor Dr. Yiyan Li ·
[project page](https://janga786.github.io/projects/rebot-crack-inspection/) ·
[56-second overview video](evidence/operator/lab-session-2026-11-15/video/spec07_showcase.mp4) ·
[controller write-up](docs/motion/CONTROLLER_TUNING.md)

<p align="center">
  <img src="docs/media/hero_trace.gif" width="100%"
       alt="Wrist-camera view of a real run: the crack mask in red on a 3D-printed plate, the fingertip following the crack, and the camera-measured height and distance from the crack line">
</p>

Real run `spec07` on 2026-11-15, drawn from that run's own camera frames and logs. **The specimen is a 3D-printed
plate with a crack-shaped groove, not concrete, and the fingertip hovers about 4 cm above it.** The arm does not
touch the surface yet. Both limits are deliberate at this stage and are listed under
[Limits and open problems](#limits-and-open-problems).

## Results at a glance

Every number is from a powered run I attended at the arm, or from a script run on that run's saved data. The
conditions matter, so they are in the table.

| What | Measured | Conditions | Record |
|---|---|---|---|
| Search, scan and trace in one go | **27 of 29** attempts traced the crack; the other 2 were refused by the runner's own pre-trace check | 2026-11-21, 3D-printed plate, one plate position; every run detects and plans again from scratch | [session](evidence/operator/lab-session-2026-11-20/README.md) |
| Full runs after I re-estimated the camera's pose from data | **7 of 9** completed a trace along the crack (camera-measured cross-track, per-run median 1.0 to 7.2 mm; in spec06 the first five camera frames read 20 to 33 mm, before the tool reached the start of the crack, and at most 7.8 mm after that); 1 found no crack, 1 was refused before the trace was sent (plate too far out for the J2 torque cap) | 2026-11-15 and 11-18, 3D-printed plate, fingertip 38 to 61 mm above it. For comparison, the first plans on 11-11, made with the CAD camera pose, lay 6.4 to 8.7 cm from the crack centreline; those traces still ended near the crack because other CAD errors cancelled | [script](tools/count_full_runs_2026-11-15_18.py), [11-15](evidence/operator/lab-session-2026-11-15/README.md), [11-18](evidence/operator/lab-session-2026-11-18/README.md), [11-11 audit](evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/README.md) |
| Fingertip distance from the true crack centreline | **6.2 mm** median (mean of 15 runs, sd 0.8); best single runs 1.0 and 1.5 mm | Measured by the camera against the plate's ground truth, independent of the arm's kinematics; 45 mm hover | [11-21](evidence/operator/lab-session-2026-11-20/README.md), [11-18](evidence/operator/lab-session-2026-11-18/README.md) |
| Tracking error on the crack | **4.82 → 2.04 mm** rms after I replaced the friction feed-forward | 3 runs against 9 runs on the same day; joint tracking only, not calibration | [session](evidence/operator/lab-session-2026-11-20/README.md), [study](docs/motion/CONTROL_RESEARCH_2026-11-17.md) |
| Crack centreline from the segmentation model | **0.45 mm** mean error, 0.98 mm at the 95th percentile, recall 0.86 | 12 real camera frames at 13 to 24 cm; public weights with no training; my 0.90 recall target was **not met** | [report](evidence/perception/real-plate-2026-11-12/crack_detection_real.md) |
| Elbow gravity load | **6.6 N·m** measured against 2.7 N·m from the vendor's model | Slow torque test on joint 3 | [write-up §6](docs/motion/CONTROLLER_TUNING.md#6-identification-of-the-real-loads) |
| Holding error on loaded joints | **0.04–0.05 → ≤ 0.005 rad** | Single-joint holds after tuning; 41 logged runs | [write-up](docs/motion/CONTROLLER_TUNING.md) |
| Control loop, no crack tracing | **200 Hz** to 7 motors over CAN; period median 5.0 ms, p99 5.1, p99.9 12.9, max 16.6 | Host loop, motors in MIT (impedance) mode; 13 runs, 17 to 30 October, 200,630 cycles | [script](tools/loop_stats.py) |
| Control loop, crack runs | Moving: p99 5.1 to 5.2 ms. Long holds: mean 10.1 to 11.3 ms, p99 21 to 22 | 2026-11-15, 3 runs. Longest gap in November 40.6 ms (11-11); the program aborts at 50 ms | [study §2.8](docs/motion/CONTROL_RESEARCH_2026-11-17.md#L137-L148), [11-11 logs](evidence/operator/smooth-run-2026-11-11/log_analysis_2026-11-12/README.md) |
| Camera-to-arm calibration | **Failed** my 3 mm check: 16.4 mm rms on held-out poses (the CAD value gives 32.6 mm) | 18 poses plus 4 held out; kept because it beats CAD; the cause is narrowed to joint 1 | [session](evidence/operator/lab-session-2026-11-15/README.md) |
| Powered runs in November | **98** over four sessions (7, 8, 9 and 74), every one logged; 1 abort | On top of the 41-run tuning campaign in October | session records below |

## How it works

```mermaid
flowchart TB
  subgraph Perception
    direction LR
    A["Wrist camera<br/>RealSense D405<br/>colour and depth"] --> B["Crack mask<br/>nnU-Net, public<br/>OpenCrack weights"]
    B --> C["Crack gate<br/>confidence, shape,<br/>text veto, depth step"]
    C --> D["Skeleton and<br/>ordered path"]
  end
  subgraph Geometry
    direction LR
    E["Lift to 3D<br/>plane fitted to the surface"] --> F["Camera to arm base<br/>hand-eye transform"]
    F --> G["Inverse kinematics and<br/>minimum-jerk trajectory"]
  end
  subgraph Motion
    direction LR
    H["Rehearsal on a<br/>simulated motor bus"] --> I["arm_guard<br/>last-line command filter"]
    I --> J["200 Hz loop<br/>gravity and friction<br/>feed-forward"]
    J --> K["7 Damiao motors on CAN<br/>position loop in each motor"]
    K -.->|encoders, 200 Hz log| J
  end
  Perception --> Geometry --> Motion
```

One command runs the whole sequence: the arm sweeps three views, merges what the model saw, scans the best
candidate, plans a path along it, traces, and goes home (`scripts/crack_pipeline.sh smooth`). During the trace a
tracker measures the fingertip's offset from the crack in the camera frames; for now it only measures. Each
trajectory is played against a simulated motor bus first. On the arm, every motor command then passes `arm_guard`, which checks
it against joint ranges, step and speed limits, gain and torque caps and keep-out margins before it reaches the bus.

<table>
<tr>
<td width="50%"><img src="docs/media/arm_with_d405.jpg" alt="The reBot B601-DM arm in the lab with the D405 camera on its wrist"></td>
<td width="50%"><img src="docs/media/arm_trajectory_live.gif" alt="The physical arm running a commanded trajectory"></td>
</tr>
<tr>
<td>The arm: a Seeed reBot B601-DM (six joints and a gripper) with the D405 on the stock wrist mount.</td>
<td>The physical arm under commanded motion, October 2026 (<a href="docs/media/trajectory_live.mp4">full video</a>, <a href="docs/media/kinematics_live.mp4">kinematics demo</a>).</td>
</tr>
</table>

## My role, and how this was built

- **Team.** Two-person senior-design team (Robotic Arm Bridge Repair), advised by Dr. Yiyan Li. My teammate is
  building a second arm from scratch. I am the only person working on this reBot arm, and the work in this
  repository is mine.
- **What I did.** I designed the system and its safety gating, chose the methods, brought up and operated the arm,
  and made the tuning and safety decisions. I was at the arm with the power switch for every powered run.
- **Evidence.** A result counts only when a script produces it from logged data, and the logs and scripts are in
  [`evidence/`](evidence). I am responsible for every number here.
- **Third-party work.** The arm, its motors and the camera are commercial products. The crack-segmentation weights
  are the public OpenCrack nnU-Net, used as released with no training of my own
  ([notices](docs/LICENSE-NOTICES.md)).

## What I found

Each item is a problem the hardware showed me, what I did about it, and what I measured afterwards.

**1. The vendor's model was wrong about gravity.** The elbow kept falling short of its target. A slow torque test
measured 6.6 N·m of gravity load on joint 3 where the vendor URDF predicts 2.7. I identified gravity and friction on
the arm, added both as feed-forward and retuned the gains, and the holding error on loaded joints fell from
0.04–0.05 rad to 0.005 rad or less ([write-up](docs/motion/CONTROLLER_TUNING.md)).

<p align="center">
  <img src="evidence/operator/controller-tuning-2026-10/figures/f02_j3_compensation_progression.png" width="70%"
       alt="Elbow lift on the real arm: tracking error with no feed-forward, URDF gravity, scaled gravity, and friction feed-forward">
</p>

**2. The safety layers refuse, and the refusals are logged.** Since 2026-10-21 every motor command passes
[`arm_guard`](docs/motion/ARM_GUARD.md), a last-line filter in front of the motor driver. A command that breaks a
rule is never sent: the guard holds the arm and latches. Its rules are tested by fuzzing with a hostile planner.
The planner and runner in front of it refuse too, before any motion: camera views that would have put the gripper
within 15 mm of the floor limit, a plate placed where joint 2 would need 10.06 N·m against its 10 N·m cap, and two
traces whose pre-trace check did not finish within its 30 s limit. A refused run is logged and skipped, never
worked around ([safety case](docs/integration/SAFETY_CASE.md)).

**3. The first crack search picked the wrong thing.** On 2026-10-30 the arm's final target was the printed caption
under a crack photo, which had passed every check. I added a test that rejects rows of small print, a groove test
from depth, and a 3D-printed specimen with exact ground truth so that detection could be scored
([report](docs/OVERNIGHT_2026-11-05.md)). On 12 real frames of that specimen the centreline error is 0.45 mm, but
recall is 0.86 against my 0.90 target because the thinnest 0.6 mm crack ends are missed at 13 to 24 cm.

**4. My first accurate traces were luck.** The traces of 2026-11-11 landed 3–4 mm from the crack. An audit of the
logs the next day showed three errors of 25 to 70 mm in the CAD camera and tool model cancelling each other, with
the fingertip passing 12 mm above the plate where the plan believed 80 mm
([audit](evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/README.md)). I stopped trusting the
arm's own kinematics for accuracy and built a camera-only measurement of the fingertip against the registered
plate. The fingertip distances above use it. The tracking, holding and torque rows come from the motors' own
encoders and torque readings, and the loop rows from the host's clock.

**5. The calibration failed its own test, and I kept the failure in the record.** The hand-eye calibration of
2026-11-15 gave 16.4 mm rms on held-out poses against a 3 mm requirement. The board detection is good to about
2 mm, so the error is on the arm side: it follows the joint angles (R² 0.94) and flips sign with joint 1, and a
joint-1 angle scale of 0.88–0.93 alone halves it. Measuring joint 1 against its encoder is the next step
([session](evidence/operator/lab-session-2026-11-15/README.md)).

**6. Predict from the logs, then test on the arm.** A study of the 200 Hz logs showed that the tracking error
during a trace is mostly friction divided by joint stiffness, traced to three faults in the friction feed-forward
([study](docs/motion/CONTROL_RESEARCH_2026-11-17.md)). A joint simulation fitted to the logs predicted 1.8 mm rms
with a corrected friction model. The arm then measured 1.67 mm against 5.66 mm before (one pair of runs on
2026-11-18), and 2.04 against 4.82 mm when repeated on 2026-11-21. The same simulation predicted that a
disturbance observer would do better still (1.15 mm). It did not (1.95 mm), so it stays off.

**7. The depth camera can detect the groove but not measure it.** The D405 reads only 5 to 11 % of the true groove
depth per view, because stereo matching fills in a narrow groove. That is enough to tell a real crack from a
printed line, and not enough to report crack depth
([report](evidence/perception/real-plate-2026-11-12/README.md)).

## Limits and open problems

- **No concrete yet.** Every trace is on one 3D-printed plate (150 × 100 mm, groove 0.6–4.9 mm wide and 2–12 mm
  deep, generated from a seed so the ground truth is exact: [`specimens/`](specimens)). The public model also
  over-fires on masonry joints and similar texture.

  <img src="docs/media/specimen_crack_01.png" width="80%" alt="The test specimen: top view of the 150 by 100 mm plate with its crack and four fiducial holes, and a cross-section of the groove">

- **No contact.** The fingertip hovers 45 mm above the surface. Nothing is repaired or touched.
- **The trace is open loop.** A tracker that measures the fingertip's offset from the crack during the trace runs
  on the arm in shadow mode only: it measures and writes nothing to the controller. Closing that loop has been run
  in simulation only ([tracker](docs/perception/TRACE_TRACKER.md)).
- **Trace accuracy is 6 mm when repeated.** Single runs reached 1.0 and 1.5 mm, but 15 repeats gave a 6.2 mm
  median. The difference is not explained yet; the plane fitted for the plan, the re-placed plate and the
  calibration are the candidates.
- **The arm is not commissioned.** Joint limits are still the vendor's values. The only e-stop is the 24 V switch,
  which drops a raised arm. The motors' own CAN watchdog is off, so a dead host leaves each motor on its last
  command ([TODO](TODO.md)).
- **One unexplained abort.** A gravity-survey run on 2026-11-21 stopped on the runner's own tracking limit and
  parked safely. A taut camera cable is suspected and not verified.

## Current work

I am studying how much of the remaining tracking error repeats from run to run, and whether learning from it on
each path (iterative learning control and learned corrections) beats the feed-forward baselines above. The
decision rules and predictions are written down before the arm data is collected.

## Repository map

| Path | What is there |
|---|---|
| [`src/crackvision/`](src/crackvision) | The pipeline: segmentation, crack gate, skeleton and paths, 3D lift, hand-eye calibration, IK, trajectory checks, trace tracker (61 modules, about 32,000 lines) |
| [`packages/arm_guard/`](packages/arm_guard) | The last-line motor-command filter and its tests |
| [`tools/`](tools), [`scripts/`](scripts) | Benchmarks, studies, trajectory generators, the one-command pipeline |
| [`tests/`](tests) | About 1,190 test functions; no GPU, camera or arm needed for most |
| [`evidence/operator/`](evidence/operator) | One folder per session on the arm: what ran, what failed, the numbers and the scripts behind them |
| [`evidence/perception/`](evidence/perception) | Detection, depth and tracker evaluations on saved real frames and on synthetic renders |
| [`docs/`](docs/README.md) | Design and decisions: [architecture](docs/ARCHITECTURE.md), 21 [decision records](docs/adr), [safety case](docs/integration/SAFETY_CASE.md), [risk register](docs/RISKS.md), session plans, [command reference](docs/README.md) |
| [`specimens/`](specimens) | The printable crack plate, generated from a seed with exact ground truth |
| [`ros2_ws/`](ros2_ws) | ROS 2 packages: robot description, MoveIt planning, camera node |

The raw 200 Hz logs and camera frames of the November sessions (about 1.7 GB) are kept in my private working
repository to keep this one small. Each session folder here has the summaries, the analysis and the scripts, and
says what was left out. I am glad to share the raw data on request.

## Run it without hardware

```bash
./env.sh pytest tests/ -q                     # the test suite; setup in docs/RUNBOOK.md
bash scripts/synthetic_benchmark.sh --quick   # scores detection and 3D paths on rendered views of the specimen (GPU)
./run_test.sh                                 # crack segmentation on your own images in data/input_originals/
```

Setup from a clean clone, and every other command, is in [`docs/RUNBOOK.md`](docs/RUNBOOK.md) and
[`docs/README.md`](docs/README.md).

## Timeline

| Date | Milestone |
|---|---|
| 2026-09-16 | Project start: segmentation pipeline on files, with public weights |
| 2026-10-10 | Arm bring-up: 7 motors on the CAN bus |
| 2026-10-14 to 10-17 | Gravity and friction identified on hardware; 41-run tuning campaign |
| 2026-10-21 to 10-22 | `arm_guard` in front of every command; first guarded trajectory; camera connected |
| 2026-10-30 | First crack search on the arm: picked a caption, then the camera dropped off USB |
| 2026-11-05 to 11-10 | Perception rebuilt offline: text veto, printable specimen, synthetic benchmark, hand-eye kit |
| 2026-11-11 | First complete search, scan and trace on the 3D-printed plate |
| 2026-11-12 | Audit: the first traces were accurate by cancelling errors |
| 2026-11-15 | Hand-eye calibration (failed its check, kept); first camera-measured trace accuracy |
| 2026-11-18 | Friction-model feed-forward tested on the arm; live tracker in shadow mode |
| 2026-11-21 | 74-run session: repeatability, feed-forward comparison, speed |

## License and citation

My own code and documentation are released under the [MIT License](LICENSE). Third-party models, libraries and the
vendor URDF keep their own licences ([notices](docs/LICENSE-NOTICES.md)). To cite this repository, use
[`CITATION.cff`](CITATION.cff) (GitHub shows a "Cite this repository" link).

Contact: [janga786.github.io](https://janga786.github.io) · [LinkedIn](https://www.linkedin.com/in/jangarabliss/)
